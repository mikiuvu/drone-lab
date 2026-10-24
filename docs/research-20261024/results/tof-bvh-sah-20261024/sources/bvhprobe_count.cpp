/**
 * @file terrain_bvhprobe.cpp
 * @brief terrain.cpp 的计数副本：BVH 遍历、包围盒测试与三角形求交的逐射线计数。
 *
 * 与 simulation/companion/src/terrain.cpp 的几何、阈值、建树与遍历顺序逐行一致，
 * 只在 boxHit 调用点、节点出栈、叶子测试与命中更新处累加计数。
 * 逐射线记录写入 $BVH_RAYS_OUT（JSONL，可选），聚合结果写入 $BVH_COUNTS_OUT。
 *
 * 计数口径：
 *   pops_total        每次循环出栈一次（含被剪枝的节点）——遍历步数
 *   internal_pops     出栈且内部节点（分支）
 *   leaf_pops         出栈且叶子（对该叶子的三角形做求交）
 *   pruned_pops       出栈时进入深度 > 当时 best，直接 continue（不再访问其子树）
 *   pops_total = internal_pops + leaf_pops + pruned_pops
 *   tri_tests         叶子中实际进入 Möller–Trumbore 的三角形次数
 */
#include "companion/terrain.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <numeric>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace companion {
namespace {
constexpr size_t kMaxTriangles = 1000000;
constexpr uint32_t kLeafTriangleLimit = 8;
constexpr int kNodeVisitLimit = 4096;
// 紧凑格式：头部 40 字节 + 三角形 36 B/面 + 节点 32 B/个 + 阈值 8 B/面。
// 节点与阈值的内存布局即文件布局，加载时因此不需要第二次拷贝，也不重建索引。
struct CompactHeader {
  char magic[8];uint32_t version,triangles,nodes,leaf_limit,flags,reserved[3];
};
constexpr char kCompactMagic[8]={'R','M','T','M','A','P','1','\0'};
constexpr uint32_t kCompactVersion=1;
constexpr uint32_t kCompactFlagThresholdsFloat64=1u;
constexpr size_t kCompactTriangleBytes=sizeof(float)*9;
constexpr size_t kCompactNodeBytes=32;
// 单轴 slab 区间：进入/离开参数排序后并入 [near,far]。
inline void slabAxis(double _low,double _high,double _origin,double _inverse,double& _near,double& _far) {
  double lo=(_low-1e-6-_origin)*_inverse, hi=(_high+1e-6-_origin)*_inverse;
  if(lo>hi)std::swap(lo,hi);
  _near=std::max(_near,lo); _far=std::min(_far,hi);
}
// Slab 方法：分别计算射线在三个轴向区间的进入/离开参数，取交集 [near,far]。
// parallel_mask 的第 a 位表示 |ray(a)|<1e-12：该轴不能除以近零方向分量，只检查起点是否在区间内。
// 该掩码每次射线只算一遍，因此逐节点判断不再重复取方向分量与比较。
bool boxHit(const Eigen::Vector3f& low, const Eigen::Vector3f& high,
            const Eigen::Vector3d& origin,const Eigen::Vector3d& inverse_ray,int parallel_mask,
            double far, double& near) {
  near = 0;
  if (parallel_mask==0) {
    // 常见情形：三轴都不与射线平行，省掉逐轴平行判断。
    for (int a=0; a<3; ++a) {
      slabAxis(low(a),high(a),origin(a),inverse_ray(a),near,far);
      if(near>far)return false;
    }
    return true;
  }
  for (int a=0; a<3; ++a) {
    if (parallel_mask&(1<<a)) {
      if (origin(a)<low(a)-1e-6 || origin(a)>high(a)+1e-6) return false;
      continue;
    }
    slabAxis(low(a),high(a),origin(a),inverse_ray(a),near,far);
    if(near>far)return false;
  }
  return true;
}

// 单条射线一次 raycast 调用的完整计数。
struct RayStat {
  uint32_t pops_total=0,internal_pops=0,leaf_pops=0;
  uint32_t pruned_pops=0,pruned_internal_pops=0,pruned_leaf_pops=0;
  uint32_t tri_tests=0,tri_det_reject=0,tri_bary_reject=0,tri_d_before_origin=0,tri_d_behind_best=0,tri_hits=0;
  uint32_t box_calls=0,box_true=0,stack_max=1;
  uint32_t max_internal_depth=0,max_leaf_depth=0,max_pruned_depth=0;
  uint32_t leaf_entry_le_final=0,leaf_entry_gt_final=0,tri_front=0,tri_behind=0;
  uint32_t behind_before_hit_leaves=0,behind_after_hit_leaves=0;
  uint32_t behind_before_hit_tri=0,behind_after_hit_tri=0;
  double max_depth=0,best=0;
  uint8_t found=0,root_miss=0,limit_node=0,limit_stack=0;
};
struct ProbeState {
  std::vector<RayStat> rays;
  unsigned long long best_updates=0;
  size_t tri_count=0,node_count=0;
};
// 故意不析构：退出时的汇总报告与逐射线转储都要在 main 返回后读取这份状态。
ProbeState& State(){ static ProbeState* s=new ProbeState(); return *s; }

std::ofstream*& RayStreamSlot();
void EmitJson(const char* path);
struct Emitter {
  ~Emitter(){
    if(auto* rays=RayStreamSlot()){rays->flush();rays->close();}
    const char* path=std::getenv("BVH_COUNTS_OUT");
    if(path&&*path)EmitJson(path);
  }
} g_emitter;

// 桶标签明确为 (lower, upper]，最后一个是溢出桶 upper=inf，标签不再重复。
void EmitHistogram(std::FILE* out,const char* name,const std::vector<uint32_t>& v,bool comma){
  static const uint32_t kUpper[]={0,1,2,4,8,16,32,64,128,256,512,1024,2048,4096};
  constexpr size_t kBands=sizeof(kUpper)/sizeof(kUpper[0]);
  std::vector<unsigned long long> counts(kBands+1,0);
  for(uint32_t x:v){
    size_t band=kBands;  // 默认溢出桶
    for(size_t i=0;i<kBands;++i){ if(x<=kUpper[i]){band=i;break;} }
    ++counts[band];
  }
  std::fprintf(out,"    \"%s\": [",name);
  for(size_t i=0;i<kBands;++i)
    std::fprintf(out,"%s{\"le\": %u, \"count\": %llu}",i?", ":"",kUpper[i],counts[i]);
  std::fprintf(out,", {\"gt\": 4096, \"count\": %llu}]%s\n",counts[kBands],comma?",":"");
}

void EmitJson(const char* path){
  const auto& s=State();
  std::FILE* out=std::fopen(path,"w");
  if(!out)return;
  auto sorted=[&](uint32_t RayStat::* field){
    std::vector<uint32_t> v; v.reserve(s.rays.size());
    for(const auto& r:s.rays)v.push_back(r.*field);
    std::sort(v.begin(),v.end()); return v;
  };
  auto pct=[&](const std::vector<uint32_t>& v,double p)->double{
    if(v.empty())return 0.0;
    return static_cast<double>(v[static_cast<size_t>(std::llround(p*(v.size()-1)))]);
  };
  auto emit_stats=[&](const char* name,const std::vector<uint32_t>& v,bool comma){
    long double t=0; for(auto x:v)t+=x;
    double mean=v.empty()?0.0:static_cast<double>(t/v.size());
    std::fprintf(out,"    \"%s\": {\"mean\": %.6f, \"p50\": %.1f, \"p95\": %.1f, \"p99\": %.1f, \"max\": %.1f}%s\n",
      name,mean,pct(v,0.50),pct(v,0.95),pct(v,0.99),v.empty()?0.0:static_cast<double>(v.back()),comma?",":"");
  };
  unsigned long long box_calls=0,box_true=0,internal_pops=0,leaf_pops=0,tri_tests=0,pops=0;
  unsigned long long pruned=0,pruned_internal=0,pruned_leaf=0;
  unsigned long long det=0,bary=0,d_before=0,d_behind=0,hits=0;
  unsigned long long le_final=0,gt_final=0,tri_front=0,tri_behind=0;
  unsigned long long bbh_l=0,bah_l=0,bbh_t=0,bah_t=0;
  unsigned long long found=0,root_miss=0,limit_node=0,limit_stack=0;
  unsigned max_internal_depth=0,max_leaf_depth=0;
  for(const auto& r:s.rays){
    box_calls+=r.box_calls;box_true+=r.box_true;internal_pops+=r.internal_pops;leaf_pops+=r.leaf_pops;
    tri_tests+=r.tri_tests;pops+=r.pops_total;pruned+=r.pruned_pops;pruned_internal+=r.pruned_internal_pops;
    pruned_leaf+=r.pruned_leaf_pops;det+=r.tri_det_reject;bary+=r.tri_bary_reject;d_before+=r.tri_d_before_origin;
    d_behind+=r.tri_d_behind_best;hits+=r.tri_hits;le_final+=r.leaf_entry_le_final;gt_final+=r.leaf_entry_gt_final;
    tri_front+=r.tri_front;tri_behind+=r.tri_behind;bbh_l+=r.behind_before_hit_leaves;bah_l+=r.behind_after_hit_leaves;
    bbh_t+=r.behind_before_hit_tri;bah_t+=r.behind_after_hit_tri;found+=r.found;root_miss+=r.root_miss;
    limit_node+=r.limit_node;limit_stack+=r.limit_stack;
    max_internal_depth=std::max(max_internal_depth,r.max_internal_depth);
    max_leaf_depth=std::max(max_leaf_depth,r.max_leaf_depth);
  }
  std::fprintf(out,"{\n");
  std::fprintf(out,"  \"map\": {\"triangles\": %zu, \"nodes\": %zu, \"leaves\": %llu, \"leaf_limit\": %u, \"node_visit_limit\": %d, \"stack_slots\": 64},\n",
    s.tri_count,s.node_count,static_cast<unsigned long long>((s.node_count+1)/2),kLeafTriangleLimit,kNodeVisitLimit);
  std::fprintf(out,"  \"tree_depth\": {\"root_depth\": 0, \"max_internal_depth\": %u, \"max_leaf_depth\": %u},\n",
    max_internal_depth,max_leaf_depth);
  std::fprintf(out,"  \"totals\": {\n");
  std::fprintf(out,"    \"raycast_calls\": %zu, \"found\": %llu, \"tri_hits\": %llu, \"best_updates\": %llu,\n",
    s.rays.size(),found,hits,s.best_updates);
  std::fprintf(out,"    \"box_calls\": %llu, \"box_true\": %llu, \"pops_total\": %llu,\n",box_calls,box_true,pops);
  std::fprintf(out,"    \"internal_pops\": %llu, \"leaf_pops\": %llu, \"pruned_pops\": %llu,\n",internal_pops,leaf_pops,pruned);
  std::fprintf(out,"    \"pruned_internal_pops\": %llu, \"pruned_leaf_pops\": %llu,\n",pruned_internal,pruned_leaf);
  std::fprintf(out,"    \"tri_tests\": %llu\n",tri_tests);
  std::fprintf(out,"  },\n");
  std::fprintf(out,"  \"tri_test_outcomes\": {\n");
  std::fprintf(out,"    \"det_parallel_reject\": %llu, \"barycentric_reject\": %llu,\n",det,bary);
  std::fprintf(out,"    \"depth_before_origin_reject\": %llu, \"depth_behind_best_reject\": %llu, \"hits\": %llu\n",
    d_before,d_behind,hits);
  std::fprintf(out,"  },\n");
  // 口径：仅按“已知最终命中深度”判断本树叶子的进入深度是否超过它；不表示其他加速结构的理论下界。
  std::fprintf(out,"  \"final_hit_depth_caliber\": {\n");
  std::fprintf(out,"    \"leaf_entry_le_final_best\": %llu, \"leaf_entry_gt_final_best\": %llu,\n",le_final,gt_final);
  std::fprintf(out,"    \"tri_tests_entry_le_final_best\": %llu, \"tri_tests_entry_gt_final_best\": %llu,\n",tri_front,tri_behind);
  std::fprintf(out,"    \"gt_final_best_before_first_hit_leaves\": %llu, \"gt_final_best_after_first_hit_leaves\": %llu,\n",bbh_l,bah_l);
  std::fprintf(out,"    \"gt_final_best_before_first_hit_tri_tests\": %llu, \"gt_final_best_after_first_hit_tri_tests\": %llu\n",bbh_t,bah_t);
  std::fprintf(out,"  },\n");
  std::fprintf(out,"  \"failures\": {\"root_miss\": %llu, \"node_visit_limit\": %llu, \"stack_limit\": %llu},\n",
    root_miss,limit_node,limit_stack);
  std::fprintf(out,"  \"per_ray\": {\n");
  emit_stats("pops_total",sorted(&RayStat::pops_total),true);
  emit_stats("internal_pops",sorted(&RayStat::internal_pops),true);
  emit_stats("leaf_pops",sorted(&RayStat::leaf_pops),true);
  emit_stats("tri_tests",sorted(&RayStat::tri_tests),true);
  emit_stats("box_calls",sorted(&RayStat::box_calls),true);
  emit_stats("box_true",sorted(&RayStat::box_true),true);
  emit_stats("pruned_pops",sorted(&RayStat::pruned_pops),true);
  emit_stats("stack_max",sorted(&RayStat::stack_max),true);
  emit_stats("max_leaf_depth",sorted(&RayStat::max_leaf_depth),false);
  std::fprintf(out,"  },\n");
  std::fprintf(out,"  \"histograms\": {\n");
  EmitHistogram(out,"pops_total",sorted(&RayStat::pops_total),true);
  EmitHistogram(out,"leaf_pops",sorted(&RayStat::leaf_pops),true);
  EmitHistogram(out,"tri_tests",sorted(&RayStat::tri_tests),false);
  std::fprintf(out,"  }\n");
  std::fprintf(out,"}\n");
  std::fclose(out);
}

// 逐射线转储流：同样故意泄漏，由 Emitter 在退出时显式 flush/close，避免静态析构顺序问题。
std::ofstream*& RayStreamSlot(){ static std::ofstream* s=nullptr; return s; }
std::ofstream* RayStream(){
  auto& slot=RayStreamSlot();
  if(!slot){
    const char* path=std::getenv("BVH_RAYS_OUT");
    if(!path||!*path)return nullptr;
    slot=new std::ofstream(path,std::ios::trunc);
  }
  return slot;
}
void DumpRay(const Eigen::Vector3d& origin,const Eigen::Vector3d& ray,double max_depth,const RayStat& r){
  std::ofstream* out=RayStream();
  if(!out||!*out)return;
  char buf[640];
  std::snprintf(buf,sizeof(buf),
    "{\"o\":[%.17g,%.17g,%.17g],\"r\":[%.17g,%.17g,%.17g],\"m\":%.17g,\"b\":%.17g,\"f\":%u,"
    "\"pops\":%u,\"ip\":%u,\"lp\":%u,\"pp\":%u,\"t\":%u,\"bc\":%u,\"bt\":%u,\"sm\":%u,"
    "\"ild\":%u,\"lld\":%u,\"le\":%u,\"gt\":%u,\"tf\":%u,\"tb\":%u,\"rm\":%u,\"ln\":%u,\"ls\":%u}\n",
    origin.x(),origin.y(),origin.z(),ray.x(),ray.y(),ray.z(),max_depth,r.best,r.found,
    r.pops_total,r.internal_pops,r.leaf_pops,r.pruned_pops,r.tri_tests,r.box_calls,r.box_true,r.stack_max,
    r.max_internal_depth,r.max_leaf_depth,r.leaf_entry_le_final,r.leaf_entry_gt_final,r.tri_front,r.tri_behind,
    r.root_miss,r.limit_node,r.limit_stack);
  out->write(buf,std::strlen(buf));
}
}  // namespace

TerrainMap::TerrainMap(std::vector<Triangle> triangles) {
  if(triangles.empty() || triangles.size()>kMaxTriangles)
    throw std::invalid_argument("terrain triangle count must be 1..1000000");
  // 拒绝非有限顶点；退化三角形直接丢弃，不能凭空为其构造法向或平面。
  for(const auto& t:triangles) {
    for(const auto& p:t)if(!p.allFinite() || p.cwiseAbs().maxCoeff()>100000)
      throw std::invalid_argument("terrain vertex invalid");
    const Eigen::Vector3d a=(t[1]-t[0]).cast<double>(), b=(t[2]-t[0]).cast<double>();
    if(a.cross(b).squaredNorm()>1e-16)triangles_.push_back(t);
  }
  if(triangles_.empty())throw std::invalid_argument("terrain has no nondegenerate faces");
  order_.resize(triangles_.size());std::iota(order_.begin(),order_.end(),0);
  // 中位数二分树的完整层数给出节点容量上界，避免建树过程中反复扩容。
  size_t leaf_capacity=1;
  while(leaf_capacity*kLeafTriangleLimit<triangles_.size())leaf_capacity*=2;
  nodes_.reserve(2*leaf_capacity-1);build(0,order_.size());
  // 建树后按索引重排三角形，叶子可直接连续访问，临时顺序表随即释放。
  std::vector<Triangle> reordered;reordered.reserve(triangles_.size());
  for(const auto index:order_)reordered.push_back(triangles_[index]);
  triangles_.swap(reordered);std::vector<uint32_t>().swap(order_);
  parallel_thresholds_.reserve(triangles_.size());
  for(const auto& triangle:triangles_){
    const Eigen::Vector3d vertex=triangle[0].cast<double>();
    const Eigen::Vector3d e1=triangle[1].cast<double>()-vertex,e2=triangle[2].cast<double>()-vertex;
    parallel_thresholds_.push_back(1e-10*e1.norm()*e2.norm());
  }
  State().tri_count=triangles_.size();State().node_count=nodes_.size();
}

std::shared_ptr<const TerrainMap> TerrainMap::load(const std::filesystem::path& path) {
  static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559);
  std::ifstream file(path,std::ios::binary|std::ios::ate);
  if(!file)throw std::runtime_error("cannot read terrain: "+path.string());
  const auto bytes=file.tellg();
  // 紧凑格式按 magic 识别，直接转到单遍预构建加载；其余仍按原始 float32 顶点数组解析。
  // 两条路径的校验各自独立，识别到 magic 后不会退回原始解析。
  if(bytes>=static_cast<std::streamoff>(sizeof(kCompactMagic))) {
    char magic[sizeof(kCompactMagic)]{};
    file.seekg(0);
    if(file.read(magic,sizeof(magic)) && std::memcmp(magic,kCompactMagic,sizeof(kCompactMagic))==0)
      return loadCompact(path);
  }
  if(bytes<=0 || bytes%36!=0 || bytes/36>static_cast<std::streamoff>(kMaxTriangles))
    throw std::runtime_error("terrain must be raw little-endian float32 Nx3x3, 1..1000000 faces");
  file.seekg(0);std::vector<Triangle> triangles(static_cast<size_t>(bytes/36));
  // 文件无头，每面 9 个 float32；显式拼小端字节，再复制位模式，避免宿主字节序影响。
  for(auto& t:triangles)for(auto& p:t)for(int a=0;a<3;++a) {
    unsigned char b[4];if(!file.read(reinterpret_cast<char*>(b),4))throw std::runtime_error("terrain truncated");
    uint32_t word=uint32_t(b[0])|(uint32_t(b[1])<<8)|(uint32_t(b[2])<<16)|(uint32_t(b[3])<<24);
    float value;std::memcpy(&value,&word,4);p(a)=value;
  }
  return std::make_shared<const TerrainMap>(std::move(triangles));
}

TerrainMap::TerrainMap(std::vector<Triangle> triangles,std::vector<Node> nodes,
                       std::vector<double> parallel_thresholds)
  : triangles_(std::move(triangles)),parallel_thresholds_(std::move(parallel_thresholds)),
    nodes_(std::move(nodes)) {
  if(triangles_.empty()||nodes_.empty()||parallel_thresholds_.size()!=triangles_.size())
    throw std::invalid_argument("prebuilt terrain arrays are inconsistent");
  State().tri_count=triangles_.size();State().node_count=nodes_.size();
}

bool TerrainMap::saveCompact(const std::filesystem::path& path) const {
  static_assert(sizeof(Node)==kCompactNodeBytes,"terrain node must be 32 bytes");
  static_assert(sizeof(CompactHeader)==40,"compact header must be 40 bytes");
  static_assert(sizeof(Triangle)==36,"terrain triangle must be 36 bytes");
  static_assert(sizeof(float)==4&&sizeof(double)==8&&std::numeric_limits<double>::is_iec559,
                "compact terrain requires IEEE-754 float32/float64");
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
  throw std::runtime_error("compact terrain requires a little-endian host");
#endif
  CompactHeader header{};
  std::memcpy(header.magic,kCompactMagic,sizeof(kCompactMagic));
  header.version=kCompactVersion;
  header.triangles=static_cast<uint32_t>(triangles_.size());
  header.nodes=static_cast<uint32_t>(nodes_.size());
  header.leaf_limit=kLeafTriangleLimit;
  header.flags=kCompactFlagThresholdsFloat64;
  std::ofstream file(path,std::ios::binary|std::ios::trunc);
  if(!file)return false;
  file.write(reinterpret_cast<const char*>(&header),sizeof(header));
  file.write(reinterpret_cast<const char*>(triangles_.data()),
             static_cast<std::streamsize>(triangles_.size()*kCompactTriangleBytes));
  file.write(reinterpret_cast<const char*>(nodes_.data()),
             static_cast<std::streamsize>(nodes_.size()*kCompactNodeBytes));
  file.write(reinterpret_cast<const char*>(parallel_thresholds_.data()),
             static_cast<std::streamsize>(parallel_thresholds_.size()*sizeof(double)));
  return file.good();
}

std::shared_ptr<const TerrainMap> TerrainMap::loadCompact(const std::filesystem::path& path) {
  static_assert(sizeof(Node)==kCompactNodeBytes,"terrain node must be 32 bytes");
  static_assert(sizeof(CompactHeader)==40,"compact header must be 40 bytes");
  static_assert(sizeof(Triangle)==36,"terrain triangle must be 36 bytes");
  static_assert(sizeof(float)==4&&sizeof(double)==8&&std::numeric_limits<float>::is_iec559&&
                std::numeric_limits<double>::is_iec559,
                "compact terrain requires IEEE-754 float32/float64");
  // 文件按主机字节序直接写结构体与数值块，因此只接受小端目标。
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
  throw std::runtime_error("compact terrain requires a little-endian host");
#endif
  std::ifstream file(path,std::ios::binary|std::ios::ate);
  if(!file)throw std::runtime_error("cannot read compact terrain: "+path.string());
  const auto bytes=file.tellg();
  if(bytes<static_cast<std::streamoff>(sizeof(CompactHeader)))
    throw std::runtime_error("compact terrain is truncated");
  file.seekg(0);
  CompactHeader header{};
  if(!file.read(reinterpret_cast<char*>(&header),sizeof(header)))
    throw std::runtime_error("compact terrain header unreadable");
  if(std::memcmp(header.magic,kCompactMagic,sizeof(kCompactMagic))!=0||header.version!=kCompactVersion)
    throw std::runtime_error("compact terrain magic or version mismatch");
  if(header.flags!=kCompactFlagThresholdsFloat64)
    throw std::runtime_error("compact terrain flags unsupported");
  if(header.triangles==0||header.triangles>kMaxTriangles||header.nodes==0||
     header.leaf_limit==0||header.leaf_limit>kLeafTriangleLimit)
    throw std::runtime_error("compact terrain counts out of range");
  // 节点数上界：中位数二分得到满二叉树，节点数不超过 2*叶子-1，而叶子数不超过三角形数。
  if(header.nodes>2ull*header.triangles-1)
    throw std::runtime_error("compact terrain node count exceeds tree bound");
  const size_t expected=sizeof(CompactHeader)+static_cast<size_t>(header.triangles)*kCompactTriangleBytes+
                        static_cast<size_t>(header.nodes)*kCompactNodeBytes+
                        static_cast<size_t>(header.triangles)*sizeof(double);
  if(static_cast<size_t>(bytes)!=expected)
    throw std::runtime_error("compact terrain size mismatch");

  // 单遍读取：三个数组各一次分配，直接读进最终缓冲，不构造中间副本。
  std::vector<Triangle> triangles(header.triangles);
  if(!file.read(reinterpret_cast<char*>(triangles.data()),
                static_cast<std::streamsize>(triangles.size()*kCompactTriangleBytes)))
    throw std::runtime_error("compact terrain triangles unreadable");
  std::vector<Node> nodes(header.nodes);
  if(!file.read(reinterpret_cast<char*>(nodes.data()),
                static_cast<std::streamsize>(nodes.size()*kCompactNodeBytes)))
    throw std::runtime_error("compact terrain nodes unreadable");
  std::vector<double> thresholds(header.triangles);
  if(!file.read(reinterpret_cast<char*>(thresholds.data()),
                static_cast<std::streamsize>(thresholds.size()*sizeof(double))))
    throw std::runtime_error("compact terrain thresholds unreadable");

  // 用常量额外内存校验顶点、阈值、包围盒与索引：损坏产物不能进入 raycast。
  for(const auto& triangle:triangles)for(const auto& point:triangle)
    if(!point.allFinite()||point.cwiseAbs().maxCoeff()>100000)
      throw std::runtime_error("compact terrain vertex invalid");
  for(const auto threshold:thresholds)
    if(!std::isfinite(threshold)||threshold<0.0)
      throw std::runtime_error("compact terrain threshold invalid");
  const size_t triangle_count=triangles.size();
  for(size_t index=0;index<nodes.size();++index) {
    const Node& node=nodes[index];
    if(!node.low.allFinite()||!node.high.allFinite()||(node.low.array()>node.high.array()).any())
      throw std::runtime_error("compact terrain node box invalid");
    if(node.second>0) {
      // 叶子：first/count 必须落在三角形数组内。
      if(node.second>static_cast<int32_t>(kLeafTriangleLimit)||
         static_cast<size_t>(node.first)+static_cast<size_t>(node.second)>triangle_count)
        throw std::runtime_error("compact terrain leaf range invalid");
      continue;
    }
    if(node.second==0)throw std::runtime_error("compact terrain node has no children");
    // 取负前先排除 INT32_MIN：-INT32_MIN 是有符号溢出。
    if(node.second==std::numeric_limits<int32_t>::min())
      throw std::runtime_error("compact terrain child index invalid");
    // 内部节点：两个孩子索引在数组内且严格大于父节点，预序编号即保证无环、遍历可终止。
    const uint32_t left=node.first;
    const uint32_t right=static_cast<uint32_t>(-static_cast<int64_t>(node.second));
    if(left<=index||right<=index||left>=nodes.size()||right>=nodes.size())
      throw std::runtime_error("compact terrain child index invalid");
  }
  return std::shared_ptr<const TerrainMap>(
      new TerrainMap(std::move(triangles),std::move(nodes),std::move(thresholds)));
}

uint32_t TerrainMap::build(uint32_t begin,uint32_t end) {
  Node node;node.low=Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity());
  node.high=-node.low;node.first=begin;node.second=static_cast<int32_t>(end-begin);
  for(uint32_t i=begin;i<end;++i)for(const auto& p:triangles_[order_[i]]) {
    node.low=node.low.cwiseMin(p);node.high=node.high.cwiseMax(p);
  }
  const uint32_t id=nodes_.size();nodes_.push_back(node);
  // 包围盒最长轴按三角形重心中位数二分；小叶子减少同一包围盒内的无关三角形测试。
  if(end-begin>kLeafTriangleLimit) {
    Eigen::Index axis; (node.high-node.low).maxCoeff(&axis);
    const auto mid=begin+(end-begin)/2;
    std::nth_element(order_.begin()+begin,order_.begin()+mid,order_.begin()+end,
      [&](uint32_t a,uint32_t b){const auto& x=triangles_[a];const auto& y=triangles_[b];
        return x[0](axis)+x[1](axis)+x[2](axis)<y[0](axis)+y[1](axis)+y[2](axis);});
    const auto left=build(begin,mid),right=build(mid,end);
    nodes_[id].first=left;nodes_[id].second=-static_cast<int32_t>(right);
  }
  return id;
}

bool TerrainMap::raycast(const Eigen::Vector3d& origin,const Eigen::Vector3d& ray,
                         double max_depth,Hit& hit) const {
  RayStat stat;stat.max_depth=max_depth;stat.best=max_depth;
  auto finish=[&](bool result){
    // 命中深度确定后再区分进入深度是否超过最终 best：超过者在本树按最终命中深度本可剪枝。
    stat.found=result?1:0;
    if(result)stat.best=hit.depth_m;
  };
  if(nodes_.empty()||!origin.allFinite()||!ray.allFinite()||!std::isfinite(max_depth)||max_depth<=0){
    State().rays.push_back(stat);return false;
  }
  const double ray_norm=ray.norm();
  if(ray_norm<1e-9){State().rays.push_back(stat);return false;}
  Eigen::Vector3d inverse_ray=Eigen::Vector3d::Zero();
  int parallel_mask=0;
  for(int axis=0;axis<3;++axis){
    if(std::abs(ray(axis))<1e-12)parallel_mask|=1<<axis;
    else inverse_ray(axis)=1/ray(axis);
  }
  double root_near;
  ++stat.box_calls;
  if(!boxHit(nodes_[0].low,nodes_[0].high,origin,inverse_ray,parallel_mask,max_depth,root_near)){
    stat.root_miss=1;State().rays.push_back(stat);return false;
  }
  ++stat.box_true;
  struct Visit { uint32_t node; double near; uint16_t depth; };
  // 每个有效槽位在入栈时完整赋值，未使用槽位无需清零。
  std::array<Visit,64> stack;size_t pending=1;stack[0]={0,root_near,0};
  int visits=0;bool found=false;double best=max_depth;
  // 每个出栈叶子记录进入深度、三角形数与出栈时是否已有命中，用于事后按最终 best 分类。
  struct LeafLog { double near; uint32_t tris; bool found_at_pop; };
  std::vector<LeafLog> leaf_log;
  while(pending) {
    // 超过资源上限时保守失败，未遍历完的结果不能证明是最近可见表面。
    if(++visits>kNodeVisitLimit){stat.pops_total=static_cast<uint32_t>(visits);stat.limit_node=1;finish(false);State().rays.push_back(stat);return false;}
    const auto visit=stack[--pending];
    // 入栈时已验证包围盒；最近命中缩短后，只需比较缓存的进入深度。
    if(visit.near>best){
      ++stat.pruned_pops;
      const auto& pn=nodes_[visit.node];
      if(pn.second>0)++stat.pruned_leaf_pops;else ++stat.pruned_internal_pops;
      if(visit.depth>stat.max_pruned_depth)stat.max_pruned_depth=visit.depth;
      continue;
    }
    const auto& n=nodes_[visit.node];
    if(n.second<=0) {
      ++stat.internal_pops;
      if(visit.depth>stat.max_internal_depth)stat.max_internal_depth=visit.depth;
      const uint32_t left=n.first,right=static_cast<uint32_t>(-static_cast<int64_t>(n.second));
      double a,b;const auto& l=nodes_[left];const auto& r=nodes_[right];
      stat.box_calls+=2;
      const bool hl=boxHit(l.low,l.high,origin,inverse_ray,parallel_mask,best,a),hr=boxHit(r.low,r.high,origin,inverse_ray,parallel_mask,best,b);
      stat.box_true+=static_cast<uint32_t>(hl)+static_cast<uint32_t>(hr);
      if(pending+2>stack.size()){stat.pops_total=static_cast<uint32_t>(visits);stat.limit_stack=1;finish(false);State().rays.push_back(stat);return false;}
      // 栈后进先出，较近子树最后压入、最先处理；best 随命中缩短，可提前剪枝远处节点。
      if(hl&&hr){
        if(a<b){stack[pending++]={right,b,static_cast<uint16_t>(visit.depth+1)};stack[pending++]={left,a,static_cast<uint16_t>(visit.depth+1)};}
        else{stack[pending++]={left,a,static_cast<uint16_t>(visit.depth+1)};stack[pending++]={right,b,static_cast<uint16_t>(visit.depth+1)};}
      }else if(hl)stack[pending++]={left,a,static_cast<uint16_t>(visit.depth+1)};else if(hr)stack[pending++]={right,b,static_cast<uint16_t>(visit.depth+1)};
      if(pending>stat.stack_max)stat.stack_max=static_cast<uint32_t>(pending);
      continue;
    }
    ++stat.leaf_pops;
    if(visit.depth>stat.max_leaf_depth)stat.max_leaf_depth=visit.depth;
    const uint32_t leaf_begin=n.first,leaf_count=static_cast<uint32_t>(n.second);
    stat.tri_tests+=leaf_count;
    leaf_log.push_back(LeafLog{visit.near,leaf_count,found});
    for(uint32_t i=leaf_begin;i<leaf_begin+leaf_count;++i) {
      const auto& t=triangles_[i];const Eigen::Vector3d v=t[0].cast<double>();
      const Eigen::Vector3d e1=t[1].cast<double>()-v,e2=t[2].cast<double>()-v;
      // Möller–Trumbore 求解 origin+d*ray=v+u*e1+w*e2；u,w 是重心坐标，d 是射线参数。
      // det 接近零表示射线与面近乎平行；u≥0、w≥0、u+w≤1 才落在三角形内。
      const Eigen::Vector3d p=ray.cross(e2);const double det=e1.dot(p);
      if(std::abs(det)<parallel_thresholds_[i]*ray_norm){++stat.tri_det_reject;continue;}
      const Eigen::Vector3d s=origin-v;
      const double inverse_det=1/det;
      const double u=s.dot(p)*inverse_det;
      if(u< -1e-7){++stat.tri_bary_reject;continue;}
      const Eigen::Vector3d q=s.cross(e1);
      const double w=ray.dot(q)*inverse_det;
      if(w< -1e-7||u+w>1+1e-7){++stat.tri_bary_reject;continue;}
      const double d=e2.dot(q)*inverse_det;
      if(d<1e-6){++stat.tri_d_before_origin;continue;}
      if(d>best){++stat.tri_d_behind_best;continue;}
      best=d;found=true;hit.depth_m=d;hit.point=origin+d*ray;hit.normal=e1.cross(e2).normalized();
      ++stat.tri_hits;++State().best_updates;
    }
  }
  stat.pops_total=static_cast<uint32_t>(visits);
  stat.best=found?best:max_depth;
  const double final_best=best;
  for(const auto& entry:leaf_log){
    if(entry.near<=final_best){++stat.leaf_entry_le_final;stat.tri_front+=entry.tris;}
    else{
      ++stat.leaf_entry_gt_final;stat.tri_behind+=entry.tris;
      if(!entry.found_at_pop){++stat.behind_before_hit_leaves;stat.behind_before_hit_tri+=entry.tris;}
      else{++stat.behind_after_hit_leaves;stat.behind_after_hit_tri+=entry.tris;}
    }
  }
  finish(found);
  if(std::getenv("BVH_RAYS_OUT"))DumpRay(origin,ray,max_depth,stat);
  State().rays.push_back(stat);
  return found;
}
size_t TerrainMap::storageBytes() const {
  return triangles_.capacity()*sizeof(Triangle)+order_.capacity()*sizeof(uint32_t)+nodes_.capacity()*sizeof(Node)+parallel_thresholds_.capacity()*sizeof(double);
}
}  // namespace companion

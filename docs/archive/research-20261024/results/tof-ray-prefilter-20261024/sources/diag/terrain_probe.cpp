/**
 * @file terrain.cpp
 * @brief 三角网格校验、AABB 索引构建和最近射线交点计算。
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
// 诊断计数：统计固定输入窗口内叶子三角形判定分布，只做整数累加，不参与几何计算。
struct RayPrefilterCounters {
  uint64_t leaf_triangles=0,det_gate=0,prefilter_reject=0,prefilter_violation=0,
           prefilter_fallback=0,u_reject=0,w_reject=0,depth_reject=0,hit=0;
};
RayPrefilterCounters g_ray_prefilter_counters;
// 进程退出时把计数写成一行 JSON；路径取自 TOF_RAY_DIAG 环境变量，未设置则不输出。
// prefilter_violation 对每个前置拒绝的三角形重算原式 u，统计未满足 u<-1e-7 的次数，应为 0。
struct RayPrefilterReport {
  ~RayPrefilterReport() {
    const char* path=std::getenv("TOF_RAY_DIAG");
    if(path==nullptr)return;
    std::FILE* file=std::fopen(path,"w");
    if(file==nullptr)return;
    const RayPrefilterCounters& c=g_ray_prefilter_counters;
    std::fprintf(file,
      "{\"leaf_triangles\":%llu,\"det_gate\":%llu,\"prefilter_reject\":%llu,"
      "\"prefilter_violation\":%llu,\"prefilter_fallback\":%llu,\"u_reject\":%llu,"
      "\"w_reject\":%llu,\"depth_reject\":%llu,\"hit\":%llu}\n",
      static_cast<unsigned long long>(c.leaf_triangles),
      static_cast<unsigned long long>(c.det_gate),
      static_cast<unsigned long long>(c.prefilter_reject),
      static_cast<unsigned long long>(c.prefilter_violation),
      static_cast<unsigned long long>(c.prefilter_fallback),
      static_cast<unsigned long long>(c.u_reject),
      static_cast<unsigned long long>(c.w_reject),
      static_cast<unsigned long long>(c.depth_reject),
      static_cast<unsigned long long>(c.hit));
    std::fclose(file);
  }
};
RayPrefilterReport g_ray_prefilter_report;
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
}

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
  if(nodes_.empty()||!origin.allFinite()||!ray.allFinite()||!std::isfinite(max_depth)||max_depth<=0)return false;
  const double ray_norm=ray.norm();
  if(ray_norm<1e-9)return false;
  Eigen::Vector3d inverse_ray=Eigen::Vector3d::Zero();
  int parallel_mask=0;
  for(int axis=0;axis<3;++axis){
    if(std::abs(ray(axis))<1e-12)parallel_mask|=1<<axis;
    else inverse_ray(axis)=1/ray(axis);
  }
  double root_near;
  if(!boxHit(nodes_[0].low,nodes_[0].high,origin,inverse_ray,parallel_mask,max_depth,root_near))return false;
  struct Visit { uint32_t node; double near; };
  // 每个有效槽位在入栈时完整赋值，未使用槽位无需清零。
  std::array<Visit,64> stack;size_t pending=1;stack[0]={0,root_near};
  int visits=0;bool found=false;double best=max_depth;
  while(pending) {
    // 超过资源上限时保守失败，未遍历完的结果不能证明是最近可见表面。
    if(++visits>kNodeVisitLimit)return false;
    const auto visit=stack[--pending];
    // 入栈时已验证包围盒；最近命中缩短后，只需比较缓存的进入深度。
    if(visit.near>best)continue;
    const auto& n=nodes_[visit.node];
    if(n.second<=0) {
      const uint32_t left=n.first,right=static_cast<uint32_t>(-static_cast<int64_t>(n.second));
      double a,b;const auto& l=nodes_[left];const auto& r=nodes_[right];
      const bool hl=boxHit(l.low,l.high,origin,inverse_ray,parallel_mask,best,a),hr=boxHit(r.low,r.high,origin,inverse_ray,parallel_mask,best,b);
      if(pending+2>stack.size())return false;
      // 栈后进先出，较近子树最后压入、最先处理；best 随命中缩短，可提前剪枝远处节点。
      if(hl&&hr){
        if(a<b){stack[pending++]={right,b};stack[pending++]={left,a};}
        else{stack[pending++]={left,a};stack[pending++]={right,b};}
      }else if(hl)stack[pending++]={left,a};else if(hr)stack[pending++]={right,b};
      continue;
    }
    const uint32_t leaf_begin=n.first,leaf_count=static_cast<uint32_t>(n.second);
    for(uint32_t i=leaf_begin;i<leaf_begin+leaf_count;++i) {
      const auto& t=triangles_[i];const Eigen::Vector3d v=t[0].cast<double>();
      const Eigen::Vector3d e1=t[1].cast<double>()-v,e2=t[2].cast<double>()-v;
      // Möller–Trumbore 求解 origin+d*ray=v+u*e1+w*e2；u,w 是重心坐标，d 是射线参数。
      // det 接近零表示射线与面近乎平行；u≥0、w≥0、u+w≤1 才落在三角形内。
      const Eigen::Vector3d p=ray.cross(e2);const double det=e1.dot(p);
      ++g_ray_prefilter_counters.leaf_triangles;
      if(std::abs(det)<parallel_thresholds_[i]*ray_norm){++g_ray_prefilter_counters.det_gate;continue;}
      const Eigen::Vector3d s=origin-v;
      const double u_numerator=s.dot(p);
      // 与候选实现同一前置拒绝条件。
      if(std::isfinite(det)&&std::isfinite(u_numerator)&&std::fpclassify(det)==FP_NORMAL&&
         (u_numerator<0)!=(det<0)&&std::abs(u_numerator)>=1e-6*std::abs(det)) {
        ++g_ray_prefilter_counters.prefilter_reject;
        // 重算原式 u，核对前置拒绝一定落在原阈值之外。
        if(!(u_numerator*(1/det)< -1e-7))++g_ray_prefilter_counters.prefilter_violation;
        continue;
      }
      ++g_ray_prefilter_counters.prefilter_fallback;
      const double inverse_det=1/det;
      const double u=u_numerator*inverse_det;
      if(u< -1e-7){++g_ray_prefilter_counters.u_reject;continue;}
      const Eigen::Vector3d q=s.cross(e1);
      const double w=ray.dot(q)*inverse_det;
      if(w< -1e-7||u+w>1+1e-7){++g_ray_prefilter_counters.w_reject;continue;}
      const double d=e2.dot(q)*inverse_det;
      if(d<1e-6||d>best){++g_ray_prefilter_counters.depth_reject;continue;}
      ++g_ray_prefilter_counters.hit;
      best=d;found=true;hit.depth_m=d;hit.point=origin+d*ray;hit.normal=e1.cross(e2).normalized();
    }
  }
  return found;
}
size_t TerrainMap::storageBytes() const {
  return triangles_.capacity()*sizeof(Triangle)+order_.capacity()*sizeof(uint32_t)+nodes_.capacity()*sizeof(Node)+parallel_thresholds_.capacity()*sizeof(double);
}
}

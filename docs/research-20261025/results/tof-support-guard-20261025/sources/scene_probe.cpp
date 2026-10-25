// 场景探针：打印每个 cell 的地图关联与形成观测情况，并输出 fuseTof 结果与接受位姿下的关联核对。
#include "companion/estimator.hpp"
#include "companion/terrain.hpp"
#include <cmath>
#include <cstdio>

using namespace companion;

static constexpr double kFov=1.4;
static constexpr double kNearY=0.35;      // 近处竖面 F1 的 y 范围
static constexpr double kSideX=1.2;       // 侧墙 F2 沿 x 的延伸
static constexpr double kFarYLow=-1.52;   // 远墙 F3 的下边界
static constexpr int kAnomalyRows=3;      // 注入偏移覆盖的行数（前三行，含全部 8 列）
static constexpr double kAnomaly=0.15;    // 注入的轴向深度正偏差，m
static constexpr double kBiasedX=0.12;    // 有偏初值在 x 上的偏移，m
static constexpr double kFarX=0.9;        // 迭代预算边界场景的初值偏移，m

static EstimatorConfig makeConfig() {
  using T=TerrainMap::Triangle;
  EstimatorConfig c;c.initial_covariance*=.02;
  std::vector<T> faces;
  // F1：近处竖直面 x=1，y 限制在 [-kNearY,kNearY]。
  faces.push_back(T{Eigen::Vector3f(1,-kNearY,-4),Eigen::Vector3f(1,kNearY,-4),Eigen::Vector3f(1,kNearY,4)});
  faces.push_back(T{Eigen::Vector3f(1,-kNearY,-4),Eigen::Vector3f(1,kNearY,4),Eigen::Vector3f(1,-kNearY,4)});
  // F2：侧墙 y=0.3，x 限制在 [0,kSideX]。
  faces.push_back(T{Eigen::Vector3f(0,.3f,-4),Eigen::Vector3f(kSideX,.3f,-4),Eigen::Vector3f(kSideX,.3f,4)});
  faces.push_back(T{Eigen::Vector3f(0,.3f,-4),Eigen::Vector3f(kSideX,.3f,4),Eigen::Vector3f(0,.3f,4)});
  // F3：远墙 x=2，y 下边界 kFarYLow。
  faces.push_back(T{Eigen::Vector3f(2,kFarYLow,-4),Eigen::Vector3f(2,3,-4),Eigen::Vector3f(2,3,4)});
  faces.push_back(T{Eigen::Vector3f(2,kFarYLow,-4),Eigen::Vector3f(2,3,4),Eigen::Vector3f(2,kFarYLow,4)});
  c.terrain=std::make_shared<TerrainMap>(std::move(faces));
  c.tof_mounts[0].horizontal_fov_rad=c.tof_mounts[0].vertical_fov_rad=kFov;
  return c;
}

static Eigen::Matrix3d rotation(double r,double p,double y) {
  return (Eigen::AngleAxisd(y,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(p,Eigen::Vector3d::UnitY())*
      Eigen::AngleAxisd(r,Eigen::Vector3d::UnitX())).toRotationMatrix();
}

static TofFrame frameAt(const EstimatorConfig& c,const Pose3& pose,uint64_t stamp) {
  TofFrame frame;frame.sensor_index=0;frame.sim_time_us=stamp;
  const auto& mount=c.tof_mounts[0];
  const Eigen::Matrix3d r=rotation(pose.roll_rad,pose.pitch_rad,pose.yaw_rad);
  const Eigen::Vector3d origin=Eigen::Vector3d(pose.x_m,pose.y_m,pose.z_m)+r*mount.translation_body_m;
  for(int cell=0;cell<64;++cell) {
    TerrainMap::Hit hit;
    const Eigen::Vector3d ray=r*Estimator::tofRayBody(mount,cell/8,cell%8);
    if(c.terrain->raycast(origin,ray,4,hit)){frame.valid[cell]=1;frame.distance_m[cell]=hit.depth_m;}
  }
  return frame;
}

// 按生产门限统计给定位姿下仍形成观测的 cell 数，用于核对接受位姿与检查位姿是否一致。
static int observedCount(const EstimatorConfig& c,const TofFrame& frame,const Pose3& pose) {
  const auto& mount=c.tof_mounts[0];
  const Eigen::Matrix3d r=rotation(pose.roll_rad,pose.pitch_rad,pose.yaw_rad);
  const Eigen::Vector3d origin=Eigen::Vector3d(pose.x_m,pose.y_m,pose.z_m)+r*mount.translation_body_m;
  int observed=0;
  for(int cell=0;cell<64;++cell) {
    if(!frame.valid[cell])continue;
    const double d=frame.distance_m[cell];
    if(d<mount.min_range_m||d>mount.max_range_m)continue;
    const Eigen::Vector3d ray=r*Estimator::tofRayBody(mount,cell/8,cell%8);
    TerrainMap::Hit hit;
    if(!c.terrain->raycast(origin,ray,d+c.terrain_range_gate_m,hit))continue;
    if(std::abs(d-hit.depth_m)>c.terrain_range_gate_m)continue;
    if(std::abs(hit.normal.dot(origin+d*ray-hit.point))>c.terrain_plane_gate_m)continue;
    ++observed;
  }
  return observed;
}

// working 为该场景下 ICP 收敛到的位姿（构造已知），用于独立核对报告口径。
static FusionReport report(const char* tag,const EstimatorConfig& c,const TofFrame& frame,const Pose3& working) {
  Estimator e(c);
  const auto r=e.fuseTof(frame);
  const auto pose=e.estimate().pose;
  const int recomputed=observedCount(c,frame,working);
  const int initial=observedCount(c,frame,c.initial_pose);
  std::printf("[%s] accepted=%d gated=%d reason=%s inliers=%d rms=%.4f fit_t=%.4f fit_yaw=%.4f support=%d/%d "
      "posterior=(%+.4f,%+.4f,%+.4f) recomputed@working=%d initial@prior=%d\n",
      tag,r.accepted,r.gated,r.reason.c_str(),r.inliers,r.innovation_norm,r.fit_translation_m,r.fit_yaw_rad,
      r.support_retained,r.support_initial,pose.x_m,pose.y_m,pose.yaw_rad,recomputed,initial);
  return r;
}

int main() {
  const auto c=makeConfig();
  const Pose3 prior{};
  auto clean=frameAt(c,prior,1000000);
  report("clean",c,clean,prior);
  auto anomaly=clean;
  for(int cell=0;cell<8*kAnomalyRows;++cell)anomaly.distance_m[cell]+=kAnomaly;
  report("anomaly",c,anomaly,prior);
  auto anomalySide=clean;
  for(int cell=0;cell<64;++cell)if(cell%8<3)anomalySide.distance_m[cell]+=kAnomaly;
  report("anomaly-side",c,anomalySide,prior);
  auto biased=makeConfig();biased.initial_pose.x_m=kBiasedX;
  const Pose3 truth{};
  report("biased",biased,frameAt(biased,truth,1000000),truth);
  auto far=makeConfig();far.initial_pose.x_m=kFarX;far.terrain_max_translation_update_m=1.0;
  const auto farFrame=frameAt(far,truth,1000000);
  Estimator farEstimator(far);const auto farReport=farEstimator.fuseTof(farFrame);
  Pose3 derived=far.initial_pose;derived.x_m-=farReport.fit_translation_m;derived.yaw_rad-=farReport.fit_yaw_rad;
  std::printf("[offset-far] accepted=%d gated=%d reason=%s inliers=%d rms=%.4f fit_t=%.5f fit_yaw=%.5f support=%d/%d "
      "recomputed@derived=%d recomputed@prior=%d derived=(%+.5f,%+.5f,%+.5f)\n",
      farReport.accepted,farReport.gated,farReport.reason.c_str(),farReport.inliers,farReport.innovation_norm,
      farReport.fit_translation_m,farReport.fit_yaw_rad,farReport.support_retained,farReport.support_initial,
      observedCount(far,farFrame,derived),observedCount(far,farFrame,far.initial_pose),derived.x_m,derived.y_m,derived.yaw_rad);
  return 0;
}

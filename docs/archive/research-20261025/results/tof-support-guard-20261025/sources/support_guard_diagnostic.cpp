// ToF 地形支持保留诊断：逐 cell 重算报告口径，覆盖拒绝、正常纠偏与已知反例三类输入。
// 编译：g++ -std=c++17 -O1 -I simulation/companion/include -I /usr/include/eigen3
//       support_guard_diagnostic.cpp simulation/companion/src/estimator.cpp
//       simulation/companion/src/terrain.cpp
#include "companion/estimator.hpp"
#include "companion/terrain.hpp"
#include <cmath>
#include <cstdio>

using namespace companion;

static EstimatorConfig corridorConfig() {
  using T=TerrainMap::Triangle;
  EstimatorConfig c;c.initial_covariance*=.02;
  c.terrain=std::make_shared<TerrainMap>(std::vector<T>{
      T{Eigen::Vector3f(1,-.35f,-4),Eigen::Vector3f(1,.35f,-4),Eigen::Vector3f(1,.35f,4)},
      T{Eigen::Vector3f(1,-.35f,-4),Eigen::Vector3f(1,.35f,4),Eigen::Vector3f(1,-.35f,4)},
      T{Eigen::Vector3f(0,.3f,-4),Eigen::Vector3f(1.2f,.3f,-4),Eigen::Vector3f(1.2f,.3f,4)},
      T{Eigen::Vector3f(0,.3f,-4),Eigen::Vector3f(1.2f,.3f,4),Eigen::Vector3f(0,.3f,4)},
      T{Eigen::Vector3f(2,-1.52f,-4),Eigen::Vector3f(2,3,-4),Eigen::Vector3f(2,3,4)},
      T{Eigen::Vector3f(2,-1.52f,-4),Eigen::Vector3f(2,3,4),Eigen::Vector3f(2,-1.52f,4)}});
  c.tof_mounts[0].horizontal_fov_rad=c.tof_mounts[0].vertical_fov_rad=1.4;
  return c;
}

static Eigen::Matrix3d rotation(const Pose3& pose) {
  return (Eigen::AngleAxisd(pose.yaw_rad,Eigen::Vector3d::UnitZ())*
      Eigen::AngleAxisd(pose.pitch_rad,Eigen::Vector3d::UnitY())*
      Eigen::AngleAxisd(pose.roll_rad,Eigen::Vector3d::UnitX())).toRotationMatrix();
}

static TofFrame frameAt(const EstimatorConfig& config,const Pose3& pose,uint64_t stamp) {
  TofFrame frame;frame.sensor_index=0;frame.sim_time_us=stamp;
  const auto& mount=config.tof_mounts[0];
  const Eigen::Matrix3d r=rotation(pose);
  const Eigen::Vector3d origin=Eigen::Vector3d(pose.x_m,pose.y_m,pose.z_m)+r*mount.translation_body_m;
  for(int cell=0;cell<64;++cell) {
    TerrainMap::Hit hit;
    if(config.terrain->raycast(origin,r*Estimator::tofRayBody(mount,cell/8,cell%8),4,hit)) {
      frame.valid[cell]=1;frame.distance_m[cell]=hit.depth_m;
    }
  }
  return frame;
}

static void observation(const EstimatorConfig& config,const TofFrame& frame,const Pose3& pose,int& observed,double& rms) {
  const auto& mount=config.tof_mounts[0];
  const Eigen::Matrix3d r=rotation(pose);
  const Eigen::Vector3d origin=Eigen::Vector3d(pose.x_m,pose.y_m,pose.z_m)+r*mount.translation_body_m;
  double sum=0;observed=0;
  for(int cell=0;cell<64;++cell) {
    if(!frame.valid[cell])continue;
    const double d=frame.distance_m[cell];
    if(d<mount.min_range_m||d>mount.max_range_m)continue;
    const Eigen::Vector3d ray=r*Estimator::tofRayBody(mount,cell/8,cell%8);
    TerrainMap::Hit hit;
    if(!config.terrain->raycast(origin,ray,d+config.terrain_range_gate_m,hit))continue;
    if(std::abs(d-hit.depth_m)>config.terrain_range_gate_m)continue;
    const double residual=hit.normal.dot(origin+d*ray-hit.point);
    if(std::abs(residual)>config.terrain_plane_gate_m)continue;
    sum+=residual*residual;++observed;
  }
  rms=observed?std::sqrt(sum/observed):0.0;
}

static Pose3 candidateOf(const EstimatorConfig& config,const FusionReport& report) {
  Pose3 candidate=config.initial_pose;
  candidate.x_m+=report.fit_dx_m;candidate.y_m+=report.fit_dy_m;
  candidate.yaw_rad=wrapAngle(candidate.yaw_rad+report.fit_yaw_rad);
  return candidate;
}

static void dump(const char* tag,const EstimatorConfig& config,const TofFrame& frame,const Pose3& truth) {
  Estimator estimator(config);
  ImuSample imu;imu.attitude_valid=true;imu.sim_time_us=frame.sim_time_us;estimator.predict(imu);
  const auto report=estimator.fuseTof(frame);
  const auto candidate=candidateOf(config,report);
  const auto posterior=estimator.estimate().pose;
  int observedPrior=0,observedCandidate=0;double rmsPrior=0,rmsCandidate=0;
  observation(config,frame,config.initial_pose,observedPrior,rmsPrior);
  observation(config,frame,candidate,observedCandidate,rmsCandidate);
  std::printf("[%s] accepted=%d gated=%d reason=%s\n",tag,report.accepted,report.gated,report.reason.c_str());
  std::printf("  prior=(%.17g,%.17g,%.17g) candidate=(%.17g,%.17g,%.17g) truth=(%.17g,%.17g,%.17g)\n",
      config.initial_pose.x_m,config.initial_pose.y_m,config.initial_pose.yaw_rad,
      candidate.x_m,candidate.y_m,candidate.yaw_rad,truth.x_m,truth.y_m,truth.yaw_rad);
  std::printf("  candidate_xy_error=%.17g posterior=(%.17g,%.17g,%.17g) posterior_xy_error=%.17g\n",
      std::hypot(candidate.x_m-truth.x_m,candidate.y_m-truth.y_m),posterior.x_m,posterior.y_m,posterior.yaw_rad,
      std::hypot(posterior.x_m-truth.x_m,posterior.y_m-truth.y_m));
  std::printf("  fit_dx=%.17g fit_dy=%.17g fit_yaw=%.17g fit_t=%.17g inliers=%d rms=%.17g support=%d/%d\n",
      report.fit_dx_m,report.fit_dy_m,report.fit_yaw_rad,report.fit_translation_m,report.inliers,
      report.innovation_norm,report.support_retained,report.support_initial);
  std::printf("  recompute_prior count=%d rms=%.17g | recompute_candidate count=%d rms=%.17g | rms_delta=%.17g\n",
      observedPrior,rmsPrior,observedCandidate,rmsCandidate,rmsCandidate-report.innovation_norm);
}

int main() {
  const auto base=corridorConfig();
  const Pose3 prior=base.initial_pose;
  const Pose3 truth{};
  // 1. 前三行 24 个 cell 的远端回波：支持 64->48，保留率 75% 低于门限，候选被拒绝。
  auto rejected=frameAt(base,prior,1000000);
  for(int cell=0;cell<24;++cell)rejected.distance_m[cell]+=.15;
  dump("reject-regional-far-echo",base,rejected,prior);
  // 2. 正常可观测纠偏：初值 x 偏 0.12 m，输入与地图一致。
  auto biased=corridorConfig();biased.initial_pose.x_m=.12;
  dump("accept-biased-initial-pose",biased,frameAt(biased,truth,1000000),truth);
  // 3. 已知反例：左侧三列 24 个 cell 的同向远端回波只把支持降到 56/64，仍被接受。
  auto counterexample=frameAt(base,prior,1000000);
  for(int cell=0;cell<64;++cell)if(cell%8<3)counterexample.distance_m[cell]+=.15;
  dump("counterexample-regional-far-echo",base,counterexample,prior);
  return 0;
}

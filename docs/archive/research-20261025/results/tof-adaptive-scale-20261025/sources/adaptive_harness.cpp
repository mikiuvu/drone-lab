// ToF 地形观测损失 A/B fixture：同一份输入字节分别喂给两个估计器构建。
// 本副本追加迭代预算探针：每个 case 记录 linearize 次数、cell 访问数、实际 raycast 调用数、
// 末次线性化步长与宿主耗时，用于比较 5/8/12 次预算下的收敛与代价。
// 编译（两个 binary 只差链接的 estimator.cpp）：
//   g++ -std=c++17 -O1 -I <production include> -I /usr/include/eigen3
//       tof_robust_loss_ab.cpp <estimator.cpp> base/terrain.cpp -o <binary>
// 输入帧由真值位姿 raycast 生成，真值只用于生成输入与评分，不进入估计器修正。
#include "companion/estimator.hpp"
#include "companion/terrain.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <string>

using namespace companion;

namespace companion {
extern long g_probe_linearize_calls;
extern long g_probe_cell_visits;
extern long g_probe_raycast_calls;
extern double g_probe_last_step_norm;
}

static void resetProbeCounters() {
  companion::g_probe_linearize_calls=0;companion::g_probe_cell_visits=0;
  companion::g_probe_raycast_calls=0;companion::g_probe_last_step_norm=0.0;
}

// 末次线性化步长仍大于收敛门限 1e-5 时，本次匹配未收敛。
static int probeConverged() { return companion::g_probe_last_step_norm<1e-5?1:0; }

// 走廊角点场景：0.16 m 先验偏差刚好越过 0.15 m 信任域，用于复核恢复路径。
static EstimatorConfig cornerConfig() {
  using T=TerrainMap::Triangle;
  EstimatorConfig c;c.initial_pose.x_m=.16;c.initial_pose.y_m=0;
  c.initial_covariance*=.02;
  c.terrain=std::make_shared<TerrainMap>(std::vector<T>{
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,-2),Eigen::Vector3f(2,3,2)},
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,2),Eigen::Vector3f(2,-3,2)},
      T{Eigen::Vector3f(0,.3,-2),Eigen::Vector3f(3,.3,-2),Eigen::Vector3f(3,.3,2)},
      T{Eigen::Vector3f(0,.3,-2),Eigen::Vector3f(3,.3,2),Eigen::Vector3f(0,.3,2)}});
  c.tof_mounts[0].horizontal_fov_rad=c.tof_mounts[0].vertical_fov_rad=kPi/4;
  return c;
}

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

// 独立重算：按估计器 linearize 的同一口径遍历本 case 实际缓存的所有帧，而不是只看单帧。
static void observationMulti(const EstimatorConfig& config,const TofFrame* const* frames,int frame_count,
    const Pose3& pose,int& observed,double& rms) {
  double sum=0;observed=0;
  for(int index=0;index<frame_count;++index) {
    const TofFrame& frame=*frames[index];
    if(frame.sensor_index<0||frame.sensor_index>=3)continue;
    const auto& mount=config.tof_mounts[frame.sensor_index];
    const Eigen::Matrix3d r=rotation(pose);
    const Eigen::Vector3d origin=Eigen::Vector3d(pose.x_m,pose.y_m,pose.z_m)+r*mount.translation_body_m;
    for(int cell=0;cell<64;++cell) {
      if(!frame.valid[cell])continue;
      const double d=frame.distance_m[cell];
      if(!std::isfinite(d)||d<mount.min_range_m||d>mount.max_range_m)continue;
      const Eigen::Vector3d ray=r*Estimator::tofRayBody(mount,cell/8,cell%8);
      TerrainMap::Hit hit;
      if(!config.terrain->raycast(origin,ray,d+config.terrain_range_gate_m,hit))continue;
      if(std::abs(d-hit.depth_m)>config.terrain_range_gate_m)continue;
      const double residual=hit.normal.dot(origin+d*ray-hit.point);
      if(std::abs(residual)>config.terrain_plane_gate_m)continue;
      sum+=residual*residual;++observed;
    }
  }
  rms=observed?std::sqrt(sum/observed):0.0;
}

static Pose3 candidateOf(const EstimatorConfig& config,const FusionReport& report) {
  Pose3 candidate=config.initial_pose;
  candidate.x_m+=report.fit_dx_m;candidate.y_m+=report.fit_dy_m;
  candidate.yaw_rad=wrapAngle(candidate.yaw_rad+report.fit_yaw_rad);
  return candidate;
}

static void runCase(const char* name,const EstimatorConfig& config,const TofFrame& frame,
    const Pose3& truth,FILE* metrics,FILE* inputs) {
  std::fprintf(inputs,"case %s\n",name);
  for(int cell=0;cell<64;++cell)
    std::fprintf(inputs,"%d %.17g\n",frame.valid[cell]?1:0,frame.distance_m[cell]);

  Estimator estimator(config);
  ImuSample imu;imu.attitude_valid=true;imu.sim_time_us=frame.sim_time_us;estimator.predict(imu);
  resetProbeCounters();
  const auto probeStart=std::chrono::steady_clock::now();
  const auto report=estimator.fuseTof(frame);
  const double probeUs=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-probeStart).count();
  const auto candidate=candidateOf(config,report);
  const auto estimate=estimator.estimate();
  const auto& posterior=estimate.pose;
  int observedPrior=0,observedCandidate=0;double rmsPrior=0,rmsCandidate=0;
  observation(config,frame,config.initial_pose,observedPrior,rmsPrior);
  observation(config,frame,candidate,observedCandidate,rmsCandidate);

  std::fprintf(metrics,
      "case=%s accepted=%d gated=%d degenerate=%d rank=%d reason=%s "
      "prior_xy_error=%.17g candidate_dx=%.17g candidate_dy=%.17g candidate_dyaw=%.17g "
      "candidate_xy_error=%.17g posterior_x=%.17g posterior_y=%.17g posterior_yaw=%.17g "
      "posterior_xy_error=%.17g posterior_xy_uncertainty=%.17g "
      "support=%d/%d inliers=%d rms=%.17g rms_prior=%.17g rms_candidate=%.17g "
      "obs_prior=%d obs_candidate=%d probe_linearize=%ld probe_cell_visits=%ld probe_raycasts=%ld "
      "probe_last_step=%.17g probe_converged=%d elapsed_us=%.3f\n",
      name,report.accepted?1:0,report.gated?1:0,report.degenerate?1:0,report.fit_rank,
      report.reason.c_str(),
      std::hypot(config.initial_pose.x_m-truth.x_m,config.initial_pose.y_m-truth.y_m),
      report.fit_dx_m,report.fit_dy_m,report.fit_yaw_rad,
      std::hypot(candidate.x_m-truth.x_m,candidate.y_m-truth.y_m),
      posterior.x_m,posterior.y_m,posterior.yaw_rad,
      std::hypot(posterior.x_m-truth.x_m,posterior.y_m-truth.y_m),estimate.xy_uncertainty_m,
      report.support_retained,report.support_initial,report.inliers,
      report.innovation_norm,rmsPrior,rmsCandidate,observedPrior,observedCandidate,
      companion::g_probe_linearize_calls,companion::g_probe_cell_visits,companion::g_probe_raycast_calls,
      companion::g_probe_last_step_norm,probeConverged(),probeUs);
  std::fflush(metrics);
}

// 稀疏静态合成：真场地形索引 + as-run 安装外参 + frames.json 中 sensor 0 的真值位姿。
// 同一真值位姿为 sensor 0 与 sensor 2 渲染，只保留实际有效的 cell，合计 12 个。
// 这是原场地、实际 valid 掩码与幅度的静态合成，不是 110.609 事件的 EKF 重放。
static const double kSparseX=-1.1854923391788736;
static const double kSparseY=-1.0317445572231327;
static const double kSparseZ=1.733335002902239;
static const double kSparseRoll=0.02220408844573275;
static const double kSparsePitch=-0.025407401775607276;
static const double kSparseYaw=-0.01689213244301769;
static const int kCells0[8]={56,57,58,59,60,61,62,63};
static const int kCells2[4]={36,44,52,60};

static TofMount asRunMount(int sensor) {
  TofMount m;
  if(sensor==0){m.translation_body_m=Eigen::Vector3d(0.055,0.0,0.0);m.yaw_rad=0.0;}
  else if(sensor==1){m.translation_body_m=Eigen::Vector3d(-0.0275,0.047631397208144126,0.0);
    m.yaw_rad=2.0943951023931953;}
  else {m.translation_body_m=Eigen::Vector3d(-0.0275,-0.047631397208144126,0.0);
    m.yaw_rad=-2.0943951023931953;}
  m.pitch_down_rad=0.0;m.roll_rad=0.0;
  m.horizontal_fov_rad=m.vertical_fov_rad=0.7853981633974483;
  m.min_range_m=0.02;m.max_range_m=4.0;
  return m;
}

static TofFrame sparseFrame(const EstimatorConfig& config,const Pose3& pose,int sensor,
    const int* cells,int count,uint64_t stamp,std::string& misses) {
  TofFrame frame;frame.sensor_index=sensor;frame.sim_time_us=stamp;
  const auto& mount=config.tof_mounts[sensor];
  const Eigen::Matrix3d r=rotation(pose);
  const Eigen::Vector3d origin=Eigen::Vector3d(pose.x_m,pose.y_m,pose.z_m)+r*mount.translation_body_m;
  for(int index=0;index<count;++index) {
    const int cell=cells[index];
    TerrainMap::Hit hit;
    if(config.terrain->raycast(origin,r*Estimator::tofRayBody(mount,cell/8,cell%8),4,hit)) {
      frame.valid[cell]=1;frame.distance_m[cell]=hit.depth_m;
    } else {
      misses+=" "+std::to_string(cell);
    }
  }
  return frame;
}

static void runSparseCase(const std::string& terrainPath,const char* name,bool foreground,
    FILE* metrics,FILE* inputs) {
  EstimatorConfig config;
  config.initial_covariance*=.02;
  config.terrain=TerrainMap::load(terrainPath);
  for(int sensor=0;sensor<3;++sensor)config.tof_mounts[sensor]=asRunMount(sensor);
  Pose3 truth;
  truth.x_m=kSparseX;truth.y_m=kSparseY;truth.z_m=kSparseZ;
  truth.roll_rad=kSparseRoll;truth.pitch_rad=kSparsePitch;truth.yaw_rad=kSparseYaw;
  config.initial_pose=truth;

  std::string misses;
  TofFrame frame2=sparseFrame(config,truth,2,kCells2,4,1000000,misses);
  TofFrame frame0=sparseFrame(config,truth,0,kCells0,8,1000000,misses);
  if(foreground) {
    frame0.distance_m[59]-=0.102237618;
    frame0.distance_m[60]-=0.113270357;
  }
  std::fprintf(inputs,"case %s\n",name);
  const TofFrame* frames[3]={&frame0,nullptr,&frame2};
  for(int sensor=0;sensor<3;++sensor) {
    std::fprintf(inputs,"sensor %d\n",sensor);
    for(int cell=0;cell<64;++cell) {
      if(!frames[sensor]) { std::fprintf(inputs,"0 0\n"); continue; }
      std::fprintf(inputs,"%d %.17g\n",frames[sensor]->valid[cell]?1:0,
          frames[sensor]->distance_m[cell]);
    }
  }
  std::fprintf(metrics,"note=%s misses=%s valid0=%d valid2=%d\n",name,
      misses.empty()?"none":misses.c_str(),
      frame0.valid[56]+frame0.valid[57]+frame0.valid[58]+frame0.valid[59]+
      frame0.valid[60]+frame0.valid[61]+frame0.valid[62]+frame0.valid[63],
      frame2.valid[36]+frame2.valid[44]+frame2.valid[52]+frame2.valid[60]);

  Estimator estimator(config);
  ImuSample imu;imu.attitude_valid=true;imu.sim_time_us=1000000;
  imu.roll_flu_rad=truth.roll_rad;imu.pitch_flu_rad=truth.pitch_rad;imu.yaw_enu_rad=truth.yaw_rad;
  estimator.predict(imu);
  resetProbeCounters();
  const auto probeStart=std::chrono::steady_clock::now();
  const auto report2=estimator.fuseTof(frame2);
  const auto report=estimator.fuseTof(frame0);
  const double probeUs=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-probeStart).count();
  const auto candidate=candidateOf(config,report);
  const auto estimate=estimator.estimate();
  const auto& posterior=estimate.pose;
  // 本 case 缓存 sensor 2 与 sensor 0 两帧，独立重算按两帧合计；sensor 0 小表单独列出。
  const TofFrame* cached[2]={&frame2,&frame0};
  int observedPrior=0,observedCandidate=0,observed0Prior=0,observed0Candidate=0;
  double rmsPrior=0,rmsCandidate=0,rms0Prior=0,rms0Candidate=0;
  observationMulti(config,cached,2,config.initial_pose,observedPrior,rmsPrior);
  observationMulti(config,cached,2,candidate,observedCandidate,rmsCandidate);
  observation(config,frame0,config.initial_pose,observed0Prior,rms0Prior);
  observation(config,frame0,candidate,observed0Candidate,rms0Candidate);
  const bool count_ok=(observedCandidate==report.inliers);
  const bool rms_ok=(std::abs(rmsCandidate-report.innovation_norm)<=1e-12);
  std::fprintf(metrics,
      "case=%s accepted=%d gated=%d degenerate=%d rank=%d reason=%s "
      "prior_xy_error=%.17g candidate_dx=%.17g candidate_dy=%.17g candidate_dyaw=%.17g "
      "candidate_xy_error=%.17g posterior_x=%.17g posterior_y=%.17g posterior_yaw=%.17g "
      "posterior_xy_error=%.17g posterior_xy_uncertainty=%.17g "
      "support=%d/%d inliers=%d rms=%.17g rms_prior=%.17g rms_candidate=%.17g "
      "obs_prior=%d obs_candidate=%d obs0_prior=%d obs0_candidate=%d "
      "rms0_prior=%.17g rms0_candidate=%.17g check=%s "
      "sensor2_reason=%s sensor2_accepted=%d probe_linearize=%ld probe_cell_visits=%ld probe_raycasts=%ld "
      "probe_last_step=%.17g probe_converged=%d elapsed_us=%.3f\n",
      name,report.accepted?1:0,report.gated?1:0,report.degenerate?1:0,report.fit_rank,
      report.reason.c_str(),
      std::hypot(config.initial_pose.x_m-truth.x_m,config.initial_pose.y_m-truth.y_m),
      report.fit_dx_m,report.fit_dy_m,report.fit_yaw_rad,
      std::hypot(candidate.x_m-truth.x_m,candidate.y_m-truth.y_m),
      posterior.x_m,posterior.y_m,posterior.yaw_rad,
      std::hypot(posterior.x_m-truth.x_m,posterior.y_m-truth.y_m),estimate.xy_uncertainty_m,
      report.support_retained,report.support_initial,report.inliers,
      report.innovation_norm,rmsPrior,rmsCandidate,observedPrior,observedCandidate,
      observed0Prior,observed0Candidate,rms0Prior,rms0Candidate,(count_ok&&rms_ok)?"pass":"fail",
      report2.reason.c_str(),report2.accepted?1:0,
      companion::g_probe_linearize_calls,companion::g_probe_cell_visits,companion::g_probe_raycast_calls,
      companion::g_probe_last_step_norm,probeConverged(),probeUs);
  std::fflush(metrics);
  if(!count_ok||!rms_ok) {
    std::fprintf(stderr,"CHECK FAIL %s recomputed_count=%d report_inliers=%d rms_delta=%.17g\n",
        name,observedCandidate,report.inliers,rmsCandidate-report.innovation_norm);
    std::fclose(metrics);std::fclose(inputs);
    std::exit(4);
  }
}

int main(int argc,char** argv) {
  const std::string prefix=argc>1?argv[1]:"ab";
  const std::string terrainPath=argc>2?argv[2]:"";
  FILE* metrics=std::fopen((prefix+"-metrics.txt").c_str(),"w");
  FILE* inputs=std::fopen((prefix+"-inputs.txt").c_str(),"w");
  if(!metrics||!inputs){std::fprintf(stderr,"cannot open output files\n");return 2;}
  const auto base=corridorConfig();
  const Pose3 prior=base.initial_pose;
  const Pose3 truth{};

  // 1. 前三行 24 个 cell 远端回波（+0.15 m）：只描述输入。
  auto rejected=frameAt(base,prior,1000000);
  for(int cell=0;cell<24;++cell)rejected.distance_m[cell]+=.15;
  runCase("reject-regional-far-echo",base,rejected,prior,metrics,inputs);

  // 2. 左侧三列 24 个 cell 同向远端回波（+0.15 m）：只描述输入。
  auto counterexample=frameAt(base,prior,1000000);
  for(int cell=0;cell<64;++cell)if(cell%8<3)counterexample.distance_m[cell]+=.15;
  runCase("counterexample-regional-far-echo",base,counterexample,prior,metrics,inputs);

  // 3. 正常纠偏：初值 x 偏 0.12 m，输入与地图一致。
  auto biasedX=corridorConfig();biasedX.initial_pose.x_m=.12;
  runCase("accept-biased-initial-x",biasedX,frameAt(biasedX,truth,1000000),truth,metrics,inputs);

  // 4. 无偏干净：初值即真值，输入与地图一致。
  auto clean=corridorConfig();
  runCase("accept-clean-unbiased",clean,frameAt(clean,truth,1000000),truth,metrics,inputs);

  // 5. 正常纠偏：初值 y 偏 -0.11 m，输入与地图一致。
  auto biasedY=corridorConfig();biasedY.initial_pose.y_m=-.11;
  runCase("accept-biased-initial-y",biasedY,frameAt(biasedY,truth,1000000),truth,metrics,inputs);

  // 6. 近景污染：干净帧里仅 59/60 两个 cell 比真值短 0.11 m。
  auto foreground=corridorConfig();
  auto foregroundFrame=frameAt(foreground,truth,1000000);
  std::fprintf(metrics,"note=foreground clean_depth cell59=%.17g cell60=%.17g valid=%d/%d\n",
      foregroundFrame.distance_m[59],foregroundFrame.distance_m[60],
      foregroundFrame.valid[59]?1:0,foregroundFrame.valid[60]?1:0);
  foregroundFrame.distance_m[59]-=.11;foregroundFrame.distance_m[60]-=.11;
  runCase("foreground-2cell-110mm",foreground,foregroundFrame,truth,metrics,inputs);

  // 7. 恢复路径回归：0.16 m 先验偏差，真值在原点，输入与地图一致。
  auto corner=cornerConfig();
  runCase("recovery-corner-160mm",corner,frameAt(corner,truth,1000000),truth,metrics,inputs);

  // 8/9. 稀疏静态合成：真场地形，实际 valid 掩码 12 点。
  if(terrainPath.empty()){std::fprintf(stderr,"terrain path required\n");return 3;}
  runSparseCase(terrainPath,"sparse-12cell-clean",false,metrics,inputs);
  runSparseCase(terrainPath,"sparse-12cell-foreground",true,metrics,inputs);

  std::fclose(metrics);std::fclose(inputs);
  std::fprintf(stderr,"cases=9\n");
  return 0;
}

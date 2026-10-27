/**
 * @file estimator.cpp
 * @brief 七维状态预测、协方差传播及多源定位观测融合实现。
 */
#include "companion/estimator.hpp"
#include "companion/terrain.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

namespace companion { namespace {
// R=Rz(y)Ry(p)Rx(r) 将 FLU 向量转到 ENU；Rᵀ 把世界速度或相对位移转回机体。
Eigen::Matrix3d rotation(double r,double p,double y) {
  return (Eigen::AngleAxisd(y,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(p,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(r,Eigen::Vector3d::UnitX())).toRotationMatrix();
}
// Huber 权重：2.5σ 内保持二次代价，外侧按 1/|残差| 降权，使离群深度不主导匹配。
double huber(double e,double s) { const double a=std::abs(e)/s; return a<=2.5?1.0:2.5/a; }
// 绕世界 Z 轴的航向旋转 Rz；用于按当前估计航向旋转加速度中随航向变化的分量。
Eigen::Matrix3d yawRotation(double yaw) {
  const double c=std::cos(yaw),s=std::sin(yaw);
  Eigen::Matrix3d m; m<<c,-s,0.0, s,c,0.0, 0.0,0.0,1.0; return m;
}
// 本机测量扰动检测事件（ImuSample::impulse_time_us != 0 且 impulse_uncertainty_mps > 0）的建模。
// 事件期间加速度计读数不再可信，估计器按事件速度变化尺度 σ（m/s，由调用方给出的本机接触机动
// 速度尺度）传播不确定度，均值保持不变：
//   1) 事件引起的速度变化不确定度 σ 加到三轴速度方差；事件晚到时用 G_age=[age·I;I] σ² G_ageᵀ，
//      同时计入事件时间到当前状态时间之间已积累的位置与交叉不确定度（age 为该段时间）。
//   2) 事件窗口内按连续白加速度过程注入，功率谱密度 q=σ²/W（m²/s³，W 为窗口时长），每轴
//      Qpp=q·dt³/3、Qpv=q·dt²/2、Qvv=q·dt；该块 PSD，按真实 dt 分段推进与一次推进等价。晚到
//      事件补记 [event_time,state] 段的过程噪声，重叠事件该段已由前一窗口覆盖，不重复计入。
// 窗口时长与 runner 屏蔽加速度反馈的窗口一致（400 ms）。一个窗口表示同一个测量扰动 episode：
// 同一事件时间的重复注解不重复注入；同一窗口内不同事件时间按 episode 合并、速度方差取较大者，
// 这是同一次扰动的保守表示，不是独立多次冲量的统计上界；窗口外回到原模型。
constexpr uint64_t kImpulseWindowUs = 400000;
}

/**
 * @brief 校验估计器配置并从初始位姿、协方差开始工作。
 * @param c 将被保存的估计器配置。
 * @note 构造时立即调用 reset，因此缓存、参考序号和保持加速度均为空。
 */
Estimator::Estimator(EstimatorConfig c):config_(std::move(c)) {
  if(config_.vehicle_id<0||config_.tof_sigma_m<=0||!config_.initial_covariance.allFinite()) throw std::invalid_argument("invalid estimator config");
  for(int sensor=0;sensor<3;++sensor)for(int cell=0;cell<kTofCellCount;++cell)
    tof_rays_[sensor][cell]=tofRayBody(config_.tof_mounts[sensor],cell/8,cell%8);
  reset();
}
void Estimator::reset(uint64_t now) {
  state_=Estimate{}; state_.vehicle_id=config_.vehicle_id; state_.pose=config_.initial_pose; state_.covariance=config_.initial_covariance;
  // 初始位姿只是滤波器状态初值；在收到有效 XY 来源前不能把它当作定位量测。
  state_.covariance(2,2)=std::max(state_.covariance(2,2),config_.initial_z_sigma_m*config_.initial_z_sigma_m); state_.initialized=true; state_.xy_valid=false; state_.localization_mode="INITIALIZING"; state_.sim_time_us=now;
  assimilated_tof_us_.fill(0);
  last_landmark_us_=0;
  terrain_recovery_since_us_=terrain_recovery_last_us_=0;
  low_rank_since_us_=low_rank_last_us_=0;
  sparse_since_us_=sparse_last_us_=sparse_state_us_=0;sparse_state_yaw_=0;
  attitude_begin_=attitude_count_=0;
  last_imu_us_=last_height_us_=last_baro_us_=last_absolute_us_=0; startup_sim_us_=now; last_local_tof_us_=last_flow_us_=0; flow_valid_=false; previous_height_us_=0; baro_reference_hpa_=0; last_imu_yaw_=0; last_tof_us_.fill(0); tof_cache_={}; structural_information_.setZero(); structural_information_us_=0; held_acceleration_.setZero(); held_acceleration_yaw_.reset();
  impulse_until_us_=last_impulse_time_us_=0; impulse_sigma2_m2s2_=impulse_q_m2s3_=0.0;
}
bool Estimator::fresh(uint64_t t,uint64_t timeout) const { return t&&t<=state_.sim_time_us&&state_.sim_time_us-t<=timeout; }
Estimate Estimator::estimate() const {
  Estimate e=state_;
  const double xy_trace=std::max(0.0,e.covariance(0,0)+e.covariance(1,1));
  e.xy_structural_valid=fresh(last_absolute_us_,config_.terrain?std::min<uint64_t>(config_.prediction_timeout_us,500000):config_.prediction_timeout_us)&&xy_trace<2.0;
  const bool flow=fresh(last_flow_us_,config_.flow_timeout_us)&&flow_valid_&&xy_trace<=config_.flow_xy_covariance_limit;
  const bool within_spawn_window=startup_sim_us_!=0&&state_.sim_time_us>=startup_sim_us_&&state_.sim_time_us-startup_sim_us_<=config_.spawn_prior_timeout_us;
  const bool has_xy_measurement=last_local_tof_us_||last_absolute_us_||last_flow_us_;
  // 出生点先验门限仍保留；没有任何有效 XY 来源时，初始位姿不能触发 SPAWN_PRIOR。
  e.spawn_prior_valid=!e.xy_structural_valid&&!flow&&has_xy_measurement&&within_spawn_window&&xy_trace<=config_.spawn_prior_xy_variance_limit;
  e.flow_valid=flow;
  e.xy_valid=e.xy_structural_valid||e.spawn_prior_valid||flow;
  e.z_valid=fresh(last_height_us_,config_.height_timeout_us)||fresh(last_baro_us_,500000);
  e.height_assisted=fresh(last_height_us_,config_.height_timeout_us);
  e.vz_derived_from_height=e.height_assisted&&state_.vz_derived_from_height;
  // 该值只描述协方差规模，保留原始公式用于诊断，不能解释为概率或校准置信度。
  e.position_confidence=std::exp(-0.5*xy_trace);
  e.xy_uncertainty_m=std::sqrt(xy_trace);
  e.localization_mode=e.xy_structural_valid?"STRUCTURAL":(flow?"FLOW_DRIFT":(e.spawn_prior_valid?"SPAWN_PRIOR":(has_xy_measurement?"INVALID":"INITIALIZING")));
  return e;
}
/**
 * @brief 将七维状态从当前时间推进到目标时间。
 * @note 正常间隔按不超过 20 ms 的小步长积分，并用 FPFᵀ+Q 传播协方差；超过 2 s
 *       时放弃旧加速度，扩大不确定度后跳到目标时间，避免长时间失联期间产生虚假精度。
 * @note 保持加速度带随估计航向旋转的分量时，均值按当前航向旋转该分量（固定世界重力与偏置不旋转），
 *       并把均值对航向的导数写入 F 的航向列；无该分量时按与状态无关的外部加速度处理。
 */
void Estimator::advanceTo(uint64_t now) {
  // 预测步骤：p+=v*dt+0.5*a*dt²，v+=a*dt；F 的位置-速度块为 dt。
  // Q 每轴 [位置,速度] 块为 0.25*[[dt³/3,dt²/2],[dt²/2,dt]]，航向项为 0.003*dt。
  // 按不超过 20 ms 的小步长传播 P=FPFᵀ+Q；超过 2 s 时放弃旧加速度并扩大不确定度。
  // 事件窗口内再叠加连续白加速度过程噪声（PSD q）；窗口终点在整步中途时真实拆步。
  if(!now||now<=state_.sim_time_us) return;
  if(state_.sim_time_us==0){state_.sim_time_us=now;if(!startup_sim_us_)startup_sim_us_=now;return;}
  double remain=(now-state_.sim_time_us)*1e-6;
  if(remain>2.0){ state_.covariance.diagonal().array()+=remain; state_.sim_time_us=now; held_acceleration_.setZero(); held_acceleration_yaw_.reset(); return; }
  while(remain>1e-8){
    const bool impulse_active=state_.sim_time_us<impulse_until_us_;
    double dt=std::min(remain,0.02);
    // 事件窗在整步中途结束时，在窗口终点真实拆步：本步只到窗口终点，使 F、均值传播与 Q 都用
    // 拆后的 dt，剩余时长留给下一步；这样与显式在终点分段推进等价。
    if(impulse_active){const double until_s=(impulse_until_us_-state_.sim_time_us)*1e-6;if(until_s<dt)dt=until_s;}
    // 保持加速度：与航向无关时直接使用；带旋转分量时按当前航向旋转该分量，固定世界重力与偏置不旋转。
    // 均值对航向的导数 da/dyaw=[z]×(Rz(delta)·a_rot)，其中 delta=当前航向−参考航向。
    const bool acceleration_fresh=fresh(last_imu_us_,100000);
    const bool coupled=acceleration_fresh&&held_acceleration_yaw_.has_value();
    Eigen::Vector3d a=acceleration_fresh?held_acceleration_:Eigen::Vector3d::Zero();
    Eigen::Vector3d da_dyaw=Eigen::Vector3d::Zero();
    if(coupled){
      const Eigen::Vector3d rotated=yawRotation(state_.pose.yaw_rad-held_acceleration_yaw_->reference_yaw_rad)*held_acceleration_yaw_->rotating_enu_mps2;
      a+=rotated-held_acceleration_yaw_->rotating_enu_mps2;
      da_dyaw=Eigen::Vector3d(-rotated.y(),rotated.x(),0.0);
    }
    // 由有限输入算出的均值或雅可比若出现非有限，丢弃保持加速度与耦合，本步按 a=0、da=0 推进。
    if(!a.allFinite()||!da_dyaw.allFinite()){
      a.setZero();da_dyaw.setZero();held_acceleration_.setZero();held_acceleration_yaw_.reset();
    }
    Eigen::Matrix<double,7,7> q=Eigen::Matrix<double,7,7>::Zero();
    for(int i=0;i<3;i++){
      const int v=4+i;
      q(i,i)=.25*dt*dt*dt/3;
      q(v,v)=.25*dt;
      q(i,v)=q(v,i)=.25*dt*dt/2;
    }
    if(impulse_active){
      // 未知加速度过程噪声块：Qpp=q·dt³/3、Qpv=q·dt²/2、Qvv=q·dt，与积分步长无关。
      for(int i=0;i<3;i++){
        const int v=4+i;
        q(i,i)+=impulse_q_m2s3_*dt*dt*dt/3;
        q(v,v)+=impulse_q_m2s3_*dt;
        q(i,v)=q(v,i)=q(i,v)+impulse_q_m2s3_*dt*dt/2;
      }
    }
    q(3,3)=.003*dt;
    // 一步传播：均值 p+=v·dt+0.5a·dt²、v+=a·dt，协方差 FPFᵀ+Q；F 的航向列含均值对航向的导数
    // （状态顺序 [x,y,z,yaw,vx,vy,vz]）。
    const auto propagate=[&](const Eigen::Vector3d& acc,const Eigen::Vector3d& dacc,Eigen::Vector3d& out_p,Eigen::Vector3d& out_v,Eigen::Matrix<double,7,7>& out_P){
      Eigen::Matrix<double,7,7> f=Eigen::Matrix<double,7,7>::Identity();
      f(0,4)=f(1,5)=f(2,6)=dt;
      f(0,3)=.5*dacc.x()*dt*dt; f(1,3)=.5*dacc.y()*dt*dt; f(2,3)=.5*dacc.z()*dt*dt;
      f(4,3)=dacc.x()*dt; f(5,3)=dacc.y()*dt; f(6,3)=dacc.z()*dt;
      out_p=Eigen::Vector3d(state_.pose.x_m,state_.pose.y_m,state_.pose.z_m)+state_.velocity_enu_mps*dt+.5*acc*dt*dt;
      out_v=state_.velocity_enu_mps+acc*dt;
      out_P=f*state_.covariance*f.transpose()+q;
    };
    Eigen::Vector3d p,v_next;Eigen::Matrix<double,7,7> p_next;
    propagate(a,da_dyaw,p,v_next,p_next);
    // 新耦合分支可能把预测结果放大到非有限：丢弃保持加速度与耦合，按 a=0、da=0 重算本步（保留速度惯性与
    // 陀螺，沿用 Q）。默认独立 ENU 路径不触发该重算。
    if(coupled&&(!p.allFinite()||!v_next.allFinite()||!p_next.allFinite())){
      held_acceleration_.setZero();held_acceleration_yaw_.reset();
      propagate(Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),p,v_next,p_next);
    }
    state_.pose.x_m=p.x();state_.pose.y_m=p.y();state_.pose.z_m=p.z();
    state_.velocity_enu_mps=v_next;state_.covariance=p_next;
    remain-=dt;
    state_.sim_time_us+=static_cast<uint64_t>(std::llround(dt*1e6));
  }
  state_.sim_time_us=now;
}
double Estimator::yawAfterImu(const ImuSample& s) const {
  if(!s.sim_time_us||s.sim_time_us<=last_imu_us_||!s.acceleration_enu_mps2.allFinite()||
      !attitude_count_||!s.attitude_valid||!std::isfinite(s.yaw_enu_rad)||
      !std::isfinite(s.roll_flu_rad)||!std::isfinite(s.pitch_flu_rad))return state_.pose.yaw_rad;
  return wrapAngle(state_.pose.yaw_rad+wrapAngle(s.yaw_enu_rad-last_imu_yaw_));
}
/**
 * @brief 接收 IMU 姿态和 ENU 加速度，并交给下一次时间推进使用。
 * @note 航向只累加相邻 IMU 样本的包角差；加速度在两次样本之间零阶保持，超过 100 ms
 *       未更新则由 advanceTo 使用零加速度，防止陈旧加速度持续推演速度。
 */
void Estimator::predict(const ImuSample& s) {
  // 航向只累加相邻 IMU 样本的包角差；加速度零阶保持，超过 100 ms 未更新则不再使用。
  if(!s.sim_time_us||s.sim_time_us<=last_imu_us_||!s.acceleration_enu_mps2.allFinite()) return;
  const double yaw_after_imu=yawAfterImu(s);
  advanceTo(s.sim_time_us);
  // 本机测量扰动检测事件：事件引起的速度变化不确定度 σ 抬升三轴速度方差；事件晚到时按
  // G_age=[age·I;I] 一并计入已积累的位置/交叉项，并补记 [event_time,state] 段的未知加速度
  // 过程噪声；随后窗口内由 advanceTo 继续传播。消费前校验 σ 有限为正、σ² 与 q=σ²/W 有限、
  // 事件时间不晚于当前状态时间、严格晚于已处理事件、且状态时间仍在窗口（event_time+400 ms）
  // 内，加法不溢出。无效或未来事件不推进 last_impulse_time_us_，其后到达仍可处理；重复事件
  // 时间不重复注入；同一 episode 内的重叠注解按较大速度方差合并（非独立冲量上界）。
  const uint64_t event_time=s.impulse_time_us;
  if(event_time&&std::isfinite(s.impulse_uncertainty_mps)&&s.impulse_uncertainty_mps>0.0&&
     event_time<=state_.sim_time_us&&event_time>last_impulse_time_us_&&
     state_.sim_time_us-event_time<kImpulseWindowUs&&
     event_time<=std::numeric_limits<uint64_t>::max()-kImpulseWindowUs){
    const double sigma=s.impulse_uncertainty_mps,sigma2=sigma*sigma,q=sigma2/(kImpulseWindowUs*1e-6);
    if(std::isfinite(sigma2)&&std::isfinite(q)){
      last_impulse_time_us_=event_time;
      const double age=(state_.sim_time_us-event_time)*1e-6;
      const bool overlap=state_.sim_time_us<impulse_until_us_;
      const double add=overlap?std::max(0.0,sigma2-impulse_sigma2_m2s2_):sigma2;
      // G_age=[age·I;I]：同一速度变化给出位置(age²σ²)、交叉(age·σ²)与速度(σ²)不确定度。
      if(add>0.0)for(int i=0;i<3;i++){const int v=4+i;state_.covariance(i,i)+=age*age*add;state_.covariance(i,v)=state_.covariance(v,i)=state_.covariance(i,v)+age*add;state_.covariance(v,v)+=add;}
      // 晚到事件：补记 [event_time,state] 段未知加速度过程噪声；重叠段已由前一窗口覆盖。
      if(!overlap)for(int i=0;i<3;i++){const int v=4+i;state_.covariance(i,i)+=q*age*age*age/3;state_.covariance(i,v)=state_.covariance(v,i)=state_.covariance(i,v)+q*age*age/2;state_.covariance(v,v)+=q*age;}
      impulse_sigma2_m2s2_=overlap?std::max(impulse_sigma2_m2s2_,sigma2):sigma2;
      impulse_q_m2s3_=overlap?std::max(impulse_q_m2s3_,q):q;
      impulse_until_us_=std::max(impulse_until_us_,event_time+kImpulseWindowUs);
    }
  }
  if(s.attitude_valid && std::isfinite(s.yaw_enu_rad) && std::isfinite(s.roll_flu_rad) && std::isfinite(s.pitch_flu_rad)){
    state_.pose.yaw_rad=yaw_after_imu;
    last_imu_yaw_=s.yaw_enu_rad;state_.pose.roll_rad=s.roll_flu_rad;state_.pose.pitch_rad=s.pitch_flu_rad;
    const auto orientation=Eigen::Quaterniond(Eigen::AngleAxisd(s.yaw_enu_rad,Eigen::Vector3d::UnitZ())*
        Eigen::AngleAxisd(s.pitch_flu_rad,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(s.roll_flu_rad,Eigen::Vector3d::UnitX()));
    const std::size_t slot=(attitude_begin_+attitude_count_)%attitude_history_.size();
    attitude_history_[slot]={s.sim_time_us,orientation};
    if(attitude_count_<attitude_history_.size())++attitude_count_;
    else attitude_begin_=(attitude_begin_+1)%attitude_history_.size();
  }
  // 空 optional 表示加速度与估计航向无关（独立 ENU）；提供但含非有限元数据时丢弃本条加速度并清空
  // 耦合，不把坏元数据降格为可信独立输入；姿态与陀螺增量仍照常处理。
  const bool metadata_present=s.acceleration_yaw_dependence.has_value();
  const bool metadata_valid=metadata_present&&std::isfinite(s.acceleration_yaw_dependence->reference_yaw_rad)&&
      s.acceleration_yaw_dependence->rotating_enu_mps2.allFinite();
  const bool use_acceleration=s.acceleration_valid&&(!metadata_present||metadata_valid);
  held_acceleration_=use_acceleration?s.acceleration_enu_mps2:Eigen::Vector3d::Zero();
  if(use_acceleration&&metadata_present)held_acceleration_yaw_=s.acceleration_yaw_dependence;
  else held_acceleration_yaw_.reset();
  last_imu_us_=s.sim_time_us;
}
void Estimator::resetInertialVelocityWhileLanded(uint64_t now_us) {
  if(now_us && now_us<state_.sim_time_us) return;
  state_.velocity_enu_mps.setZero();
  held_acceleration_.setZero();held_acceleration_yaw_.reset();
  if(now_us) advanceTo(now_us);
}
FusionReport Estimator::fuseMapContact(uint64_t now,const Eigen::Vector3d& normal,double offset) {
  FusionReport report;
  if(now<state_.sim_time_us||!normal.allFinite()||!std::isfinite(offset)||std::abs(normal.norm()-1)>.001){report.gated=true;return report;}
  advanceTo(now);
  Eigen::Matrix<double,2,7> h=Eigen::Matrix<double,2,7>::Zero();
  h.block<1,3>(0,0)=normal.transpose();h.block<1,3>(1,4)=normal.transpose();
  const Eigen::Vector3d p(state_.pose.x_m,state_.pose.y_m,state_.pose.z_m);
  Eigen::Vector2d residual(offset-normal.dot(p),-normal.dot(state_.velocity_enu_mps));
  Eigen::Matrix2d noise=Eigen::Matrix2d::Zero();noise(0,0)=.0004;noise(1,1)=.0025;
  update(h,residual,noise);held_acceleration_.setZero();held_acceleration_yaw_.reset();
  report.accepted=true;report.reason="known_surface_contact";return report;
}
Eigen::Vector3d Estimator::tofRayBody(const TofMount& m,int row,int col){double u=(col-3.5)/4.0*std::tan(m.horizontal_fov_rad/2),v=(row-3.5)/4.0*std::tan(m.vertical_fov_rad/2);return rotation(m.roll_rad,m.pitch_down_rad,m.yaw_rad)*Eigen::Vector3d(1,-u,-v);}
bool Estimator::lineObservation(const TofFrame& f,int cell,const Pose3& pose,const Eigen::Matrix3d& r,LineObservation& o) const {
  // 轴向深度经安装外参和机体姿态转成世界端点，匹配有限墙段并检查高度范围。
  // 点到线残差 n·(endpoint-start) 的导数为 [nx,ny,n·(-off_y,off_x)]。
  if(f.sensor_index<0||f.sensor_index>=3||!f.valid[cell])return false;
  const auto&m=config_.tof_mounts[f.sensor_index];double d=f.distance_m[cell];
  if(!std::isfinite(d)||d<m.min_range_m||d>m.max_range_m)return false;
  Eigen::Vector3d off=r*(m.translation_body_m+d*tof_rays_[f.sensor_index][cell]);
  const Eigen::Vector3d ep=Eigen::Vector3d(pose.x_m,pose.y_m,pose.z_m)+off;
  if(ep.z()<config_.floor_z_m+.12)return false;
  double best=.6;bool found=false;
  for(const auto&w:config_.map_lines){
    const Eigen::Vector2d line=w.end_m-w.start_m;const double len=line.norm();
    if(len<1e-5||ep.z()<w.z_min_m||ep.z()>w.z_max_m)continue;
    const Eigen::Vector2d t=line/len,n(-t.y(),t.x());
    const double along=(ep.head<2>()-w.start_m).dot(t),res=n.dot(ep.head<2>()-w.start_m);
    if(along>=0&&along<=len&&std::abs(res)<best){best=std::abs(res);found=true;o.residual=res;o.jacobian<<n.x(),n.y(),n.dot(Eigen::Vector2d(-off.y(),off.x()));}
  }
  return found;
}
bool Estimator::terrainObservation(const TofFrame& f,int cell,const Pose3& pose,const Eigen::Matrix3d& r,LineObservation& o) const {
  if(!config_.terrain || f.sensor_index<0 || f.sensor_index>=3 || !f.valid[cell]) return false;
  const auto&m=config_.tof_mounts[f.sensor_index]; const double d=f.distance_m[cell];
  if(!std::isfinite(d)||d<m.min_range_m||d>m.max_range_m) return false;
  // 1. 保留未归一化射线，使 raycast 的参数仍与传感器轴向深度 d 一致。
  const auto& body_ray=tof_rays_[f.sensor_index][cell];
  const Eigen::Vector3d off=r*m.translation_body_m;
  const Eigen::Vector3d ray=r*body_ray, origin=Eigen::Vector3d(pose.x_m,pose.y_m,pose.z_m)+off;
  // 2. 地图射线找最近面，先筛轴向深度差，再用面法向得到点到面残差。
  TerrainMap::Hit hit; if(!config_.terrain->raycast(origin,ray,d+config_.terrain_range_gate_m,hit)) return false;
  if(std::abs(d-hit.depth_m)>config_.terrain_range_gate_m) return false;
  const Eigen::Vector3d endpoint=origin+d*ray; o.residual=hit.normal.dot(endpoint-hit.point);
  // 3. 航向绕世界 Z 轴旋转，端点导数为 (-lever_y,lever_x,0)，与法向点乘得到 yaw 列。
  const Eigen::Vector3d lever=off+d*ray, yaw_derivative(-lever.y(),lever.x(),0.0);
  o.jacobian<<hit.normal.x(),hit.normal.y(),hit.normal.dot(yaw_derivative); o.normal=hit.normal;
  return std::isfinite(o.residual) && std::abs(o.residual)<=config_.terrain_plane_gate_m && o.jacobian.allFinite();
}
void Estimator::update(const Eigen::MatrixXd&h,const Eigen::VectorXd&r,const Eigen::MatrixXd&rc){
  if (h.cols()!=7 || h.rows()==0 || r.size()!=h.rows() || rc.rows()!=h.rows() || rc.cols()!=h.rows() ||
      !h.allFinite() || !r.allFinite() || !rc.allFinite()) return;
  // 创新为测量减预测：S=HPHᵀ+R，K=PHᵀS⁻¹，δx=K*创新。LDLT 用于求解 S。
  // H 未直接观测的状态也可能通过 P 的相关项被修正，例如速度观测可修正相关位置。
  const Eigen::Matrix<double,7,7> p=state_.covariance;
  const Eigen::MatrixXd s=h*p*h.transpose()+rc;
  if (!s.allFinite()) return;
  const Eigen::MatrixXd k=p*h.transpose()*s.ldlt().solve(Eigen::MatrixXd::Identity(s.rows(),s.cols()));
  const Eigen::VectorXd d=k*r;
  state_.pose.x_m+=d(0);state_.pose.y_m+=d(1);state_.pose.z_m+=d(2);state_.pose.yaw_rad=wrapAngle(state_.pose.yaw_rad+d(3));state_.velocity_enu_mps+=d.segment<3>(4);
  // Joseph 形式 P=(I-KH)P(I-KH)ᵀ+KRKᵀ 减少数值误差，随后消除舍入造成的不对称。
  const Eigen::Matrix<double,7,7> a=Eigen::Matrix<double,7,7>::Identity()-k*h;
  state_.covariance=a*p*a.transpose()+k*rc*k.transpose();state_.covariance=.5*(state_.covariance+state_.covariance.transpose()).eval();
}
std::optional<Eigen::Matrix3d> Estimator::attitudeDelta(uint64_t stamp) const {
  if(!attitude_count_)return Eigen::Matrix3d::Identity();
  const auto at=[&](std::size_t i)->const StampedAttitude&{
    return attitude_history_[(attitude_begin_+i)%attitude_history_.size()];
  };
  const auto& latest=at(attitude_count_-1);
  if(stamp>=latest.stamp)return Eigen::Matrix3d::Identity();
  if(stamp<at(0).stamp)return std::nullopt;
  std::size_t low=0,high=attitude_count_-1;
  while(low<high){const auto middle=(low+high)/2;if(at(middle).stamp<stamp)low=middle+1;else high=middle;}
  const auto& right=at(low);
  Eigen::Quaterniond exposure=right.orientation;
  if(stamp!=right.stamp){
    const auto& left=at(low-1);
    if(right.stamp-left.stamp>100000)return std::nullopt;
    const double fraction=static_cast<double>(stamp-left.stamp)/(right.stamp-left.stamp);
    exposure=left.orientation.slerp(fraction,right.orientation);
  }
  if((exposure.coeffs().array()==latest.orientation.coeffs().array()).all())return Eigen::Matrix3d::Identity();
  return (latest.orientation.conjugate()*exposure).toRotationMatrix();
}

/**
 * @brief 低秩地形候选的跨帧确认。
 * @param observation_us 本次匹配真正贡献观测的最新帧时间，us。
 * @param candidate 本次匹配在信任域内收敛到的绝对位姿。
 * @return 连续候选已保持至少 50 ms 且相邻位置、航向差小于 3 cm、0.03 rad 时为 true。
 * @note 只维护确认状态，不修改滤波器状态；确认计时只由贡献非零观测的帧时间推进，其他传感器的
 *       空帧触发缓存重匹配时观测时间不变，不推进计时。前后两帧候选距离超过 ToF 超时窗口时重新起算。
 *       确认后保留链尾候选，后续帧仍按相邻差检查，出现跳变即重新等待确认。
 */
bool Estimator::confirmLowRankTerrainCandidate(uint64_t observation_us,const Pose3& candidate) {
  // 重新匹配同一缓存帧时观测时间不变：不推进计时，也不改写链尾候选。
  if(observation_us<=low_rank_last_us_)return false;
  const bool consistent=low_rank_since_us_&&
      observation_us-low_rank_last_us_<=config_.tof_timeout_us&&
      std::hypot(candidate.x_m-low_rank_candidate_.x_m,candidate.y_m-low_rank_candidate_.y_m)<.03&&
      std::abs(wrapAngle(candidate.yaw_rad-low_rank_candidate_.yaw_rad))<.03;
  if(!consistent)low_rank_since_us_=observation_us;
  low_rank_candidate_=candidate;low_rank_last_us_=observation_us;
  return observation_us-low_rank_since_us_>=50000;
}

/**
 * @brief 低支持全秩地形候选的跨帧确认。
 * @param observation_us 本次匹配真正贡献观测的最新帧时间，us。
 * @param state_us 候选表达的状态时间，us，用于按状态速度、状态航向变化补偿帧间运动。
 * @param candidate 本次匹配在信任域内收敛到的绝对位姿。
 * @return 观测时间连续保持至少 50 ms 且相邻候选对齐后位置、航向差小于 3 cm、0.03 rad 时为 true。
 * @note 只维护确认状态，不修改滤波器状态。确认计时只由贡献非零观测的帧时间推进：处理时间流逝、
 *       其他传感器的空帧或零信息帧都不能替代新的支撑观测。候选是按各自状态时间表达的绝对位姿，
 *       两帧之间机体已在运动，因此比较前用状态速度把上一候选对齐到本次状态时间；否则正常巡飞
 *       速度就会让正确候选互相判为跳变。航向同样按状态航向的变化补偿帧间正常转弯：曝光姿态补偿
 *       只把射线换到曝光时刻，不消除两帧候选之间机体实际转过的角度。
 */
bool Estimator::confirmSparseTerrainCandidate(uint64_t observation_us,uint64_t state_us,const Pose3& candidate) {
  // 重新匹配同一缓存帧时观测时间不变：不推进计时，也不改写链尾候选。
  if(observation_us<=sparse_last_us_)return false;
  bool consistent=false;
  if(sparse_since_us_&&observation_us-sparse_last_us_<=config_.tof_timeout_us) {
    const double gap=state_us>sparse_state_us_?(state_us-sparse_state_us_)*1e-6:0.0;
    const double predicted_x=sparse_candidate_.x_m+state_.velocity_enu_mps.x()*gap;
    const double predicted_y=sparse_candidate_.y_m+state_.velocity_enu_mps.y()*gap;
    const double predicted_yaw=sparse_candidate_.yaw_rad+wrapAngle(state_.pose.yaw_rad-sparse_state_yaw_);
    consistent=std::hypot(candidate.x_m-predicted_x,candidate.y_m-predicted_y)<.03&&
        std::abs(wrapAngle(candidate.yaw_rad-predicted_yaw))<.03;
  }
  if(!consistent)sparse_since_us_=observation_us;
  sparse_candidate_=candidate;sparse_last_us_=observation_us;
  sparse_state_us_=state_us;sparse_state_yaw_=state_.pose.yaw_rad;
  return observation_us-sparse_since_us_>=50000;
}

FusionReport Estimator::fuseTof(const TofFrame& frame,bool bounded_recovery) {
  FusionReport report;
  report.bounded_recovery_requested=bounded_recovery;
  if(!bounded_recovery)terrain_recovery_since_us_=terrain_recovery_last_us_=0;
  // 低秩与低支持全秩候选链只在“等待确认”或“确认后融合”两种结果中保留。其余返回（帧过期、
  // 重复、姿态缺失、样本不足、法向不独立、支持流失、残差、信任域、恢复门限、结构不可观测）
  // 都中断候选链，下一次匹配重新计时，不能继承中断前的 50 ms。
  struct CandidateChainGuard {
    uint64_t& since;uint64_t& latest;uint64_t* state{nullptr};bool keep{false};
    ~CandidateChainGuard(){if(!keep){since=latest=0;if(state)*state=0;}}
  } low_rank_guard{low_rank_since_us_,low_rank_last_us_},
    sparse_guard{sparse_since_us_,sparse_last_us_,&sparse_state_us_};
  if(frame.sensor_index<0 || frame.sensor_index>=3 || !frame.sim_time_us ||
     frame.sim_time_us<=last_tof_us_[frame.sensor_index]) {
    report.stale=true;report.reason="tof_invalid_or_duplicate";return report;
  }
  advanceTo(frame.sim_time_us);
  if(!fresh(frame.sim_time_us,config_.tof_timeout_us)) {
    report.stale=true;report.reason="tof_stale";return report;
  }
  last_tof_us_[frame.sensor_index]=frame.sim_time_us;tof_cache_[frame.sensor_index]=frame;
  struct ConfirmationGuard {
    uint64_t& since;uint64_t& latest;bool keep{false};
    ~ConfirmationGuard(){if(!keep)since=latest=0;}
  } confirmation{terrain_recovery_since_us_,terrain_recovery_last_us_};
  std::array<std::optional<Eigen::Matrix3d>,3> attitude_deltas;
  std::array<bool,3> rotated{};bool missing_attitude=false,exposure_ready=false;
  for(const auto& cached:tof_cache_){
    if(cached.sensor_index<0||!fresh(cached.sim_time_us,config_.tof_timeout_us)||
        cached.sim_time_us<=assimilated_tof_us_[cached.sensor_index])continue;
    const auto index=cached.sensor_index;
    attitude_deltas[index]=attitudeDelta(cached.sim_time_us);
    if(!attitude_deltas[index]){missing_attitude=true;continue;}
    exposure_ready=true;rotated[index]=!attitude_deltas[index]->isIdentity(0);
  }
  // 1. 缓存三个方向的新鲜帧，以预测位姿为起点做最多五轮鲁棒点到线/点到面匹配。
  const Pose3 prior=state_.pose;
  Pose3 working=prior;
  Eigen::Matrix3d info=Eigen::Matrix3d::Zero(), modes=Eigen::Matrix3d::Identity();
  Eigen::Vector3d values=Eigen::Vector3d::Zero();
  int count=0,rank=0;
  double sum_squared=0;
  // 迭代支持保留：记录每次线性化真正贡献观测的 (sensor,cell) 集合，与首次成功线性化比较。
  std::array<bool,3*kTofCellCount> pass_support{}, initial_support{};
  int pass_support_count=0, initial_support_count=0;
  // 对 [x,y,yaw] 一阶有信息的 (sensor,cell) 集合：地面回波等零雅可比返回只算支持与内点，
  // 不算结构信息，不能用来把候选凑到整秩稠密门限，也不能推进候选确认的观测时间。
  std::array<bool,3*kTofCellCount> pass_informative{};
  int informative_count=0;
  bool initial_support_taken=false;
  const auto linearize=[&](Eigen::Vector3d& step) {
    info.setZero(); Eigen::Vector3d gradient=Eigen::Vector3d::Zero();
    count=0;sum_squared=0; int independent_normals=0; Eigen::Vector3d first_normal=Eigen::Vector3d::Zero();
    pass_support.fill(false);pass_support_count=0;
    pass_informative.fill(false);informative_count=0;
    const auto current_rotation=rotation(working.roll_rad,working.pitch_rad,working.yaw_rad);
    for(const auto& cached:tof_cache_) {
      if(cached.sensor_index<0 || !attitude_deltas[cached.sensor_index])continue;
      // 各传感器帧可能在不同时间采样；按当前速度回退到曝光时刻，避免把运动误当成地图误差。
      const double age=(state_.sim_time_us-cached.sim_time_us)*1e-6;
      Pose3 exposure_pose=working;
      exposure_pose.x_m-=state_.velocity_enu_mps.x()*age;
      exposure_pose.y_m-=state_.velocity_enu_mps.y()*age;
      exposure_pose.z_m-=state_.velocity_enu_mps.z()*age;
      Eigen::Matrix3d exposure_rotation=current_rotation;
      if(rotated[cached.sensor_index])exposure_rotation*=*attitude_deltas[cached.sensor_index];
      for(int cell=0;cell<64;++cell) {
        LineObservation observation;
        const bool observed=config_.terrain ? terrainObservation(cached,cell,exposure_pose,exposure_rotation,observation) : lineObservation(cached,cell,exposure_pose,exposure_rotation,observation);
        if(!observed)continue;
        const int support_index=cached.sensor_index*kTofCellCount+cell;
        if(!pass_support[support_index]){pass_support[support_index]=true;++pass_support_count;}
        if(!pass_informative[support_index]&&observation.jacobian.norm()>1e-9){
          pass_informative[support_index]=true;++informative_count;
        }
        if(config_.terrain) {
          if(first_normal.squaredNorm()<0.5) first_normal=observation.normal;
          else if(independent_normals<2 && first_normal.cross(observation.normal).norm()>0.20) independent_normals=2;
        }
        // 信息矩阵 I=ΣwJᵀJ、梯度 g=ΣwJᵀr；这里只优化 [x,y,yaw]，高度由独立观测提供。
        const double weight=huber(observation.residual,config_.tof_sigma_m)/std::pow(config_.tof_sigma_m,2);
        info+=weight*observation.jacobian.transpose()*observation.jacobian;
        gradient+=weight*observation.jacobian.transpose()*observation.residual;
        sum_squared+=observation.residual*observation.residual;++count;
      }
    }
    if(count<(config_.terrain?8:2)){
      report.stale=missing_attitude&&!exposure_ready;report.degenerate=!report.stale;
      report.reason=report.stale?"tof_attitude_history_missing":"too_few_structural_returns";return false;
    }
    // 相邻像素共享系统误差，按每 8 个像素最多贡献一个独立样本，避免信息量虚高。
    const double correlated=std::max(1.0,count/8.0);
    info/=correlated;gradient/=correlated;
    // 2. I 的特征向量给出约束方向，特征值表示信息强度。单墙通常缺沿墙方向信息；
    //    只对超过阈值的方向求 δ=-I⁺g，弱方向保留先验，避免退化矩阵强行求逆。
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(info);
    if(solver.info()!=Eigen::Success){report.reason="structure_eigen_failure";return false;}
    values=solver.eigenvalues();modes=solver.eigenvectors();
    const double threshold=std::max(0.1,values(2)*(config_.terrain?1e-3:1e-4));
    step.setZero();rank=0;
    for(int axis=0;axis<3;++axis)if(values(axis)>threshold) {
      ++rank;step-=modes.col(axis)*(modes.col(axis).dot(gradient)/values(axis));
    }
    if(!rank){report.degenerate=true;report.reason="structure_unobservable";return false;}
    if(config_.terrain && independent_normals<2){report.degenerate=true;report.gated=true;report.reason="terrain_normals_not_independent";return false;}
    if(config_.terrain && !initial_support_taken){initial_support=pass_support;initial_support_count=pass_support_count;initial_support_taken=true;}
    return true;
  };
  for(int iteration=0;iteration<5;++iteration) {
    Eigen::Vector3d step;
    if(!linearize(step))return report;
    report.inliers=count;report.innovation_norm=std::sqrt(sum_squared/count);
    step*=std::min(1.0,0.2/std::max(step.norm(),1e-9));
    // 地形匹配的接受位姿必须已经在本轮线性化中评估过：收敛或到达最后一轮都不再施加该步，
    // 否则被检查的 (sensor,cell) 支持与残差对应上一轮位姿，而 shift 已经包含这一轮位移。
    // 点到线匹配保持原有流程，收敛时的微小步仍然施加。
    const bool converged=step.norm()<1e-5;
    if(config_.terrain&&(converged||iteration==4))break;
    working.x_m+=step.x();working.y_m+=step.y();working.yaw_rad=wrapAngle(working.yaw_rad+step.z());
    if(converged)break;
  }
  // 本次匹配真正对 [x,y,yaw] 贡献信息的最新帧时间。候选确认的 50 ms 窗口只由它推进：其他传感器
  // 的空帧或零雅可比帧会重新匹配缓存里的旧帧，观测时间不变，不能用调用时刻的状态时间冒充新观测。
  uint64_t support_latest_us=0;
  for(const auto& cached:tof_cache_)
    if(cached.sensor_index>=0&&attitude_deltas[cached.sensor_index]) {
      const auto base=static_cast<std::size_t>(cached.sensor_index)*kTofCellCount;
      for(int cell=0;cell<kTofCellCount;++cell)
        if(pass_informative[base+cell]) {support_latest_us=std::max(support_latest_us,cached.sim_time_us);break;}
    }
  // 3. 支持保留、残差 RMS 和位姿信任域共同检查匹配可信度，避免错误表面关联引起大幅跳变。
  Eigen::Vector3d shift(working.x_m-prior.x_m,working.y_m-prior.y_m,wrapAngle(working.yaw_rad-prior.yaw_rad));
  report.fit_rank=rank;report.fit_translation_m=shift.head<2>().norm();report.fit_yaw_rad=shift.z();
  report.fit_dx_m=shift.x();report.fit_dy_m=shift.y();
  // 信任域内的普通地形匹配比较初次与末次线性化的 (sensor,cell) 支持：位移后残差只在仍然关联
  // 上的少数点上计算，低残差因此不能证明关联正确；支持大面积流失时直接拒绝，不更新状态、
  // 协方差、绝对参考与已融合时间。超出信任域的位移仍由 bounded recovery 的既有候选门槛处理。
  if(config_.terrain && initial_support_count>0 &&
      shift.head<2>().norm()<=config_.terrain_max_translation_update_m &&
      std::abs(shift.z())<=config_.terrain_max_yaw_update_rad) {
    int retained=0;
    for(int index=0;index<3*kTofCellCount;++index)if(initial_support[index]&&pass_support[index])++retained;
    report.support_initial=initial_support_count;report.support_retained=retained;
    if(retained*5<initial_support_count*4){report.gated=true;report.degenerate=true;report.reason="terrain_support_retention_gate";return report;}
  }
  if (!std::isfinite(sum_squared) || count < 1 || std::sqrt(sum_squared/count) > (config_.terrain ? config_.terrain_plane_gate_m : 0.20)) {
    report.gated=true; report.degenerate=true; report.reason="tof_residual_gate"; return report;
  }
  bool recovering=false;
  if(config_.terrain && (shift.head<2>().norm()>config_.terrain_max_translation_update_m || std::abs(shift.z())>config_.terrain_max_yaw_update_rad)) {
    report.gated=true;report.degenerate=true;report.reason="terrain_update_trust_region";
    if(!bounded_recovery){report.recovery_gate="disabled";return report;}
    if(rank<3||count<24){report.recovery_gate="candidate_geometry";return report;}
    if(shift.head<2>().norm()>2*config_.terrain_max_translation_update_m){report.recovery_gate="candidate_translation";return report;}
    if(std::abs(shift.z())>config_.terrain_max_yaw_update_rad){report.recovery_gate="candidate_yaw";return report;}
    const Pose3 candidate=working;
    const int candidate_count=count;
    // 每次实际融合仍限制在原信任域内，并在截断位置重新建立对应面、残差和信息矩阵。
    shift*=config_.terrain_max_translation_update_m/shift.head<2>().norm();
    working.x_m=prior.x_m+shift.x();working.y_m=prior.y_m+shift.y();
    working.yaw_rad=wrapAngle(prior.yaw_rad+shift.z());
    Eigen::Vector3d step;
    if(!linearize(step)){report.recovery_gate="clipped_linearization";return report;}
    if(rank<3||count<24||count*5<candidate_count*4){report.recovery_gate="clipped_geometry";return report;}
    if(std::sqrt(sum_squared/count)>config_.tof_sigma_m){report.recovery_gate="clipped_residual";return report;}
    const bool consistent=terrain_recovery_since_us_&&frame.sim_time_us>terrain_recovery_last_us_&&
        frame.sim_time_us-terrain_recovery_last_us_<=config_.tof_timeout_us&&
        std::hypot(candidate.x_m-terrain_recovery_candidate_.x_m,candidate.y_m-terrain_recovery_candidate_.y_m)<.03&&
        std::abs(wrapAngle(candidate.yaw_rad-terrain_recovery_candidate_.yaw_rad))<.03;
    if(!consistent)terrain_recovery_since_us_=frame.sim_time_us;
    terrain_recovery_candidate_=candidate;terrain_recovery_last_us_=frame.sim_time_us;
    if(frame.sim_time_us-terrain_recovery_since_us_<50000){confirmation.keep=true;report.recovery_gate="confirmation";report.reason="terrain_recovery_pending";return report;}
    recovering=true;report.gated=false;report.degenerate=false;
    terrain_recovery_since_us_=terrain_recovery_last_us_=0;
  }
  // 低秩匹配只约束部分方向：信任域内的单个候选可以沿不可观测方向漂移。
  // 相邻帧候选在 50 ms 观测跨度内未保持 3 cm/0.03 rad 一致时拒绝本次匹配，位姿、协方差、
  // 已融合时间和累计信息都不更新；确认后按相邻差继续检查，出现跳变重新等待确认。
  if(config_.terrain && rank<3) {
    const bool confirmed=confirmLowRankTerrainCandidate(support_latest_us,working);
    low_rank_guard.keep=true;
    if(!confirmed) {
      report.gated=true;report.degenerate=true;report.reason="terrain_low_rank_confirmation_pending";return report;
    }
  }
  // 低支持的整秩候选同样要求跨帧确认：不足 bounded recovery 候选几何门限（24 点）的帧可以用
  // 很少的端点把残差压到毫米级，但按点选最近面的关联在半米级位置上并不唯一，单帧就改写航向会
  // 把关联误差直接写进状态。门限按真正贡献 [x,y,yaw] 信息的返回数计，地面零雅可比回波不能把
  // 低支持帧凑成稠密帧。对比的是按状态速度、状态航向变化对齐后的候选链，与链条相差超过
  // 3 cm/0.03 rad，或贡献信息的帧时间未连续覆盖 50 ms 时只记录候选，不更新位姿、协方差、
  // 已融合时间、绝对定位时间与结构定位等级。
  if(config_.terrain && rank>=3 && !recovering && informative_count<24) {
    const bool confirmed=confirmSparseTerrainCandidate(support_latest_us,state_.sim_time_us,working);
    sparse_guard.keep=true;
    if(!confirmed){report.gated=true;report.reason="terrain_low_support_confirmation_pending";return report;}
  }
  if(structural_information_us_ && frame.sim_time_us>structural_information_us_) {
    const double dt=(frame.sim_time_us-structural_information_us_)*1e-6;
    structural_information_*=std::exp(-std::min(dt,10.0)/2.0);
  }
  structural_information_+=info;
  structural_information_us_=frame.sim_time_us;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> cumulative_solver(structural_information_);
  int cumulative_rank=0;
  if(cumulative_solver.info()==Eigen::Success) {
    const auto cumulative_values=cumulative_solver.eigenvalues();
    const double cumulative_threshold=std::max(0.1,cumulative_values(2)*1e-4);
    for(int axis=0;axis<3;++axis) if(cumulative_values(axis)>cumulative_threshold) ++cumulative_rank;
  }
  // 4. 将位移投影到可观测特征方向，作为 EKF 低维伪观测，噪声约为 1/特征值。
  //    rank<3 时仍能更新部分方向，因此 accepted 与 degenerate 可以同时为真。
  Eigen::MatrixXd h=Eigen::MatrixXd::Zero(rank,7),noise=Eigen::MatrixXd::Zero(rank,rank);
  Eigen::VectorXd residual(rank);int row=0;
  const double threshold=std::max(0.1,values(2)*(config_.terrain?1e-3:1e-4));
  for(int axis=0;axis<3;++axis)if(values(axis)>threshold) {
    h(row,0)=modes(0,axis);h(row,1)=modes(1,axis);h(row,3)=modes(2,axis);
    residual(row)=modes.col(axis).dot(shift);noise(row,row)=std::max(1.0/values(axis),1e-4);++row;
  }
  if(recovering) {
    const Eigen::VectorXd correction=state_.covariance*h.transpose()*
        (h*state_.covariance*h.transpose()+noise).ldlt().solve(residual);
    if(!correction.allFinite()||correction.head<2>().norm()>config_.terrain_max_translation_update_m||
        std::abs(correction(3))>config_.terrain_max_yaw_update_rad) {
      report.gated=true;report.recovery_gate="filter_step";report.reason="terrain_recovery_filter_step_gated";return report;
    }
  }
  update(h,residual,noise);state_.degenerate_geometry=rank<3;
  // 每帧深度只计权一次；若本次因几何退化未能单独定位，仍保留缓存等待互补方向。
  for(const auto& cached:tof_cache_)
    if(cached.sensor_index>=0 && attitude_deltas[cached.sensor_index])
      assimilated_tof_us_[cached.sensor_index]=cached.sim_time_us;
  // 衰减累计信息只用于诊断，不能把当前不可观测的 XY 方向当作可用的绝对定位来源。
  // 5. Schur 补 Ixy-Ixy,yaw*Iyaw,xy/Iyaw,yaw 消去航向耦合，判断未知航向下 XY 是否可观测。
  //    最小特征值过门限才刷新本机绝对定位时间；累计秩不参与此决定。
  Eigen::Matrix2d xy_information=info.block<2,2>(0,0);
  if (info(2,2)>1e-9) xy_information-=info.block<2,1>(0,2)*info.block<1,2>(2,0)/info(2,2);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> xy_solver(xy_information);
  const bool xy_observable=xy_solver.info()==Eigen::Success && xy_solver.eigenvalues()(0)>threshold;
  if(xy_observable) last_absolute_us_=frame.sim_time_us;
  last_local_tof_us_=frame.sim_time_us;
  report.accepted=true;report.degenerate=rank<3;report.inliers=count;
  report.innovation_norm=std::sqrt(sum_squared/count);report.reason=(recovering?"terrain_bounded_recovery_rank_":config_.terrain?"terrain_point_to_plane_rank_":"point_to_line_rank_")+std::to_string(rank)+"_cumulative_"+std::to_string(cumulative_rank);
  return report;
}

FusionReport Estimator::fuseOpticalFlow(const FlowSample& sample) {
  FusionReport report;
  if (!sample.sim_time_us || sample.sim_time_us <= last_flow_us_ ||
      !std::isfinite(sample.vx_body_mps) || !std::isfinite(sample.vy_body_mps) ||
      !std::isfinite(sample.quality) || !std::isfinite(sample.variance_m2s2) ||
      sample.quality < 0.0 || sample.quality > 1.0 || sample.variance_m2s2 <= 0.0) {
    report.stale=true; report.reason="flow_invalid_or_duplicate"; return report;
  }
  advanceTo(sample.sim_time_us);
  if (sample.quality < 0.5 || !fresh(sample.sim_time_us, config_.flow_timeout_us)) {
    report.gated=true; report.reason="flow_quality_gate"; return report;
  }
  const auto delta=attitudeDelta(sample.sim_time_us);
  if (!delta) {
    report.stale=true; report.reason="flow_attitude_history_missing"; return report;
  }
  const Eigen::Matrix3d r=rotation(state_.pose.roll_rad,state_.pose.pitch_rad,state_.pose.yaw_rad)*(*delta);
  const Eigen::Vector2d measured(sample.vx_body_mps,sample.vy_body_mps);
  Eigen::Matrix<double,2,7> h=Eigen::Matrix<double,2,7>::Zero();
  // v_body_xy=(Rᵀ*v_enu).head<2>()；包含 roll/pitch 的旋转让 vz 也能影响机体 XY。
  // yaw 是滤波状态；其导数为 Rᵀ*(vy,-vx,0)，保留航向与世界速度的不确定度耦合。
  h.block<2,3>(0,4)=r.transpose().topRows<2>();
  h.block<2,1>(0,3)=(r.transpose()*Eigen::Vector3d(state_.velocity_enu_mps.y(),-state_.velocity_enu_mps.x(),0)).head<2>();
  const Eigen::Vector2d residual=measured-h.block<2,3>(0,4)*state_.velocity_enu_mps;
  // 较低质量增大方差、减小权重；光流提供速度约束，位置仍随积分漂移。
  Eigen::Matrix2d noise=Eigen::Matrix2d::Identity()*std::max(sample.variance_m2s2,1e-6)/sample.quality;
  report.innovation_norm=residual.norm();
  // 协方差感知新息门：S=HPHᵀ+R 归一化残差，与静态地标同一套判据，门限取 2 自由度卡方
  // 99.9% 分位（13.816）。拒绝时不执行测量更新，也不刷新最近有效光流时间与 flow_valid_；
  // advanceTo 已在门控前推进状态，故拒绝帧之后的状态时间是预测后的时间。
  // 报告保留残差范数（m/s）；NIS 仅在有限时写入 innovation_nis，接受与拒绝帧都能定位异常幅度。
  const Eigen::Matrix2d innovation=h*state_.covariance*h.transpose()+noise;
  const double mahalanobis=residual.dot(innovation.ldlt().solve(residual));
  if(std::isfinite(mahalanobis))report.innovation_nis=mahalanobis;
  if(!std::isfinite(mahalanobis)||mahalanobis>13.816){report.gated=true;report.reason="flow_innovation_gated";return report;}
  update(h,residual,noise);
  last_flow_us_=sample.sim_time_us; flow_valid_=true; state_.flow_valid=true;
  report.accepted=true; report.reason="optical_flow_velocity";
  return report;
}

FusionReport Estimator::fuseStaticLandmark(uint64_t stamp, const Eigen::Vector3d& landmark,
    const Eigen::Vector3d& relative, double variance) {
  FusionReport report;
  if(!stamp||stamp<=last_landmark_us_||!landmark.allFinite()||!relative.allFinite()||
      !std::isfinite(variance)||variance<=0||relative.norm()<.1||relative.norm()>8) {
    report.stale=true;report.reason="landmark_invalid_or_duplicate";return report;
  }
  advanceTo(stamp);
  if(!fresh(stamp,150000)){report.stale=true;report.reason="landmark_stale";return report;}
  const auto delta=attitudeDelta(stamp);
  if(!delta){report.stale=true;report.reason="landmark_attitude_history_missing";return report;}
  last_landmark_us_=stamp;
  const double age=(state_.sim_time_us-stamp)*1e-6;
  const Eigen::Matrix3d r=rotation(state_.pose.roll_rad,state_.pose.pitch_rad,state_.pose.yaw_rad)*(*delta);
  const Eigen::Vector3d displacement=landmark-Eigen::Vector3d(state_.pose.x_m,state_.pose.y_m,state_.pose.z_m)
      +state_.velocity_enu_mps*age;
  const Eigen::Vector3d residual=relative-r.transpose()*displacement;
  Eigen::Matrix<double,3,7> h=Eigen::Matrix<double,3,7>::Zero();
  h.block<3,3>(0,0)=-r.transpose();
  h.block<3,3>(0,4)=age*r.transpose();
  h.col(3)=r.transpose()*Eigen::Vector3d(displacement.y(),-displacement.x(),0);
  // 速度回退期间的额外位置噪声取 σ=1.5*age² m，计入未建模加速度的影响。
  const Eigen::Matrix3d noise=Eigen::Matrix3d::Identity()*(variance+2.25*std::pow(age,4));
  const Eigen::Matrix3d innovation=h*state_.covariance*h.transpose()+noise;
  const double mahalanobis=residual.dot(innovation.ldlt().solve(residual));
  if(std::isfinite(mahalanobis))report.innovation_nis=mahalanobis;
  if(!std::isfinite(mahalanobis)||mahalanobis>11.35||residual.norm()>1) {
    report.gated=true;report.reason="landmark_innovation_gated";return report;
  }
  update(h,residual,noise);
  last_absolute_us_=stamp;
  report.accepted=true;report.innovation_norm=residual.norm();report.reason="static_visual_landmark";
  return report;
}

// 高度辅助直接替换 z 并清除其交叉协方差，以独立测量方差重建 Pzz；
// 连续高度间隔在 (1 ms,250 ms) 内时差分得到 vz，保持其来源标记。
// vz 完全由两个相邻高度差商决定，误差只来自这两次独立高度噪声，因此同步重建其协方差：
// Var(vz)=2σh²/dt²，与最新高度共用 Cov(z,vz)=σh²/dt，且与其余状态不相关；否则旧的 vz
// 方差与 x/y-vz 交叉项会保留，俯仰非零时把普通光流新息放大成水平位置跳变。
FusionReport Estimator::fuseHeightAssist(const HeightAssistSample&s){
  FusionReport q;
  if(s.source!="SIM_HEIGHT_ASSIST"||!std::isfinite(s.z_world_m)||s.sim_time_us<=last_height_us_){q.stale=true;q.reason="height_invalid_stale_source";return q;}
  advanceTo(s.sim_time_us);
  q.innovation_norm=std::abs(s.z_world_m-state_.pose.z_m);
  state_.pose.z_m=s.z_world_m;
  const double height_variance=std::max(1e-6,config_.height_sigma_m*config_.height_sigma_m);
  state_.covariance.row(2).setZero();state_.covariance.col(2).setZero();state_.covariance(2,2)=height_variance;
  if(previous_height_us_&&s.sim_time_us>previous_height_us_){
    const double dt=(s.sim_time_us-previous_height_us_)*1e-6;
    if(dt>.001&&dt<.25){
      state_.velocity_enu_mps.z()=(s.z_world_m-previous_height_m_)/dt;
      state_.vz_derived_from_height=true;
      state_.covariance.row(6).setZero();state_.covariance.col(6).setZero();
      state_.covariance(6,6)=std::max(1e-6,2.0*height_variance/(dt*dt));
      state_.covariance(2,6)=state_.covariance(6,2)=height_variance/dt;
    }
  }
  previous_height_m_=s.z_world_m;previous_height_us_=last_height_us_=s.sim_time_us;
  state_.height_assisted=state_.z_valid=true;q.accepted=true;q.reason="SIM_HEIGHT_ASSIST";
  return q;
}
// 首个有效气压绑定当时的估计高度；气压比换算相对高度后，以 z 的标量观测融合。
// 辅助高度仍新鲜时跳过气压更新，避免两类高度来源反复拉动同一状态。
FusionReport Estimator::fuseBaroPressure(const ImuSample&s){FusionReport q;if(!config_.use_baro_fallback||!s.pressure_valid||!std::isfinite(s.absolute_pressure_hpa)||s.absolute_pressure_hpa<100||s.sim_time_us<=last_baro_us_){q.reason="baro_invalid";return q;}advanceTo(s.sim_time_us);if(!baro_reference_hpa_){baro_reference_hpa_=s.absolute_pressure_hpa;baro_reference_z_=state_.pose.z_m;}if(fresh(last_height_us_,config_.height_timeout_us)){q.reason="baro_skipped_height_assist";return q;}double z=baro_reference_z_+44330*(1-std::pow(s.absolute_pressure_hpa/baro_reference_hpa_,.190294957));Eigen::Matrix<double,1,7>h=Eigen::Matrix<double,1,7>::Zero();h(0,2)=1;Eigen::VectorXd r(1);r(0)=z-state_.pose.z_m;Eigen::MatrixXd rc(1,1);rc(0,0)=config_.baro_sigma_m*config_.baro_sigma_m;update(h,r,rc);last_baro_us_=s.sim_time_us;q.accepted=true;q.reason="baro_relative_to_initial_prior";return q;}
}

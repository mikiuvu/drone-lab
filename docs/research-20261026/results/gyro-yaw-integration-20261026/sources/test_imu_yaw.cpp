#include "companion/estimator.hpp"
#include "companion/gyro_yaw_increment.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>

using namespace companion;

// 带位置-航向交叉协方差的初始配置：已知平面观测能同时修正地图航向。
static EstimatorConfig YawConfig(double yaw_rad) {
  EstimatorConfig config;
  config.initial_pose.x_m=.5;config.initial_pose.y_m=0;config.initial_pose.z_m=1.5;
  config.initial_pose.roll_rad=0;config.initial_pose.pitch_rad=0;config.initial_pose.yaw_rad=yaw_rad;
  config.initial_covariance.setIdentity();config.initial_covariance*=.01;
  config.initial_covariance(0,3)=config.initial_covariance(3,0)=.004;
  return config;
}

// 送入一条平飞绕 z 的 IMU：物理 yaw 速率等于 yaw_dot，姿态只给同曝光 roll/pitch。
// gyro_valid=false 表示角速度字段缺失；attitude_valid 与运行期一样取锚点有效。
static double FeedLevelYaw(Estimator& estimator,GyroYawSource& source,uint64_t us,double yaw_dot,
                           bool gyro_valid=true) {
  const Eigen::Vector3d gyro=gyro_valid?Eigen::Vector3d(0,0,yaw_dot):Eigen::Vector3d::Zero();
  const auto update=source.update(us,gyro,gyro_valid,0.0,0.0,true);
  ImuSample sample; sample.sim_time_us=us; sample.attitude_valid=update.anchor_valid;
  sample.roll_flu_rad=0.0; sample.pitch_flu_rad=0.0; sample.yaw_enu_rad=update.yaw_rad;
  estimator.predict(sample);
  return update.yaw_rad;
}

int main() {
  EstimatorConfig config;
  config.initial_pose={.5,0,1.5,0,0,.4};
  config.initial_covariance.setIdentity();config.initial_covariance*=.01;
  config.initial_covariance(0,3)=config.initial_covariance(3,0)=.004;
  Estimator estimator(config);
  ImuSample sample;sample.sim_time_us=1000000;sample.attitude_valid=true;sample.yaw_enu_rad=3.1;
  assert(estimator.yawAfterImu(sample)==.4);
  estimator.predict(sample);
  assert(estimator.estimate().pose.yaw_rad==.4);

  // 位置与航向的交叉协方差使已知平面观测同时修正地图航向。
  assert(estimator.fuseMapContact(sample.sim_time_us,Eigen::Vector3d::UnitX(),.4).accepted);
  const auto before=estimator.estimate();
  assert(std::abs(before.pose.yaw_rad-.4)>.001);
  sample.sim_time_us+=10000;sample.yaw_enu_rad=-3.1;
  const double expected=wrapAngle(before.pose.yaw_rad+(2*kPi-6.2));
  assert(std::abs(estimator.yawAfterImu(sample)-expected)<1e-12);
  assert(estimator.estimate().pose.yaw_rad==before.pose.yaw_rad);
  assert((estimator.estimate().covariance-before.covariance).norm()==0);
  sample.acceleration_valid=true;
  sample.acceleration_enu_mps2={std::cos(expected),std::sin(expected),0};
  estimator.predict(sample);
  assert(std::abs(estimator.estimate().pose.yaw_rad-expected)<1e-12);
  estimator.advanceTo(sample.sim_time_us+100000);
  assert((estimator.estimate().velocity_enu_mps-.1*sample.acceleration_enu_mps2).norm()<1e-12);

  const double current=estimator.estimate().pose.yaw_rad;
  sample.yaw_enu_rad=0;
  assert(estimator.yawAfterImu(sample)==current);
  sample.sim_time_us+=200000;sample.attitude_valid=false;
  assert(estimator.yawAfterImu(sample)==current);
  sample.attitude_valid=true;sample.roll_flu_rad=std::numeric_limits<double>::quiet_NaN();
  assert(estimator.yawAfterImu(sample)==current);
  sample.roll_flu_rad=0;sample.acceleration_enu_mps2.x()=std::numeric_limits<double>::infinity();
  assert(estimator.yawAfterImu(sample)==current);
  estimator.reset();sample.acceleration_enu_mps2.setZero();sample.yaw_enu_rad=1.2;
  assert(estimator.yawAfterImu(sample)==config.initial_pose.yaw_rad);

  // 组件合同子集：锚点、丢弃、缺口、失效、溢出与包角。
  {
    GyroYawIncrement increment;
    GyroYawIncrement::Sample gyro;
    gyro.rate_valid=true;gyro.attitude_valid=true;
    gyro.angular_velocity_flu_rad_s=Eigen::Vector3d(0,0,.5);
    gyro.source_us=1000000;
    assert(!increment.add(gyro).has_value());
    assert(increment.anchor_valid());
    gyro.source_us=1010000;
    const auto first=increment.add(gyro);
    assert(first.has_value()&&std::abs(*first-.005)<1e-15);
    const uint64_t seen=increment.last_seen_us();
    assert(!increment.add(gyro).has_value()&&increment.last_seen_us()==seen&&increment.anchor_valid());
    gyro.source_us=1005000;
    assert(!increment.add(gyro).has_value()&&increment.last_seen_us()==seen);
    gyro.source_us=0;
    assert(!increment.add(gyro).has_value()&&increment.last_seen_us()==seen);

    GyroYawIncrement still;
    gyro.source_us=2000000;gyro.angular_velocity_flu_rad_s=Eigen::Vector3d::Zero();
    assert(!still.add(gyro).has_value());
    gyro.source_us=2020000;
    const auto stationary=still.add(gyro);
    assert(stationary.has_value()&&*stationary==0.0);

    GyroYawIncrement gapped;
    gyro.angular_velocity_flu_rad_s=Eigen::Vector3d(0,0,.5);
    gyro.source_us=3000000;
    assert(!gapped.add(gyro).has_value());
    gyro.source_us=3150000;
    assert(!gapped.add(gyro).has_value()&&gapped.anchor_valid());
    gyro.source_us=3170000;
    const auto after_gap=gapped.add(gyro);
    assert(after_gap.has_value()&&std::abs(*after_gap-.01)<1e-15);

    GyroYawIncrement broken;
    gyro.source_us=4000000;gyro.rate_valid=true;
    assert(!broken.add(gyro).has_value()&&broken.anchor_valid());
    gyro.source_us=4010000;gyro.rate_valid=false;
    assert(!broken.add(gyro).has_value()&&!broken.anchor_valid());
    gyro.source_us=4020000;gyro.rate_valid=true;
    assert(!broken.add(gyro).has_value()&&broken.anchor_valid());
    gyro.source_us=4030000;
    const auto resumed=broken.add(gyro);
    assert(resumed.has_value()&&std::abs(*resumed-.005)<1e-15);

    GyroYawIncrement overflow;
    gyro.source_us=5000000;gyro.angular_velocity_flu_rad_s=Eigen::Vector3d(0,0,.5);
    assert(!overflow.add(gyro).has_value());
    gyro.source_us=5010000;gyro.angular_velocity_flu_rad_s=Eigen::Vector3d(0,1.6e308,1.6e308);
    gyro.roll_flu_rad=kPi/4;
    assert(!overflow.add(gyro).has_value()&&!overflow.anchor_valid());
    gyro.roll_flu_rad=0;

    GyroYawIncrement wrapped;
    gyro.angular_velocity_flu_rad_s=Eigen::Vector3d(0,0,2.0);
    double total=0.0;bool same_sign=true;
    for(int k=0;k<=400;++k){
      gyro.source_us=6000000+static_cast<uint64_t>(k)*5000;
      const auto step=wrapped.add(gyro);
      if(step.has_value()){total+=*step;same_sign=same_sign&&*step>0.0;}
    }
    assert(same_sign&&std::abs(total-4.0)<1e-12);
  }

  // 平飞 0.5 rad/s、100 Hz、200 个区间：地图航向跟随真实转动 1.0 rad。
  {
    Estimator driven(YawConfig(0.0));
    GyroYawSource source;
    const uint64_t start=1000000;
    for(int k=0;k<=200;++k)FeedLevelYaw(driven,source,start+static_cast<uint64_t>(k)*10000,0.5);
    assert(std::abs(wrapAngle(driven.estimate().pose.yaw_rad-1.0))<1e-9);
    assert(std::abs(source.yaw_rad())<=kPi+1e-12);
  }

  // ±pi 跨越：初始 3.0 起累计 4.25 rad，源值包角有界，地图航向无折叠跳变。
  {
    Estimator crossing(YawConfig(3.0));
    GyroYawSource source;
    const uint64_t start=2000000;
    double previous=crossing.estimate().pose.yaw_rad;
    double max_step=0.0;
    for(int k=0;k<=850;++k){
      FeedLevelYaw(crossing,source,start+static_cast<uint64_t>(k)*10000,0.5);
      const double now_yaw=crossing.estimate().pose.yaw_rad;
      max_step=std::max(max_step,std::abs(wrapAngle(now_yaw-previous)));
      previous=now_yaw;
    }
    assert(std::abs(source.yaw_rad())<=kPi+1e-12);
    assert(std::abs(wrapAngle(crossing.estimate().pose.yaw_rad-wrapAngle(3.0+4.25)))<1e-9);
    assert(max_step<.005+1e-12);
  }

  // 200 ms 缺口：恢复首点只重锚，源值连续，不补跨缺口转动；两段真实转动各自累加。
  {
    Estimator gapped(YawConfig(0.0));
    GyroYawSource source;
    const uint64_t start=3000000;
    for(int k=0;k<=50;++k)FeedLevelYaw(gapped,source,start+static_cast<uint64_t>(k)*10000,0.5);
    const double before_gap=gapped.estimate().pose.yaw_rad;
    const double source_before=source.yaw_rad();
    const uint64_t resume=start+500000+200000;
    FeedLevelYaw(gapped,source,resume,0.5);
    assert(std::abs(wrapAngle(gapped.estimate().pose.yaw_rad-before_gap))<1e-12);
    assert(std::abs(wrapAngle(source.yaw_rad()-source_before))<1e-12);
    // resume 那条已建立锚点，其后 50 个 10 ms 区间再累加 .25 rad。
    for(int k=1;k<=50;++k)FeedLevelYaw(gapped,source,resume+static_cast<uint64_t>(k)*10000,0.5);
    assert(std::abs(wrapAngle(gapped.estimate().pose.yaw_rad-.5))<1e-9);
  }

  // 地图修正保留：修正后的航向继续叠加真实转动，不被相对源重置。
  {
    Estimator corrected(YawConfig(0.0));
    GyroYawSource source;
    const uint64_t start=4000000;
    for(int k=0;k<=50;++k)FeedLevelYaw(corrected,source,start+static_cast<uint64_t>(k)*10000,0.5);
    const uint64_t correction_us=start+510000;
    FeedLevelYaw(corrected,source,correction_us,0.5);
    const double before_correction=corrected.estimate().pose.yaw_rad;
    assert(corrected.fuseMapContact(correction_us,Eigen::Vector3d::UnitX(),.4).accepted);
    const double after_correction=corrected.estimate().pose.yaw_rad;
    assert(std::abs(wrapAngle(after_correction-before_correction))>1e-6);
    uint64_t next=correction_us;
    for(int k=0;k<50;++k){next+=10000;FeedLevelYaw(corrected,source,next,0.5);}
    assert(std::abs(wrapAngle(corrected.estimate().pose.yaw_rad-(after_correction+.25)))<1e-9);
  }

  // 角速度缺失：保持航向、不回落到 PX4 绝对航向，恢复后只累加真实转动。
  {
    Estimator held(YawConfig(0.0));
    GyroYawSource source;
    const uint64_t start=5000000;
    for(int k=0;k<=50;++k)FeedLevelYaw(held,source,start+static_cast<uint64_t>(k)*10000,0.5);
    const double before=held.estimate().pose.yaw_rad;
    const double source_before=source.yaw_rad();
    const auto missing=source.update(start+510000,Eigen::Vector3d::Zero(),false,0.0,0.0,true);
    assert(!missing.delta_rad.has_value()&&!missing.anchor_valid);
    assert(missing.yaw_rad==source_before);
    ImuSample blocked; blocked.sim_time_us=start+510000; blocked.attitude_valid=missing.anchor_valid;
    blocked.yaw_enu_rad=missing.yaw_rad;
    held.predict(blocked);
    assert(std::abs(wrapAngle(held.estimate().pose.yaw_rad-before))<1e-12);
    for(int k=1;k<=51;++k)FeedLevelYaw(held,source,start+510000+static_cast<uint64_t>(k)*10000,0.5);
    assert(std::abs(wrapAngle(held.estimate().pose.yaw_rad-.5))<1e-9);
  }
}

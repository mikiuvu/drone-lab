#include <cassert>
#include <cmath>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>

#include "companion/estimator.hpp"
#include "companion/protocol.hpp"
#include "companion/terrain.hpp"

namespace {
companion::EstimatorConfig config(int id) {
  companion::EstimatorConfig c;
  c.vehicle_id=id;
  c.initial_covariance.setIdentity();
  c.initial_pose.z_m=1.0;
  return c;
}

void partialTerrainFrameKeepsStructuralValidity() {
  using namespace companion;
  using T=TerrainMap::Triangle;
  auto c=config(0);c.initial_pose.x_m=.03;c.initial_covariance*=.02;
  c.tof_mounts[0].pitch_down_rad=kPi/9;
  c.tof_mounts[0].horizontal_fov_rad=c.tof_mounts[0].vertical_fov_rad=kPi/4;
  c.terrain=std::make_shared<TerrainMap>(std::vector<T>{
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,-2),Eigen::Vector3f(2,3,2)},
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,2),Eigen::Vector3f(2,-3,2)},
      T{Eigen::Vector3f(0,.3,-2),Eigen::Vector3f(3,.3,-2),Eigen::Vector3f(3,.3,2)},
      T{Eigen::Vector3f(0,.3,-2),Eigen::Vector3f(3,.3,2),Eigen::Vector3f(0,.3,2)},
      T{Eigen::Vector3f(-3,-3,0),Eigen::Vector3f(3,-3,0),Eigen::Vector3f(3,3,0)},
      T{Eigen::Vector3f(-3,-3,0),Eigen::Vector3f(3,3,0),Eigen::Vector3f(-3,3,0)}});
  TofFrame full,partial;full.sensor_index=partial.sensor_index=0;
  for(int cell=0;cell<64;++cell){
    TerrainMap::Hit hit;
    if(c.terrain->raycast({0,0,1},Estimator::tofRayBody(c.tof_mounts[0],cell/8,cell%8),4,hit)){
      full.valid[cell]=1;full.distance_m[cell]=hit.depth_m;
      if(std::abs(hit.normal.y())<.5){partial.valid[cell]=1;partial.distance_m[cell]=hit.depth_m;}
    }
  }
  Estimator estimator(c),control(c);
  for(int step=0;step<10;++step){
    full.sim_time_us=1000000+step*20000;
    assert(estimator.fuseTof(full).accepted);
    control.fuseTof(full);
  }
  assert(estimator.estimate().xy_structural_valid);
  // 低秩候选先记录后确认：首帧只记录候选，第二帧与其一致且间隔达到 50 ms 后才融合。
  partial.sim_time_us=full.sim_time_us+20000;
  const auto pending=estimator.fuseTof(partial);
  control.advanceTo(partial.sim_time_us);
  assert(!pending.accepted&&pending.gated&&pending.degenerate);
  assert(pending.reason=="terrain_low_rank_confirmation_pending");
  // 未确认的匹配不得改动位姿和协方差；仅时间推进与对照估计器一致。
  assert(estimator.estimate().pose.x_m==control.estimate().pose.x_m);
  assert(estimator.estimate().pose.y_m==control.estimate().pose.y_m);
  assert(std::abs(wrapAngle(estimator.estimate().pose.yaw_rad-control.estimate().pose.yaw_rad))<1e-12);
  assert((estimator.estimate().covariance-control.estimate().covariance).cwiseAbs().maxCoeff()<1e-12);
  partial.sim_time_us=full.sim_time_us+80000;
  const auto part=estimator.fuseTof(partial);
  assert(part.accepted&&part.degenerate&&estimator.estimate().xy_structural_valid);
  // 整秩帧改写位姿基准后低秩链重新起算：紧随其后的低秩候选必须先等待确认。
  full.sim_time_us=partial.sim_time_us+60000;
  assert(estimator.fuseTof(full).accepted);
  partial.sim_time_us=full.sim_time_us+60000;
  const auto rearmed=estimator.fuseTof(partial);
  assert(!rearmed.accepted&&rearmed.gated&&rearmed.degenerate);
  assert(rearmed.reason=="terrain_low_rank_confirmation_pending");
}

// 低秩 ToF 候选跨帧确认：跳变候选不得推动状态，稳定重复候选确认后仍以部分观测融合。
void lowRankTofCandidateConfirmation() {
  using namespace companion;
  using T=TerrainMap::Triangle;
  auto c=config(0);c.initial_pose.x_m=.03;c.initial_covariance*=.02;
  c.tof_mounts[0].pitch_down_rad=kPi/9;
  c.tof_mounts[0].horizontal_fov_rad=c.tof_mounts[0].vertical_fov_rad=kPi/4;
  c.tof_mounts[1]=c.tof_mounts[0];c.tof_mounts[1].yaw_rad=kPi/2;
  c.terrain=std::make_shared<TerrainMap>(std::vector<T>{
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,-2),Eigen::Vector3f(2,3,2)},
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,2),Eigen::Vector3f(2,-3,2)},
      T{Eigen::Vector3f(-3,3,-2),Eigen::Vector3f(3,3,-2),Eigen::Vector3f(3,3,2)},
      T{Eigen::Vector3f(-3,3,-2),Eigen::Vector3f(3,3,2),Eigen::Vector3f(-3,3,2)},
      T{Eigen::Vector3f(-3,-3,0),Eigen::Vector3f(3,-3,0),Eigen::Vector3f(3,3,0)},
      T{Eigen::Vector3f(-3,-3,0),Eigen::Vector3f(3,3,0),Eigen::Vector3f(-3,3,0)}});
  // drop_axis 是当前安装朝向对应墙面的法向轴：0 为 x 墙、1 为 y 墙；地面始终保留。
  // scale 按同一比例放大轴向量程，模拟候选沿可观测方向漂移；地面观测不参与 [x,y,yaw] 信息。
  const auto render=[&](int sensor,double scale,uint64_t stamp,int drop_axis){
    TofFrame frame;frame.sensor_index=sensor;frame.sim_time_us=stamp;
    for(int cell=0;cell<64;++cell){
      TerrainMap::Hit hit;
      if(c.terrain->raycast(Eigen::Vector3d(0,0,1),Estimator::tofRayBody(c.tof_mounts[sensor],cell/8,cell%8),4,hit) &&
         std::abs(hit.normal(drop_axis))<.5){frame.valid[cell]=1;frame.distance_m[cell]=hit.depth_m*scale;}
    }
    return frame;
  };
  const auto sameState=[](const Estimate& a,const Estimate& b){
    return a.pose.x_m==b.pose.x_m&&a.pose.y_m==b.pose.y_m&&a.pose.z_m==b.pose.z_m&&
        a.pose.yaw_rad==b.pose.yaw_rad&&
        (a.covariance-b.covariance).cwiseAbs().maxCoeff()<1e-12;
  };
  // 墙面观测被推离地图量程，只剩不约束 [x,y,yaw] 的地面回波：本次匹配必然拒绝。
  const auto brokenFrame=[&](uint64_t stamp){
    TofFrame frame;frame.sensor_index=0;frame.sim_time_us=stamp;
    for(int cell=0;cell<64;++cell){
      TerrainMap::Hit hit;
      if(c.terrain->raycast(Eigen::Vector3d(0,0,1),Estimator::tofRayBody(c.tof_mounts[0],cell/8,cell%8),4,hit) &&
         std::abs(hit.normal.y())<.5){
        frame.valid[cell]=1;
        frame.distance_m[cell]=hit.depth_m+(std::abs(hit.normal.x())>.5?.4:0.0);
      }
    }
    return frame;
  };
  // 1. 相邻候选间隔均超过 0.10 m：始终未确认，状态只随时间推进。
  Estimator drifted(c),control(c);
  const double scales[]={1.0,1.05,1.0,1.045};
  for(int index=0;index<4;++index){
    const uint64_t stamp=1000000+static_cast<uint64_t>(index)*20000;
    const auto report=drifted.fuseTof(render(0,scales[index],stamp,1));
    control.advanceTo(stamp);
    assert(!report.accepted&&report.gated&&report.degenerate);
    assert(report.reason=="terrain_low_rank_confirmation_pending");
    assert(sameState(drifted.estimate(),control.estimate()));
    assert(std::abs(drifted.estimate().pose.x_m-.03)<1e-12);
  }
  // 2. 被拒绝的候选帧没有记为已融合：与另一方向的部分帧合并后仍达到 rank 3。
  Estimator merged(c);
  const auto pending=merged.fuseTof(render(0,1.0,1000000,1));
  assert(!pending.accepted&&pending.reason=="terrain_low_rank_confirmation_pending");
  const auto combined=merged.fuseTof(render(1,1.0,1060000,0));
  assert(combined.accepted&&combined.fit_rank==3);
  // 3. 重复稳定的部分候选在间隔达到 50 ms 后仍以低秩观测融合。
  Estimator stable(c);
  const auto first=stable.fuseTof(render(0,1.0,1000000,1));
  assert(!first.accepted&&first.degenerate);
  assert(!stable.fuseTof(render(0,1.0,1020000,1)).accepted);
  assert(!stable.fuseTof(render(0,1.0,1040000,1)).accepted);
  const auto confirmed=stable.fuseTof(render(0,1.0,1060000,1));
  assert(confirmed.accepted&&confirmed.degenerate&&confirmed.fit_rank==2);
  assert(std::abs(stable.estimate().pose.x_m)<1e-3);
  const auto continuing=stable.fuseTof(render(0,1.0,1080000,1));
  assert(continuing.accepted&&continuing.degenerate&&std::abs(continuing.fit_translation_m)<1e-3);
  // 4. 被拒绝的地形帧中断候选链：其后的低秩候选必须重新等待确认。
  const auto interrupted=stable.fuseTof(brokenFrame(1100000));
  assert(!interrupted.accepted&&interrupted.degenerate);
  const auto rearmed=stable.fuseTof(render(0,1.0,1120000,1));
  assert(!rearmed.accepted&&rearmed.reason=="terrain_low_rank_confirmation_pending");
}

// 低支持整秩候选的跨帧确认。run_20261027_092939 车辆 1 在 38.809 s 用 9 点整秩帧把航向改写
// -0.084 rad，66 ms 后的 20 点帧候选又相差约 0.08 rad；这类帧必须先跨帧确认才能融合。
void sparseRankThreeCandidateNeedsConfirmation() {
  using namespace companion;
  using T=TerrainMap::Triangle;
  auto c=config(0);c.initial_pose.x_m=.03;c.initial_covariance*=.02;
  c.tof_mounts[0].pitch_down_rad=kPi/9;
  c.tof_mounts[0].horizontal_fov_rad=c.tof_mounts[0].vertical_fov_rad=kPi/4;
  c.terrain=std::make_shared<TerrainMap>(std::vector<T>{
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,-2),Eigen::Vector3f(2,3,2)},
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,2),Eigen::Vector3f(2,-3,2)},
      T{Eigen::Vector3f(0,.3,-2),Eigen::Vector3f(3,.3,-2),Eigen::Vector3f(3,.3,2)},
      T{Eigen::Vector3f(0,.3,-2),Eigen::Vector3f(3,.3,2),Eigen::Vector3f(0,.3,2)},
      T{Eigen::Vector3f(-3,-3,0),Eigen::Vector3f(3,-3,0),Eigen::Vector3f(3,3,0)},
      T{Eigen::Vector3f(-3,-3,0),Eigen::Vector3f(3,3,0),Eigen::Vector3f(-3,3,0)}});
  const auto sameState=[](const Estimate& a,const Estimate& b){
    return a.pose.x_m==b.pose.x_m&&a.pose.y_m==b.pose.y_m&&a.pose.z_m==b.pose.z_m&&
        a.pose.yaw_rad==b.pose.yaw_rad&&
        (a.covariance-b.covariance).cwiseAbs().maxCoeff()<1e-12;
  };
  // 从相对先验偏转 yaw 的真实位姿渲染一帧，每片墙只保留 6 束：支持数远低于 bounded recovery 的
  // 24 点候选几何门限，与生产中的 9 束传感器帧同属低支持整秩匹配。
  const auto sparse=[&](double yaw,uint64_t stamp){
    TofFrame frame;frame.sensor_index=0;frame.sim_time_us=stamp;
    const Eigen::Matrix3d r=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d origin=Eigen::Vector3d(0,0,1)+r*c.tof_mounts[0].translation_body_m;
    int kept_x=0,kept_y=0;
    for(int cell=0;cell<64;++cell){
      TerrainMap::Hit hit;
      const Eigen::Vector3d ray=r*Estimator::tofRayBody(c.tof_mounts[0],cell/8,cell%8);
      if(!c.terrain->raycast(origin,ray,4,hit))continue;
      if(std::abs(hit.normal.x())>.5){if(kept_x>=6)continue;++kept_x;}
      else if(std::abs(hit.normal.y())>.5){if(kept_y>=6)continue;++kept_y;}
      else continue;
      frame.valid[cell]=1;frame.distance_m[cell]=hit.depth_m;
    }
    assert(kept_x>0&&kept_y>0&&kept_x+kept_y>=8);
    return frame;
  };
  const auto dense=[&](uint64_t stamp){
    TofFrame frame;frame.sensor_index=0;frame.sim_time_us=stamp;
    for(int cell=0;cell<64;++cell){
      TerrainMap::Hit hit;
      if(c.terrain->raycast(Eigen::Vector3d(0,0,1),Estimator::tofRayBody(c.tof_mounts[0],cell/8,cell%8),4,hit))
        {frame.valid[cell]=1;frame.distance_m[cell]=hit.depth_m;}
    }
    return frame;
  };
  Estimator estimator(c),control(c);
  // 1. 单帧低支持整秩候选只进入链条：状态、协方差与绝对定位等级都不动。
  const auto first=estimator.fuseTof(sparse(-.084,1000000));
  control.advanceTo(1000000);
  assert(!first.accepted&&first.gated&&!first.degenerate);
  assert(first.fit_rank==3&&first.inliers<24);
  assert(first.reason=="terrain_low_support_confirmation_pending");
  assert(std::abs(first.fit_yaw_rad+.084)<.02);
  assert(sameState(estimator.estimate(),control.estimate()));
  assert(!estimator.estimate().xy_structural_valid);
  // 2. 66 ms 后候选相差约 0.08 rad：链条重新计时，仍不融合。
  const auto shifted=estimator.fuseTof(sparse(-.002,1066000));
  control.advanceTo(1066000);
  assert(!shifted.accepted&&shifted.reason=="terrain_low_support_confirmation_pending");
  assert(sameState(estimator.estimate(),control.estimate()));
  assert(!estimator.estimate().xy_structural_valid);
  // 3. 连续一致的低支持候选保持 50 ms 后按整秩观测融合，绝对定位随之刷新。
  const auto confirmed=estimator.fuseTof(sparse(-.002,1126000));
  assert(confirmed.accepted&&confirmed.fit_rank==3&&!confirmed.degenerate);
  assert(estimator.estimate().xy_structural_valid);
  assert(std::abs(wrapAngle(estimator.estimate().pose.yaw_rad+.002))<.02);
  assert(std::abs(estimator.estimate().pose.x_m)<.02);
  // 4. 由稠密帧改写基准后低支持链重新起算：下一个低支持候选必须先等待确认。
  const auto full=dense(1200000);
  assert(estimator.fuseTof(full).accepted);
  const auto rearmed=estimator.fuseTof(sparse(-.002,1260000));
  assert(!rearmed.accepted&&rearmed.reason=="terrain_low_support_confirmation_pending");
  // 5. 支持数达到 24 点门限的整秩帧不受该确认约束，仍单帧融合。
  Estimator dense_only(c);
  const auto direct=dense_only.fuseTof(dense(1000000));
  assert(direct.accepted&&direct.inliers>=24&&dense_only.estimate().xy_structural_valid);
  // 6. 缓存重匹配不得推进确认计时：首帧 pending 后只到一帧另一传感器的空帧，旧的 9 点缓存帧
  //    仍会被重新匹配，此时观测时间没有前进，位姿与协方差也不能被这次重匹配改写。
  Estimator retriggered(c),retriggered_control(c);
  const auto seeded=retriggered.fuseTof(sparse(-.084,1000000));
  assert(!seeded.accepted&&seeded.reason=="terrain_low_support_confirmation_pending");
  retriggered_control.advanceTo(1000000);
  retriggered_control.advanceTo(1060000);
  TofFrame blank;blank.sensor_index=1;blank.sim_time_us=1060000;
  const auto requeued=retriggered.fuseTof(blank);
  assert(!requeued.accepted);
  assert(requeued.reason=="terrain_low_support_confirmation_pending");
  assert(sameState(retriggered.estimate(),retriggered_control.estimate()));
  assert(!retriggered.estimate().xy_structural_valid);
}

// 候选确认在状态时间域对齐并补偿帧间正常转弯。生产里帧时间早于状态时间 10–100 ms（采样早于处理）
// 且延迟会变化，
// 巡飞速度与航向角速度都不为零：若用帧时间差外推位置、或直接比较两帧候选航向，正确候选会被
// 当成跳变而永远停在 pending。这里用已知的匀加速直线 + 匀速转弯轨迹渲染低支持整秩帧。
void sparseRankThreeConfirmsWhileMovingAndTurning() {
  using namespace companion;
  using T=TerrainMap::Triangle;
  auto c=config(0);c.initial_covariance*=.02;
  c.tof_mounts[0].pitch_down_rad=kPi/9;
  c.tof_mounts[0].horizontal_fov_rad=c.tof_mounts[0].vertical_fov_rad=kPi/4;
  c.terrain=std::make_shared<TerrainMap>(std::vector<T>{
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,-2),Eigen::Vector3f(2,3,2)},
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,2),Eigen::Vector3f(2,-3,2)},
      T{Eigen::Vector3f(0,.3,-2),Eigen::Vector3f(3,.3,-2),Eigen::Vector3f(3,.3,2)},
      T{Eigen::Vector3f(0,.3,-2),Eigen::Vector3f(3,.3,2),Eigen::Vector3f(0,.3,2)},
      T{Eigen::Vector3f(-3,-3,0),Eigen::Vector3f(3,-3,0),Eigen::Vector3f(3,3,0)},
      T{Eigen::Vector3f(-3,-3,0),Eigen::Vector3f(3,3,0),Eigen::Vector3f(-3,3,0)}});
  const uint64_t t0=1000000;const double ax=4.0,wz=1.0;
  // 真值只用于离线渲染与断言，不进入估计器。
  const auto truth=[&](uint64_t t){
    const double d=(t-t0)*1e-6;Pose3 p;p.x_m=.5*ax*d*d;p.z_m=1.0;p.yaw_rad=wz*d;return p;
  };
  const auto imuAt=[&](uint64_t t){
    ImuSample s;s.sim_time_us=t;s.attitude_valid=true;s.yaw_enu_rad=wz*(t-t0)*1e-6;
    s.acceleration_valid=true;s.acceleration_enu_mps2=Eigen::Vector3d(ax,0,0);return s;
  };
  const auto frameAt=[&](uint64_t t){
    TofFrame frame;frame.sensor_index=0;frame.sim_time_us=t;
    const Pose3 p=truth(t);
    const Eigen::Matrix3d r=Eigen::AngleAxisd(p.yaw_rad,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d origin=Eigen::Vector3d(p.x_m,p.y_m,p.z_m)+r*c.tof_mounts[0].translation_body_m;
    int kept_x=0,kept_y=0;
    for(int cell=0;cell<64;++cell){
      TerrainMap::Hit hit;
      const Eigen::Vector3d ray=r*Estimator::tofRayBody(c.tof_mounts[0],cell/8,cell%8);
      if(!c.terrain->raycast(origin,ray,4,hit))continue;
      if(std::abs(hit.normal.x())>.5){if(kept_x>=6)continue;++kept_x;}
      else if(std::abs(hit.normal.y())>.5){if(kept_y>=6)continue;++kept_y;}
      else continue;
      frame.valid[cell]=1;frame.distance_m[cell]=hit.depth_m;
    }
    assert(kept_x>0&&kept_y>0&&kept_x+kept_y>=8);
    return frame;
  };
  Estimator estimator(c);
  estimator.reset(t0);
  for(uint64_t t=t0;t<=1200000;t+=10000)estimator.predict(imuAt(t));
  // 第一帧晚到 10 ms：只记录候选，不融合。
  const auto first=estimator.fuseTof(frameAt(1190000));
  assert(!first.accepted&&first.gated&&first.fit_rank==3&&first.inliers<24);
  assert(first.reason=="terrain_low_support_confirmation_pending");
  for(uint64_t t=1210000;t<=1300000;t+=10000)estimator.predict(imuAt(t));
  // 第二帧晚到 60 ms：帧时间差 50 ms，状态时间差 100 ms；两帧间转过的 0.1 rad 属于正常运动。
  const auto second=estimator.fuseTof(frameAt(1240000));
  assert(second.accepted&&second.fit_rank==3&&!second.degenerate);
  const auto fused=estimator.estimate();
  assert(std::abs(fused.pose.x_m-0.18)<0.02);
  assert(std::abs(fused.pose.y_m)<0.01);
  assert(std::abs(wrapAngle(fused.pose.yaw_rad-0.30))<0.02);
}

// 低支持整秩候选的确认窗口按贡献观测的帧时间计时：其他传感器的空帧只触发缓存重匹配，既不推进
// 窗口也不让随后到达的独立一致帧被饿死；状态时间比帧时间快时不能替代曝光跨度。
void sparseConfirmationUsesContributingFrameTime() {
  using namespace companion;
  using T=TerrainMap::Triangle;
  auto c=config(0);c.initial_pose.x_m=.03;c.initial_covariance*=.02;
  c.tof_mounts[0].pitch_down_rad=kPi/9;
  c.tof_mounts[0].horizontal_fov_rad=c.tof_mounts[0].vertical_fov_rad=kPi/4;
  c.tof_mounts[1]=c.tof_mounts[0];c.tof_mounts[1].pitch_down_rad=kPi/2;
  c.terrain=std::make_shared<TerrainMap>(std::vector<T>{
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,-2),Eigen::Vector3f(2,3,2)},
      T{Eigen::Vector3f(2,-3,-2),Eigen::Vector3f(2,3,2),Eigen::Vector3f(2,-3,2)},
      T{Eigen::Vector3f(0,.3,-2),Eigen::Vector3f(3,.3,-2),Eigen::Vector3f(3,.3,2)},
      T{Eigen::Vector3f(0,.3,-2),Eigen::Vector3f(3,.3,2),Eigen::Vector3f(0,.3,2)},
      T{Eigen::Vector3f(-3,-3,0),Eigen::Vector3f(3,-3,0),Eigen::Vector3f(3,3,0)},
      T{Eigen::Vector3f(-3,-3,0),Eigen::Vector3f(3,3,0),Eigen::Vector3f(-3,3,0)}});
  const auto sameState=[](const Estimate& a,const Estimate& b){
    return a.pose.x_m==b.pose.x_m&&a.pose.y_m==b.pose.y_m&&a.pose.z_m==b.pose.z_m&&
        a.pose.yaw_rad==b.pose.yaw_rad&&
        (a.covariance-b.covariance).cwiseAbs().maxCoeff()<1e-12;
  };
  const auto sparse=[&](uint64_t stamp){
    TofFrame frame;frame.sensor_index=0;frame.sim_time_us=stamp;
    const Eigen::Matrix3d r=Eigen::AngleAxisd(-.084,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d origin=Eigen::Vector3d(0,0,1)+r*c.tof_mounts[0].translation_body_m;
    int kept_x=0,kept_y=0;
    for(int cell=0;cell<64;++cell){
      TerrainMap::Hit hit;
      const Eigen::Vector3d ray=r*Estimator::tofRayBody(c.tof_mounts[0],cell/8,cell%8);
      if(!c.terrain->raycast(origin,ray,4,hit))continue;
      if(std::abs(hit.normal.x())>.5){if(kept_x>=6)continue;++kept_x;}
      else if(std::abs(hit.normal.y())>.5){if(kept_y>=6)continue;++kept_y;}
      else continue;
      frame.valid[cell]=1;frame.distance_m[cell]=hit.depth_m;
    }
    assert(kept_x>0&&kept_y>0&&kept_x+kept_y>=8);
    return frame;
  };
  // 有效位全零的帧不提供任何观测，只重新匹配缓存里的旧帧。
  const auto blank=[&](int sensor,uint64_t stamp){TofFrame frame;frame.sensor_index=sensor;frame.sim_time_us=stamp;return frame;};
  // 1. 首帧 pending 后连续两帧其他传感器空帧：观测时间停在首帧，状态与协方差都不被改写。
  Estimator estimator(c),control(c);
  assert(!estimator.fuseTof(sparse(1000000)).accepted);
  control.advanceTo(1000000);
  control.advanceTo(1100000);
  const auto quiet=estimator.fuseTof(blank(1,1100000));
  assert(!quiet.accepted&&quiet.reason=="terrain_low_support_confirmation_pending");
  assert(sameState(estimator.estimate(),control.estimate()));
  control.advanceTo(1200000);
  const auto quiet_again=estimator.fuseTof(blank(2,1200000));
  assert(!quiet_again.accepted&&quiet_again.reason=="terrain_low_support_confirmation_pending");
  assert(sameState(estimator.estimate(),control.estimate()));
  assert(!estimator.estimate().xy_structural_valid);
  // 2. 空帧不推迟链条：首帧后 220 ms 的独立一致帧仍在 ToF 有效期窗口内，按观测跨度正常确认。
  const auto confirmed=estimator.fuseTof(sparse(1220000));
  assert(confirmed.accepted&&confirmed.fit_rank==3&&!confirmed.degenerate);
  assert(estimator.estimate().xy_structural_valid);
  assert(std::abs(wrapAngle(estimator.estimate().pose.yaw_rad+.084))<.02);
  // 3. 超过 ToF 有效期窗口的观测重新起算：300 ms 后的候选仍只进入链条。
  Estimator stale(c),stale_control(c);
  assert(!stale.fuseTof(sparse(1000000)).accepted);
  stale_control.advanceTo(1000000);
  stale_control.advanceTo(1300000);
  const auto stale_candidate=stale.fuseTof(sparse(1300000));
  assert(!stale_candidate.accepted&&stale_candidate.reason=="terrain_low_support_confirmation_pending");
  assert(sameState(stale.estimate(),stale_control.estimate()));
  assert(!stale.estimate().xy_structural_valid);
  // 4. 只命中地面的零雅可比非空帧不推进确认窗口，也不能把低支持候选凑成稠密帧。
  const auto floor_only=[&](int sensor,uint64_t stamp){
    TofFrame frame;frame.sensor_index=sensor;frame.sim_time_us=stamp;
    const Eigen::Vector3d origin(c.initial_pose.x_m,0.0,1.0);
    for(int cell=0;cell<64;++cell){
      TerrainMap::Hit hit;
      if(c.terrain->raycast(origin,Estimator::tofRayBody(c.tof_mounts[sensor],cell/8,cell%8),4,hit)&&
         std::abs(hit.normal.z())>.5){frame.valid[cell]=1;frame.distance_m[cell]=hit.depth_m;}
    }
    return frame;
  };
  Estimator grounded(c),grounded_control(c);
  assert(!grounded.fuseTof(sparse(1000000)).accepted);
  grounded_control.advanceTo(1000000);
  grounded_control.advanceTo(1100000);
  const auto floor_input=floor_only(1,1100000);
  int floor_returns=0;
  for(const auto valid:floor_input.valid)if(valid)++floor_returns;
  assert(floor_returns>=24);
  const auto floor_frame=grounded.fuseTof(floor_input);
  // 内点按全部有效回波统计（稀疏墙帧 12 点加地面 60 点），已超过 24 点门限，但结构信息仍只来自旧墙帧。
  assert(floor_frame.inliers>=24);
  assert(!floor_frame.accepted&&floor_frame.reason=="terrain_low_support_confirmation_pending");
  assert(sameState(grounded.estimate(),grounded_control.estimate()));
  assert(!grounded.estimate().xy_structural_valid);
  // 5. 状态时间比帧时间快 100 ms，但两帧曝光只差 10 ms：不能靠状态时间流逝确认。
  Estimator decoupled(c);
  const auto imu=[](uint64_t stamp){ImuSample s;s.sim_time_us=stamp;s.attitude_valid=true;return s;};
  decoupled.reset(1000000);
  for(uint64_t t=1000000;t<=1300000;t+=10000)decoupled.predict(imu(t));
  const auto before=decoupled.estimate();
  const auto late=decoupled.fuseTof(sparse(1190000));
  assert(!late.accepted&&late.reason=="terrain_low_support_confirmation_pending");
  assert(sameState(decoupled.estimate(),before));
  for(uint64_t t=1310000;t<=1400000;t+=10000)decoupled.predict(imu(t));
  const auto later=decoupled.fuseTof(sparse(1200000));
  assert(!later.accepted&&later.reason=="terrain_low_support_confirmation_pending");
  assert(!decoupled.estimate().xy_structural_valid);
  // 6. 低秩链同样按贡献帧计时：另一传感器的空帧不能把已缓存的秩 2 帧确认成融合。
  const auto partial=[&](uint64_t stamp){
    TofFrame frame;frame.sensor_index=0;frame.sim_time_us=stamp;
    for(int cell=0;cell<64;++cell){
      TerrainMap::Hit hit;
      if(c.terrain->raycast(Eigen::Vector3d(0,0,1),Estimator::tofRayBody(c.tof_mounts[0],cell/8,cell%8),4,hit)&&
         std::abs(hit.normal.y())<.5){frame.valid[cell]=1;frame.distance_m[cell]=hit.depth_m;}
    }
    return frame;
  };
  Estimator low_rank(c),low_control(c);
  low_control.advanceTo(1000000);
  const auto low_seed=low_rank.fuseTof(partial(1000000));
  assert(!low_seed.accepted&&low_seed.reason=="terrain_low_rank_confirmation_pending");
  low_control.advanceTo(1200000);
  const auto low_quiet=low_rank.fuseTof(blank(1,1200000));
  assert(!low_quiet.accepted&&low_quiet.reason=="terrain_low_rank_confirmation_pending");
  assert(sameState(low_rank.estimate(),low_control.estimate()));
  assert(!low_rank.estimate().xy_structural_valid);
}

void flowYawLinearization() {
  using namespace companion;
  for (const double yaw : {-2.8, -.4, .4, 2.8}) {
    auto c = config(30);
    c.initial_pose.yaw_rad = yaw;
    c.initial_pose.roll_rad = .2;
    c.initial_pose.pitch_rad = -.15;
    c.initial_covariance *= .0001;
    c.initial_covariance(3,3) = .04;
    Estimator estimator(c);
    ImuSample imu;
    imu.sim_time_us = 1000000;
    imu.attitude_valid = true;
    imu.roll_flu_rad = .2;
    imu.pitch_flu_rad = -.15;
    imu.yaw_enu_rad = yaw;
    imu.acceleration_valid = true;
    imu.acceleration_enu_mps2 = {10, 3, 2};
    estimator.predict(imu);
    estimator.advanceTo(1100000);
    const auto before = estimator.estimate();
    const auto bodyVelocity = [&](double heading, const Eigen::Vector3d& velocity) -> Eigen::Vector2d {
      const Eigen::Matrix3d r = (Eigen::AngleAxisd(heading, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(before.pose.pitch_rad, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(before.pose.roll_rad, Eigen::Vector3d::UnitX())).toRotationMatrix();
      return (r.transpose() * velocity).head<2>();
    };
    Eigen::Matrix<double,2,7> jacobian = Eigen::Matrix<double,2,7>::Zero();
    constexpr double step = 1e-6;
    jacobian.col(3) = (bodyVelocity(yaw + step, before.velocity_enu_mps) -
                       bodyVelocity(yaw - step, before.velocity_enu_mps)) / (2 * step);
    for (int axis = 0; axis < 3; ++axis) {
      Eigen::Vector3d delta = Eigen::Vector3d::Zero();
      delta(axis) = step;
      jacobian.col(4 + axis) = (bodyVelocity(yaw, before.velocity_enu_mps + delta) -
                               bodyVelocity(yaw, before.velocity_enu_mps - delta)) / (2 * step);
    }
    // 世界航向和速度共同旋转，不应改变机体系速度观测。
    Eigen::Matrix<double,7,1> gauge = Eigen::Matrix<double,7,1>::Zero();
    gauge(3) = 1;
    gauge(4) = -before.velocity_enu_mps.y();
    gauge(5) = before.velocity_enu_mps.x();
    assert((jacobian * gauge).norm() < 1e-8);
    const Eigen::Vector2d measured = bodyVelocity(yaw - .12, before.velocity_enu_mps);
    const Eigen::Matrix2d noise = Eigen::Matrix2d::Identity() * .0004 / .95;
    const Eigen::Matrix<double,7,2> gain = before.covariance * jacobian.transpose() *
        (jacobian * before.covariance * jacobian.transpose() + noise).inverse();
    const Eigen::Matrix<double,7,1> correction = gain * (measured - bodyVelocity(yaw, before.velocity_enu_mps));
    const Eigen::Matrix<double,7,7> a = Eigen::Matrix<double,7,7>::Identity() - gain * jacobian;
    const Eigen::Matrix<double,7,7> expected_covariance = a * before.covariance * a.transpose() + gain * noise * gain.transpose();
    assert(estimator.fuseOpticalFlow({1100000, measured.x(), measured.y(), .95, .0004}).accepted);
    const auto after = estimator.estimate();
    assert(std::abs(wrapAngle(after.pose.yaw_rad - yaw) - correction(3)) < 1e-8);
    assert((after.covariance - expected_covariance).norm() < 1e-8);
    assert(std::abs(wrapAngle(after.pose.yaw_rad - (yaw - .12))) < .09);
    assert((after.covariance - after.covariance.transpose()).norm() < 1e-12);
    assert((Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,7,7>>(after.covariance).eigenvalues().minCoeff() >= -1e-12));
  }
}

void delayedFlowUsesExposureAttitude() {
  using namespace companion;
  const auto rotate=[](double roll,double pitch,double yaw) {
    return (Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ())*
        Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY())*
        Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX())).toRotationMatrix();
  };
  for (const double turn : {-.8, .8}) {
    auto c=config(31);
    c.initial_pose.yaw_rad=.4;
    c.initial_pose.roll_rad=.2;
    c.initial_pose.pitch_rad=-.15;
    c.initial_covariance(3,3)=1e-12;
    Estimator estimator(c);
    const Eigen::Vector3d initial_body=rotate(.2,-.15,.4).transpose()*Eigen::Vector3d(.6,-.3,0);
    assert(estimator.fuseOpticalFlow({900000,initial_body.x(),initial_body.y(),1,.0001}).accepted);
    ImuSample imu;
    imu.sim_time_us=1000000;imu.attitude_valid=true;
    imu.yaw_enu_rad=-.7;imu.roll_flu_rad=.2;imu.pitch_flu_rad=-.15;
    estimator.predict(imu);
    imu.sim_time_us=1100000;imu.yaw_enu_rad+=turn;
    estimator.predict(imu);
    const auto before=estimator.estimate();
    // Raw IMU yaw has a different origin; the known map yaw at mid-exposure is .4+turn/2.
    const Eigen::Vector3d exposure_body=rotate(.2,-.15,.4+turn*.5).transpose()*before.velocity_enu_mps;
    const auto fused=estimator.fuseOpticalFlow({1050000,exposure_body.x(),exposure_body.y(),1,.0001});
    assert(fused.accepted);
    assert(fused.innovation_norm<1e-9);
    assert((estimator.estimate().velocity_enu_mps-before.velocity_enu_mps).norm()<1e-9);
    assert(std::abs(wrapAngle(estimator.estimate().pose.yaw_rad-before.pose.yaw_rad))<1e-12);
    assert(estimator.fuseOpticalFlow({1050000,0,0,1,.0001}).stale);
  }
}

void delayedFlowArbitraryRotation() {
  using namespace companion;
  const Eigen::Quaterniond origin(Eigen::AngleAxisd(-.7,Eigen::Vector3d::UnitZ())*
      Eigen::AngleAxisd(-.15,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitX()));
  for (const auto axis : {Eigen::Vector3d(1,0,0),Eigen::Vector3d(0,1,0),Eigen::Vector3d(1,2,-1).normalized().eval()}) {
    for (double map_offset : {1.1,-2.0}) {
      auto c=config(32);c.initial_pose.yaw_rad=-.7+map_offset;
      c.initial_pose.roll_rad=.2;c.initial_pose.pitch_rad=-.15;c.initial_covariance(3,3)=.04;
      Estimator estimator(c);
      const Eigen::Matrix3d map_rotation=Eigen::AngleAxisd(map_offset,Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const Eigen::Vector3d seed=(map_rotation*origin.toRotationMatrix()).transpose()*Eigen::Vector3d(.7,-.4,0);
      assert(estimator.fuseOpticalFlow({900000,seed.x(),seed.y(),1,.0001}).accepted);
      for (int i=0;i<=10;++i) {
        const Eigen::Matrix3d r=(Eigen::Quaterniond(Eigen::AngleAxisd(i*.08,axis))*origin).toRotationMatrix();
        ImuSample sample;sample.sim_time_us=1000000+i*20000;sample.attitude_valid=true;
        sample.roll_flu_rad=std::atan2(r(2,1),r(2,2));
        sample.pitch_flu_rad=std::atan2(-r(2,0),std::hypot(r(0,0),r(1,0)));
        sample.yaw_enu_rad=std::atan2(r(1,0),r(0,0));
        estimator.predict(sample);
      }
      const auto before=estimator.estimate();
      Estimator perturbed=estimator;
      const Eigen::Quaterniond exposure=Eigen::Quaterniond(Eigen::AngleAxisd(.44,axis))*origin;
      const Eigen::Vector3d body=(map_rotation*exposure.toRotationMatrix()).transpose()*before.velocity_enu_mps;
      const auto report=estimator.fuseOpticalFlow({1110000,body.x(),body.y(),1,.0001});
      assert(report.accepted&&report.innovation_norm<1e-9);
      const auto after=estimator.estimate();
      assert((after.velocity_enu_mps-before.velocity_enu_mps).norm()<1e-9);
      assert((after.covariance-after.covariance.transpose()).norm()<1e-12);
      assert((Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,7,7>>(after.covariance).eigenvalues().minCoeff()>=-1e-12));
      const Eigen::Matrix3d exposure_rotation=map_rotation*exposure.toRotationMatrix();
      const auto observation=[&](double yaw_delta,const Eigen::Vector3d& velocity)->Eigen::Vector2d {
        const Eigen::Matrix3d r=Eigen::AngleAxisd(yaw_delta,Eigen::Vector3d::UnitZ()).toRotationMatrix()*exposure_rotation;
        return (r.transpose()*velocity).head<2>();
      };
      constexpr double epsilon=1e-6;
      Eigen::Matrix<double,2,7> jacobian=Eigen::Matrix<double,2,7>::Zero();
      jacobian.col(3)=(observation(epsilon,before.velocity_enu_mps)-observation(-epsilon,before.velocity_enu_mps))/(2*epsilon);
      for(int component=0;component<3;++component) {
        Eigen::Vector3d delta=Eigen::Vector3d::Zero();delta(component)=epsilon;
        jacobian.col(4+component)=(observation(0,before.velocity_enu_mps+delta)-observation(0,before.velocity_enu_mps-delta))/(2*epsilon);
      }
      const Eigen::Vector2d residual(.03,-.02);
      const Eigen::Matrix2d noise=Eigen::Matrix2d::Identity()*.0001;
      const Eigen::Matrix<double,7,2> gain=before.covariance*jacobian.transpose()*
          (jacobian*before.covariance*jacobian.transpose()+noise).inverse();
      const Eigen::Matrix<double,7,1> correction=gain*residual;
      const Eigen::Matrix<double,7,7> a=Eigen::Matrix<double,7,7>::Identity()-gain*jacobian;
      const Eigen::Matrix<double,7,7> covariance=a*before.covariance*a.transpose()+gain*noise*gain.transpose();
      assert(perturbed.fuseOpticalFlow({1110000,body.x()+residual.x(),body.y()+residual.y(),1,.0001}).accepted);
      const auto corrected=perturbed.estimate();
      assert((corrected.velocity_enu_mps-before.velocity_enu_mps-correction.tail<3>()).norm()<1e-8);
      assert(std::abs(wrapAngle(corrected.pose.yaw_rad-before.pose.yaw_rad)-correction(3))<1e-8);
      assert((corrected.covariance-covariance).norm()<1e-8);
    }
  }
}

void flowHistoryCoverage() {
  using namespace companion;
  for (bool before_history : {false,true}) {
    Estimator estimator(config(33));
    ImuSample sample;sample.attitude_valid=true;
    sample.sim_time_us=before_history?1100000:1000000;
    estimator.predict(sample);
    sample.sim_time_us=before_history?1200000:1100001;
    estimator.predict(sample);
    const auto before=estimator.estimate();
    const auto rejected=estimator.fuseOpticalFlow({1050000,1,0,1,.0001});
    assert(!rejected.accepted&&rejected.stale&&rejected.reason=="flow_attitude_history_missing");
    assert((estimator.estimate().velocity_enu_mps-before.velocity_enu_mps).norm()==0);
    assert((estimator.estimate().covariance-before.covariance).norm()==0);
    assert(estimator.fuseOpticalFlow({sample.sim_time_us,0,0,1,.0001}).accepted);
    assert(estimator.fuseOpticalFlow({sample.sim_time_us+1000,0,0,1,.0001}).accepted);
  }
}
}

int main() {
  using namespace companion;
  EstimatorConfig flow_config=config(6);
  Estimator flow(flow_config);
  assert(flow.fuseOpticalFlow({100000, 1.0, 0.0, 0.95, 0.0004}).accepted);
  assert(std::abs(flow.estimate().velocity_enu_mps.z()) < 1e-9);
  flow.advanceTo(700001);
  assert(!flow.estimate().flow_valid);
  assert(flow.fuseOpticalFlow({800000, 0.0, 0.0, 0.25, 0.0004}).gated);
  Estimator continuous(config(20));
  for(uint64_t stamp=1000000;stamp<=11000000;stamp+=20000){
    continuous.fuseHeightAssist({stamp,1.0,"SIM_HEIGHT_ASSIST"});
    assert(continuous.fuseOpticalFlow({stamp,1,0,.95,.0004}).accepted);
  }
  assert(continuous.estimate().flow_valid&&continuous.estimate().xy_valid);
  assert(std::abs(continuous.estimate().pose.x_m-10)<.05);
  assert(!continuous.estimate().xy_structural_valid);
  Estimator vertical(config(21));
  vertical.fuseHeightAssist({1000000,1,"SIM_HEIGHT_ASSIST"});
  vertical.fuseHeightAssist({1020000,1.02,"SIM_HEIGHT_ASSIST"});
  const double vz=vertical.estimate().velocity_enu_mps.z();
  vertical.fuseOpticalFlow({1020000,0,0,.95,.0004});
  assert(std::abs(vertical.estimate().velocity_enu_mps.z()-vz)<1e-9);

  auto parsed_flow=parseOpticalFlowDatagram(R"({"schema":1,"kind":"optical_flow","vehicle":6,"sim_time_us":1,"vx_body_mps":1,"vy_body_mps":2,"quality":0.95,"variance_m2s2":0.0004,"source":"SIM_FLOW_MODULE"})",6);
  assert(parsed_flow && parsed_flow->quality==0.95);
  assert(parseOpticalFlowDatagram(R"({"schema":1,"kind":"optical_flow","vehicle":6,"sim_time_us":1,"vx_body_mps":1,"vy_body_mps":2,"quality":0.95,"variance_m2s2":0.0004,"source":"MODULE"})",6));
  assert(!parseOpticalFlowDatagram(R"({"schema":1,"kind":"optical_flow","vehicle":6,"sim_time_us":-1,"vx_body_mps":1,"vy_body_mps":2,"quality":0.95,"variance_m2s2":0.0004})",6));

  partialTerrainFrameKeepsStructuralValidity();
  lowRankTofCandidateConfirmation();
  sparseRankThreeCandidateNeedsConfirmation();
  sparseRankThreeConfirmsWhileMovingAndTurning();
  sparseConfirmationUsesContributingFrameTime();
  flowYawLinearization();
  delayedFlowUsesExposureAttitude();
  delayedFlowArbitraryRotation();
  flowHistoryCoverage();
  return 0;
}

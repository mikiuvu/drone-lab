/**
 * @file peer_height_system.cc
 * @brief 根据 Gazebo 物理状态生成高度和光流速度观测。
 */
#include "drone_sim/peer_height_system.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>

namespace
{
// 可选 SDF 元素缺失时保留默认值；存在时由 SDF 完成类型转换。
template<typename T>
T GetOr(const std::shared_ptr<const sdf::Element> &_sdf,
        const std::string &_name, const T &_fallback)
{
  if (!_sdf || !_sdf->HasElement(_name))
    return _fallback;
  return _sdf->Get<T>(_name);
}

}  // namespace

namespace drone_sim
{

PeerHeightSystem::PeerHeightSystem()
  : random_(seed_)
{
}

PeerHeightSystem::~PeerHeightSystem()
{
  if (socketFd_ >= 0)
    ::close(socketFd_);
}

/**
 * @brief 读取世界插件参数并创建观测发送套接字。
 * @param _sdf 插件配置；缺失字段使用默认值。
 * @note 速度为 m/s，发布周期为 us；光流非法参数可抛异常，
 *       其他已检查的配置失败记录错误后返回。
 */
void PeerHeightSystem::Configure(
    const gz::sim::Entity &,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &,
    gz::sim::EventManager &)
{
  destinationHost_ = GetOr<std::string>(_sdf, "destination_host", destinationHost_);
  portBase_ = GetOr<int>(_sdf, "port_base", portBase_);
  const auto publishHz = GetOr<double>(_sdf, "publish_hz", 50.0);
  const int vehicleCount=GetOr<int>(_sdf,"vehicle_count",4);
  if (!std::isfinite(publishHz) || publishHz <= 0.0 || publishHz > 1000.0 ||
      vehicleCount<1||portBase_ < 1 || portBase_+vehicleCount > 65536)
  {
    std::cerr << "peer_height_system: invalid publish_hz or port_base\n";
    return;
  }
  vehicles_.resize(vehicleCount);
  flowEnabled_=GetOr<bool>(_sdf,"flow_enabled",true);
  flowNoiseStdMps_=GetOr<double>(_sdf,"flow_noise_std_mps",.015);
  flowScaleError_=GetOr<double>(_sdf,"flow_scale_error",.005);
  flowDropProbability_=GetOr<double>(_sdf,"flow_drop_probability",.01);
  if(!std::isfinite(flowNoiseStdMps_)||flowNoiseStdMps_<0||!std::isfinite(flowScaleError_)||!std::isfinite(flowDropProbability_)||flowDropProbability_<0||flowDropProbability_>1)throw std::invalid_argument("invalid optical flow parameters");
  publishPeriodUs_ = publishHz > 0.0
      ? static_cast<int64_t>(std::llround(1.0e6 / publishHz)) : 20000;
  seed_ = GetOr<uint64_t>(_sdf, "seed", seed_);
  random_.seed(seed_);

  for (size_t i = 0; i < vehicles_.size(); ++i)
  {
    const auto index = std::to_string(i);
    vehicles_[i].modelName = GetOr<std::string>(
        _sdf, "vehicle_" + index + "_model", "micro_" + index);
  }

  socketFd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (socketFd_ < 0)
  {
    std::perror("peer_height_system: socket");
    return;
  }

  sockaddr_in destination{};
  destination.sin_family = AF_INET;
  if (::inet_pton(AF_INET, destinationHost_.c_str(), &destination.sin_addr) != 1)
  {
    std::cerr << "peer_height_system: destination_host must be an IPv4 address: "
              << destinationHost_ << '\n';
    ::close(socketFd_);
    socketFd_ = -1;
    return;
  }

  std::cerr << "peer_height_system: UDP observations to " << destinationHost_
            << ':' << portBase_ << ".." << portBase_ + vehicles_.size()-1
            << ", height assist at " << publishHz << " Hz\n";
}

/**
 * @brief 按模型名重新查找实体，未找到的车辆保持空实体编号。
 * @param _ecm 当前仿真实体组件视图。
 * @note 每次发布重新查询，以适应模型延后加入或移除。
 */
void PeerHeightSystem::RefreshEntities(
    const gz::sim::EntityComponentManager &_ecm)
{
  for (auto &vehicle : vehicles_)
    vehicle.modelEntity = gz::sim::kNullEntity;
  _ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
      [this](const gz::sim::Entity &_entity,
             const gz::sim::components::Model *,
             const gz::sim::components::Name *_name)
      {
        if (!_name)
          return true;
        for (auto &vehicle : vehicles_)
        {
          if (_name->Data() == vehicle.modelName)
            vehicle.modelEntity = _entity;
        }
        return true;
      });
}

/**
 * @brief 把物理更新的仿真时间转换为微秒。
 * @param _info Gazebo 更新信息。
 * @return 仿真时间，单位 us，不使用本机墙钟。
 */
int64_t PeerHeightSystem::SimTimeUs(const gz::sim::UpdateInfo &_info)
{
  return std::chrono::duration_cast<std::chrono::microseconds>(
      _info.simTime).count();
}

/**
 * @brief 向 portBase + vehicle 发送一条完整 JSON 观测。
 * @param _vehicle 配置中有效的车辆编号。
 * @param _json 单个数据报的内容。
 * @return 套接字有效且全部字节被 sendto 接受时为 true。
 */
bool PeerHeightSystem::Send(int _vehicle, const std::string &_json) const
{
  if (socketFd_ < 0 || _vehicle < 0 || static_cast<size_t>(_vehicle) >= vehicles_.size())
    return false;

  sockaddr_in destination{};
  destination.sin_family = AF_INET;
  destination.sin_port = htons(static_cast<uint16_t>(portBase_ + _vehicle));
  if (::inet_pton(AF_INET, destinationHost_.c_str(), &destination.sin_addr) != 1)
    return false;

  const auto result = ::sendto(socketFd_, _json.data(), _json.size(), 0,
      reinterpret_cast<const sockaddr *>(&destination), sizeof(destination));
  return result == static_cast<ssize_t>(_json.size());
}

/**
 * @brief 将当前物理位姿和相邻时刻差分转换为高度与光流速度观测。
 * @param _info 当前更新信息；暂停时不发送。
 * @param _ecm 用于读取模型世界位姿的组件视图。
 * @note 世界坐标为 ENU，机体速度使用 FLU；无有效位姿的车辆跳过。
 */
void PeerHeightSystem::Publish(
    const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager &_ecm)
{
  RefreshEntities(_ecm);
  const auto simUs = SimTimeUs(_info);
  if (_info.paused)
    return;
  if (lastPublishSimUs_ >= 0 && simUs < lastPublishSimUs_)
    random_.seed(seed_);
  std::vector<gz::math::Pose3d> poses(vehicles_.size());
  std::vector<bool> poseValid(vehicles_.size(),false);

  for (size_t i = 0; i < vehicles_.size(); ++i)
  {
    if (vehicles_[i].modelEntity == gz::sim::kNullEntity)
      continue;
    poses[i] = gz::sim::worldPose(vehicles_[i].modelEntity, _ecm);
    poseValid[i] = std::isfinite(poses[i].Pos().X()) &&
                   std::isfinite(poses[i].Pos().Y()) &&
                   std::isfinite(poses[i].Pos().Z());
  }

  std::normal_distribution<double> flowNoise(0,flowNoiseStdMps_);
  std::bernoulli_distribution flowDrop(flowDropProbability_);

  for (size_t i = 0; i < vehicles_.size(); ++i)
  {
    if (!poseValid[i])
      continue;

    // 1. 高度观测直接取世界 ENU 的 z（m），以 SIM_HEIGHT_ASSIST 标记其来源。
    {
      std::ostringstream height;
      height << std::setprecision(9)
             << "{\"schema\":1,\"kind\":\"height_assist\","
             << "\"vehicle\":" << i << ",\"sim_time_us\":" << simUs
             << ",\"z_world_m\":" << poses[i].Pos().Z()
             << ",\"source\":\"SIM_HEIGHT_ASSIST\"}\n";
      Send(i, height.str());
    }

    // 2. 世界位移除以仿真间隔得到速度，再用当前姿态逆旋转到机体 FLU。
    // 间隔须小于 0.25 s；倾角超过 0.65 rad 或随机丢帧时质量置零，速度单位 m/s。
    auto&vehicle=vehicles_[i];
    if(flowEnabled_&&vehicle.previousTimeUs>=0&&simUs>vehicle.previousTimeUs){
      const double dt=(simUs-vehicle.previousTimeUs)*1e-6;
      if(dt<.25){
        const auto velocity=poses[i].Rot().Inverse().RotateVector((poses[i].Pos()-vehicle.previousPosition)/dt);
        const bool valid=!flowDrop(random_)&&std::abs(poses[i].Rot().Roll())<.65&&std::abs(poses[i].Rot().Pitch())<.65;
        std::ostringstream flow;
        flow<<std::setprecision(9)<<"{\"schema\":1,\"kind\":\"optical_flow\",\"vehicle\":"<<i<<",\"sim_time_us\":"<<simUs
            <<",\"vx_body_mps\":"<<velocity.X()*(1+flowScaleError_)+flowNoise(random_)
            <<",\"vy_body_mps\":"<<velocity.Y()*(1+flowScaleError_)+flowNoise(random_)
            <<",\"quality\":"<<(valid?.95:0)<<",\"variance_m2s2\":"<<std::max(.0004,flowNoiseStdMps_*flowNoiseStdMps_)
            <<",\"source\":\"SIM_FLOW_MODULE\"}";
        Send(i,flow.str());
      }
    }
    vehicle.previousPosition=poses[i].Pos();vehicle.previousTimeUs=simUs;
  }
}

/**
 * @brief 在物理更新后按仿真周期触发观测发布。
 * @param _info 仿真时刻与暂停状态。
 * @param _ecm 只读实体组件视图。
 * @note 时间倒退会绕过周期等待；不补发未执行的历史周期。
 */
void PeerHeightSystem::PostUpdate(
    const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager &_ecm)
{
  if (socketFd_ < 0)
    return;
  const auto simUs = SimTimeUs(_info);
  if (lastPublishSimUs_ >= 0 && simUs >= lastPublishSimUs_ &&
      simUs - lastPublishSimUs_ < publishPeriodUs_)
    return;
  lastPublishSimUs_ = simUs;
  Publish(_info, _ecm);
}

}  // namespace drone_sim

GZ_ADD_PLUGIN(drone_sim::PeerHeightSystem,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(drone_sim::PeerHeightSystem, "drone_sim::PeerHeightSystem")

#pragma once

#include <chrono>
#include <cstddef>
#include <utility>

namespace companion {

/**
 * @brief 限制单线程入站轮询的 wall 时间，同时保留每通道至少一次取包机会。
 *
 * poll 只在两个完整 datagram 之间检查 deadline。即使 deadline 已过，每个通道的第一次
 * receive 仍会执行，避免共享预算让排在后面的通道永久得不到处理。达到 cap 或遇到空包时
 * 也立即停止。余包留在调用方的 socket 队列中，本类不缓存或重排数据。
 */
class IngressBudget {
 public:
  using Clock=std::chrono::steady_clock;

  explicit IngressBudget(Clock::time_point deadline):deadline_(deadline){}

  template<typename Now,typename Receive,typename Consume>
  std::size_t poll(std::size_t cap,Now now,Receive&& receive,Consume&& consume) const {
    std::size_t processed=0;
    while(processed<cap){
      if(processed!=0&&now()>=deadline_)break;
      auto packet=receive();
      if(packet.empty())break;
      consume(std::move(packet));
      ++processed;
    }
    return processed;
  }

  Clock::time_point deadline() const noexcept{return deadline_;}

 private:
  Clock::time_point deadline_;
};

}  // namespace companion

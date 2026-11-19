#include "companion/ingress_budget.hpp"

#include <cassert>
#include <chrono>
#include <cstddef>
#include <deque>
#include <string>
#include <vector>

namespace {

using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;

std::vector<std::string> packets(std::size_t count,const std::string& prefix){
  std::vector<std::string> result;
  for(std::size_t i=0;i<count;++i)result.push_back(prefix+std::to_string(i));
  return result;
}

}  // namespace

int main(){
  {
    std::deque<std::string> source;
    std::vector<std::string> consumed;
    auto now=Clock::time_point{};
    const companion::IngressBudget budget(now+25ms);
    const auto receive=[&](){
      if(source.empty())return std::string{};
      auto packet=std::move(source.front());
      source.pop_front();
      return packet;
    };
    const auto consume=[&](std::string packet){
      consumed.push_back(std::move(packet));
      now+=10ms;
    };

    assert(budget.poll(256,[]{return Clock::time_point{};},receive,consume)==0);
    assert(consumed.empty());
    assert(source.empty());
  }

  {
    // 旧策略只有 cap：40 包全部消费后已越过 25 ms 预算。
    std::deque<std::string> source;
    for(auto& packet:packets(40,"p"))source.push_back(std::move(packet));
    std::vector<std::string> consumed;
    auto now=Clock::time_point{};
    const auto receive=[&](){
      if(source.empty())return std::string{};
      auto packet=std::move(source.front());
      source.pop_front();
      return packet;
    };
    const auto consume=[&](std::string packet){
      consumed.push_back(std::move(packet));
      now+=10ms;
    };
    const companion::IngressBudget budget(now+25ms);
    assert(budget.poll(256,[&]{return now;},receive,consume)==3);
    assert((consumed==std::vector<std::string>{"p0","p1","p2"}));
    assert(source.size()==37);
    assert(source.front()=="p3");

    const companion::IngressBudget next(now+25ms);
    assert(next.poll(256,[&]{return now;},receive,consume)==3);
    assert((consumed==std::vector<std::string>{"p0","p1","p2","p3","p4","p5"}));
    assert(source.size()==34);
    assert(source.front()=="p6");
  }

  {
    std::deque<std::string> source;
    for(auto& packet:packets(40,"p"))source.push_back(std::move(packet));
    auto now=Clock::time_point{};
    const companion::IngressBudget budget(now+25ms);
    std::size_t processed=0;
    while(!source.empty()&&processed<256){
      source.pop_front();
      ++processed;
      now+=10ms;
    }
    assert(processed==40);
    assert(now>budget.deadline());
  }

  {
    std::deque<std::string> source{"a","b"};
    auto now=Clock::time_point{};
    const companion::IngressBudget budget(now+10ms);
    const auto receive=[&](){
      if(source.empty())return std::string{};
      auto packet=std::move(source.front());
      source.pop_front();
      return packet;
    };
    std::vector<std::string> consumed;
    const auto consume=[&](std::string packet){
      consumed.push_back(std::move(packet));
      now+=10ms;
    };
    assert(budget.poll(8,[&]{return now;},receive,consume)==1);
    assert((consumed==std::vector<std::string>{"a"}));
    assert(source.size()==1);
  }

  {
    std::deque<std::string> source{"a","b"};
    auto now=Clock::time_point{};
    const companion::IngressBudget budget(now);
    const auto receive=[&](){
      if(source.empty())return std::string{};
      auto packet=std::move(source.front());
      source.pop_front();
      return packet;
    };
    std::vector<std::string> consumed;
    const auto consume=[&](std::string packet){
      consumed.push_back(std::move(packet));
      now+=10ms;
    };
    assert(budget.poll(8,[&]{return now;},receive,consume)==1);
    assert((consumed==std::vector<std::string>{"a"}));
    assert(source.size()==1);
  }

  {
    std::deque<std::string> source{"slow","next"};
    auto now=Clock::time_point{};
    const companion::IngressBudget budget(now+25ms);
    const auto receive=[&](){
      if(source.empty())return std::string{};
      auto packet=std::move(source.front());
      source.pop_front();
      return packet;
    };
    assert(budget.poll(8,[&]{return now;},receive,[&](std::string){
      now+=100ms;
    })==1);
    assert(source.size()==1);
    assert(source.front()=="next");
  }

  {
    std::deque<std::string> source;
    for(auto& packet:packets(5,"p"))source.push_back(std::move(packet));
    auto now=Clock::time_point{};
    const companion::IngressBudget budget(now+1s);
    const auto receive=[&](){
      if(source.empty())return std::string{};
      auto packet=std::move(source.front());
      source.pop_front();
      return packet;
    };
    std::size_t count=0;
    assert(budget.poll(2,[&]{return now;},receive,[&](std::string){
      ++count;
    })==2);
    assert(count==2);
    assert(source.size()==3);
  }

  {
    std::deque<std::string> team{"t0","t1"},observation{"o0","o1","o2"};
    std::vector<std::string> consumed;
    auto now=Clock::time_point{};
    const companion::IngressBudget budget(now+15ms);
    const auto consume=[&](std::string packet){
      consumed.push_back(std::move(packet));
      now+=10ms;
    };
    const auto receive_team=[&](){
      if(team.empty())return std::string{};
      auto packet=std::move(team.front());
      team.pop_front();
      return packet;
    };
    const auto receive_observation=[&](){
      if(observation.empty())return std::string{};
      auto packet=std::move(observation.front());
      observation.pop_front();
      return packet;
    };
    assert(budget.poll(32,[&]{return now;},receive_team,consume)==2);
    assert(budget.poll(256,[&]{return now;},receive_observation,consume)==1);
    assert((consumed==std::vector<std::string>{"t0","t1","o0"}));

    const companion::IngressBudget next(now+25ms);
    assert(next.poll(32,[&]{return now;},receive_team,consume)==0);
    assert(next.poll(256,[&]{return now;},receive_observation,consume)==2);
    assert((consumed==std::vector<std::string>{"t0","t1","o0","o1","o2"}));
    assert(team.empty());
    assert(observation.empty());
  }
}

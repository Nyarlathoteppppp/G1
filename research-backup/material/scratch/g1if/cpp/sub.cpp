// C++ official SDK (CycloneDDS 0.10.2 prebuilt): subscribe rt/lowstate
#include <atomic>
#include <iostream>
#include <thread>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
using namespace unitree::robot; using LS = unitree_hg::msg::dds_::LowState_;
int main(int argc, char** argv) {
  ChannelFactory::Instance()->Init(std::stoi(argv[2]), argv[1]); std::atomic<int> n{0}; std::atomic<uint32_t> tick{0};
  ChannelSubscriber<LS> s("rt/lowstate"); s.InitChannel([&](const void* m) { ++n; tick = static_cast<const LS*>(m)->tick(); }, 1);
  std::this_thread::sleep_for(std::chrono::seconds(std::stoi(argv[3])));
  std::cout << "C++ sub received " << n.load() << " last tick " << tick.load() << std::endl; return 0;
}

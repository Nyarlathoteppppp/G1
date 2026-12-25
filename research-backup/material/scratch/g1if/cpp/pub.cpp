#include <iostream>
#include <thread>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
using namespace unitree::robot; using LS = unitree_hg::msg::dds_::LowState_;
int main(int argc, char** argv) {
  ChannelFactory::Instance()->Init(std::stoi(argv[2]), argv[1]); ChannelPublisher<LS> p("rt/lowstate"); p.InitChannel(); LS m; int n = std::stoi(argv[3]) * 100;
  for (int i = 0; i < n; ++i) { auto t = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); m.tick((uint32_t)t); m.version()[0] = i % 60000; p.Write(m); std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
  std::cout << "C++ pub done " << n << std::endl; return 0;
}

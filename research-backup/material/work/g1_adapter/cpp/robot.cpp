// Interop check: official C++ SDK (CycloneDDS 0.10.2 prebuilt) as the robot side.
#include <iostream>
#include <thread>
#include <cstring>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/SportModeState_.hpp>
#include <unitree/idl/ros2/Imu_.hpp>
#include <unitree/idl/ros2/PointCloud2_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/server/server.hpp>
#include <unitree/robot/g1/loco/g1_loco_api.hpp>
using namespace unitree::robot;
class Sport : public Server { public: Sport() : Server("sport") {} int n = 0; std::string last;
  void Init() override { SetApiVersion("1.0.0.0"); UT_ROBOT_SERVER_REG_API_HANDLER_NO_LEASE(7105, &Sport::Vel); }
  int32_t Vel(const std::string& p, std::string& d) { ++n; last = p; return 0; } };
int main(int argc, char** argv) {
  ChannelFactory::Instance()->Init(std::stoi(argv[1]), "lo"); double sec = std::stod(argv[2]);
  ChannelPublisher<unitree_hg::msg::dds_::LowState_> pl("rt/lf/lowstate"); ChannelPublisher<unitree_hg::msg::dds_::SportModeState_> ps("rt/sportmodestate");
  ChannelPublisher<sensor_msgs::msg::dds_::Imu_> pi("rt/utlidar/imu_livox_mid360"); ChannelPublisher<sensor_msgs::msg::dds_::PointCloud2_> pc("rt/utlidar/cloud_livox_mid360");
  pl.InitChannel(); ps.InitChannel(); pi.InitChannel(); pc.InitChannel(); Sport s; s.Init(); s.Start(false);
  auto t0 = std::chrono::steady_clock::now(); int N = sec * 200;
  sensor_msgs::msg::dds_::PointCloud2_ c; c.header().frame_id("livox_frame"); c.height(1); c.width(20000); c.point_step(22); c.row_step(440000); c.is_dense(true);
  const char* nm[] = {"x","y","z","intensity","ring","time"}; int of[] = {0,4,8,12,16,18}, ty[] = {7,7,7,7,4,7};
  for (int k = 0; k < 6; ++k) { sensor_msgs::msg::dds_::PointField_ f; f.name(nm[k]); f.offset(of[k]); f.datatype(ty[k]); f.count(1); c.fields().push_back(f); }
  c.data().resize(440000); for (int k = 0; k < 20000; ++k) { float v[4] = {2.f, 0.5f, -1.f, 9.f}; float t = k * 5000.f; std::memcpy(&c.data()[k*22], v, 16); std::memcpy(&c.data()[k*22+18], &t, 4); }
  for (int i = 0; i < N; ++i) {
    double t = 1000.0 + i * 0.005; auto set = [](auto& h, double t) { h.stamp().sec((int)t); h.stamp().nanosec((uint32_t)((t - (int)t) * 1e9)); };
    sensor_msgs::msg::dds_::Imu_ m; set(m.header(), t); m.header().frame_id("livox_frame"); m.linear_acceleration().z(-1.0); m.angular_velocity().z(0.25); pi.Write(m);
    if (i % 4 == 0) { unitree_hg::msg::dds_::LowState_ l; l.tick(i * 5 + 1); l.mode_machine(5); l.imu_state().quaternion()[0] = 1.f; l.motor_state()[28].q(0.5f); l.wireless_remote()[0] = 0x55; pl.Write(l);
      ps.Write(unitree_hg::msg::dds_::SportModeState_(501, 0, 0, 0.f)); }
    if (i % 20 == 19) { set(c.header(), t - 0.1); pc.Write(c); }
    std::this_thread::sleep_until(t0 + std::chrono::milliseconds(5 * (i + 1)));
  }
  std::cout << "C++ robot: velocity requests " << s.n << " last " << s.last << std::endl; std::_Exit(0);
}

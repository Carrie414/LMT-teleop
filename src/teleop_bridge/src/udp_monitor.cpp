// udp_monitor.cpp —— 把从端的监视包（MonitorPacket）转成 ROS 2 话题
//
//   mock_follower / follower_panda --UDP:50003--> /teleop/ee_pose、/teleop/ee_twist、/teleop/ee_wrench、/joint_states
//                                             --> /teleop/press（从端启用逐级加力时；字段顺序见 tactile_explorer/protocol.py）
//
// 只读，不参与控制。用 Gazebo 时不需要它（控制器和桥接节点已经发布同名话题）。
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "teleop_common/press_assist.hpp"
#include "teleop_common/protocol.hpp"
#include "teleop_common/udp.hpp"

namespace teleop {

class UdpMonitor : public rclcpp::Node {
 public:
  UdpMonitor() : Node("udp_monitor") {
    const int port = declare_parameter<int>("monitor_port", 50003);
    frame_ = declare_parameter<std::string>("base_frame", "base");
    const auto prefix = declare_parameter<std::string>("joint_prefix", "panda_joint");
    for (int i = 1; i <= 7; ++i) joint_names_.push_back(prefix + std::to_string(i));
    auto qos = rclcpp::SensorDataQoS().keep_last(10);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/teleop/ee_pose", qos);
    twist_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/teleop/ee_twist", qos);
    wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>("/teleop/ee_wrench", qos);
    press_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/teleop/press", qos);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    rx_ = std::make_unique<UdpEndpoint>("0.0.0.0", static_cast<uint16_t>(port), "", 0);
    RCLCPP_INFO(get_logger(), "在端口 %d 等待从端的监视包", port);
    running_ = true;
    thread_ = std::thread([this] { loop(); });
    timer_ = create_wall_timer(std::chrono::seconds(5), [this] {
      if (count_.exchange(0) == 0) RCLCPP_WARN(get_logger(), "最近 5 s 没有收到监视包，检查从端的 monitor_ip");
    });
  }
  ~UdpMonitor() override {
    running_ = false;
    if (thread_.joinable()) thread_.join();
  }

 private:
  void loop() {
    char buf[512];
    uint32_t last_seq = 0;
    while (running_ && rclcpp::ok()) {
      const int n = rx_->receive(buf, sizeof(buf), 100);
      MonitorPacket p;
      if (n <= 0 || !parsePacket(buf, static_cast<size_t>(n), PacketType::Monitor, p)) continue;
      // 小幅倒退 = 乱序旧包，丢弃；大幅倒退 = 从端重启，接受
      if (p.h.seq <= last_seq && last_seq - p.h.seq < 100) continue;
      last_seq = p.h.seq;
      ++count_;
      std_msgs::msg::Header h;
      h.stamp = now();
      h.frame_id = frame_;
      geometry_msgs::msg::PoseStamped pose;
      pose.header = h;
      pose.pose.position.x = p.p_actual[0]; pose.pose.position.y = p.p_actual[1]; pose.pose.position.z = p.p_actual[2];
      pose.pose.orientation.x = p.q_actual[0]; pose.pose.orientation.y = p.q_actual[1];
      pose.pose.orientation.z = p.q_actual[2]; pose.pose.orientation.w = p.q_actual[3];
      // 先发力再发位姿：探索节点以位姿为节拍，处理时用的是同一包里的力
      if (p.status & kStatusForceValid) {
        geometry_msgs::msg::WrenchStamped w;
        w.header = h;
        w.wrench.force.x = p.f_ext[0]; w.wrench.force.y = p.f_ext[1]; w.wrench.force.z = p.f_ext[2];
        wrench_pub_->publish(w);
      }
      // 机械臂碰撞保护或急停的通知：没有启用逐级加力时也要转发
      if (p.press_id > 0 || p.press_stop == static_cast<uint8_t>(PressStop::RobotStop)) {
        std_msgs::msg::Float64MultiArray m;
        m.data = {double(p.press_id), double(p.press_done_id), double(p.press_state), double(p.press_stop),
                  double(p.press_levels), double(p.press_bounces), p.press_target, p.press_force, p.press_depth,
                  p.press_peak, p.press_end_force, p.press_end_depth};
        for (float v : p.press_level_force) m.data.push_back(v);
        for (float v : p.press_level_depth) m.data.push_back(v);
        press_pub_->publish(m);
      }
      pose_pub_->publish(pose);
      geometry_msgs::msg::TwistStamped t;
      t.header = h;
      t.twist.linear.x = p.v_actual[0]; t.twist.linear.y = p.v_actual[1]; t.twist.linear.z = p.v_actual[2];
      twist_pub_->publish(t);
      if (p.joints_valid) {
        sensor_msgs::msg::JointState j;
        j.header = h;
        j.name = joint_names_;
        j.position.assign(p.joints, p.joints + 7);
        joint_pub_->publish(j);
      }
    }
  }

  std::string frame_;
  std::vector<std::string> joint_names_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr press_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<UdpEndpoint> rx_;
  std::thread thread_;
  std::atomic<bool> running_{false};
  std::atomic<uint64_t> count_{0};
};

}  // namespace teleop

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<teleop::UdpMonitor>());
  } catch (const std::exception& e) {
    fprintf(stderr, "[udp_monitor] %s\n", e.what());
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

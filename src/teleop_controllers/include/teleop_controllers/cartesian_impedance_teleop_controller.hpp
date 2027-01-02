// 笛卡尔阻抗遥操作控制器（ros2_control 插件，1 kHz）
//
//   τ = Jᵀ( -K·e - D·ẋ ) + τ_null + C(q, q̇)q̇        （重力由 Franka / Gazebo 插件补偿）
//   e = [p - p_d ; 姿态误差]，ẋ = J·q̇
//   τ_null = (I - Jᵀ J^T#)( k_ns (q_ns - q) - 2√k_ns q̇ )   保持肘部姿态
//
// 目标来自 /teleop/target_pose（RealtimeBuffer 传入控制循环），处理顺序：
//   工作空间盒裁剪 -> 每周期变化量限速（位置 + 姿态 slerp）-> 阻抗控制
// 设置了 assist_config 时，目标在裁剪之后先经过逐级加力（press_assist.hpp，与真机、模拟板同一份代码）：
//   需要桥接节点的 /teleop/operator（离合和主端状态）和 /teleop/ee_wrench（环境作用在末端上的力），
//   并发布 /teleop/press。两者中断时在本地停止加载并卸载。没有设置时行为不变。
// 力矩输出再做每周期变化率限制（同官方示例）。
// 发布 /teleop/ee_pose、/teleop/ee_twist 给桥接节点打包回传。
#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <controller_interface/controller_interface.hpp>
#include <franka_semantic_components/franka_robot_model.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "teleop_common/bounded_noise.hpp"
#include "teleop_common/press_assist.hpp"

namespace teleop_controllers {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class CartesianImpedanceTeleopController : public controller_interface::ControllerInterface {
 public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

 private:
  static constexpr int kNumJoints = 7;
  static constexpr int kMaxWriteFailures = 10;  // 力矩连续写入失败的周期上限（1 kHz 下 10 ms），只用于仿真
  using Vector7d = Eigen::Matrix<double, 7, 1>;

  bool readJointState(Vector7d& q, Vector7d& dq) const;
  void processNewTarget(const geometry_msgs::msg::PoseStamped& msg);
  Eigen::Vector3d assistTarget(const Eigen::Vector3d& position, double dt);
  Vector7d saturateTorqueRate(const Vector7d& tau_d, const Vector7d& tau_prev) const;
  bool writeTorques(const Vector7d& tau_d);

  // 参数
  std::string arm_id_;
  std::string target_topic_, ee_pose_topic_, ee_twist_topic_;
  double k_trans_ = 300.0, k_rot_ = 10.0, d_trans_ = 50.0, d_rot_ = 1.0;
  double k_null_ = 0.5;
  double delta_tau_max_ = 1.0;
  double max_lin_vel_ = 0.5, max_ang_vel_ = 1.0;
  bool follow_orientation_ = true;
  int publish_decimation_ = 1;
  Eigen::Vector3d ws_min_{0.25, -0.40, 0.05}, ws_max_{0.75, 0.40, 0.80};

  Eigen::Matrix<double, 6, 6> K_, D_;

  // 接口
  std::unique_ptr<franka_semantic_components::FrankaRobotModel> robot_model_;
  const std::string k_robot_model_interface_name_{"robot_model"};
  const std::string k_robot_state_interface_name_{"robot_state"};
  std::array<int, kNumJoints> pos_idx_{}, vel_idx_{};

  // 目标
  realtime_tools::RealtimeBuffer<std::shared_ptr<geometry_msgs::msg::PoseStamped>> target_buffer_;
  std::shared_ptr<geometry_msgs::msg::PoseStamped> last_msg_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_sub_;
  Eigen::Vector3d goal_position_;          // 裁剪后的目标
  Eigen::Quaterniond goal_orientation_;
  Eigen::Vector3d position_d_;             // 限速后真正用于控制的目标
  Eigen::Quaterniond orientation_d_;
  Eigen::Quaterniond initial_orientation_;
  Vector7d q_d_nullspace_;
  Vector7d tau_prev_;                      // 每个关节实际写入的上一个力矩
  int write_fail_streak_ = 0;              // 连续有关节写入失败的周期数

  // 逐级加力（assist_config 为空时不启用）
  std::string assist_config_;
  teleop::PressAssistParams assist_params_;
  std::unique_ptr<teleop::PressAssist> assist_;
  std::unique_ptr<teleop::BoundedNoise> noise_;   // 仿真用的测量噪声，只加在逐级加力读到的力和高度上
  double noise_n_ = 0.0, noise_m_ = 0.0;
  using OperatorMsg = std_msgs::msg::Float64MultiArray;
  using WrenchMsg = geometry_msgs::msg::WrenchStamped;
  realtime_tools::RealtimeBuffer<std::shared_ptr<OperatorMsg>> operator_buffer_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<WrenchMsg>> wrench_buffer_;
  std::shared_ptr<OperatorMsg> last_operator_;
  std::shared_ptr<WrenchMsg> last_wrench_;
  double operator_age_ = 1e9, wrench_age_ = 1e9;   // 距离最近一条消息的时间 (s)，按控制周期累加
  rclcpp::Subscription<OperatorMsg>::SharedPtr operator_sub_;
  rclcpp::Subscription<WrenchMsg>::SharedPtr wrench_sub_;
  rclcpp::Publisher<OperatorMsg>::SharedPtr press_pub_raw_;
  std::unique_ptr<realtime_tools::RealtimePublisher<OperatorMsg>> press_pub_;

  // 发布
  std::unique_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>> pose_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistStamped>> twist_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_raw_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_raw_;
  uint64_t cycle_ = 0;
  uint64_t clip_count_ = 0, nan_count_ = 0, write_fail_count_ = 0;
};

}  // namespace teleop_controllers

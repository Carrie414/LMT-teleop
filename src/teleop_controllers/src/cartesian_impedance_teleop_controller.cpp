#include "teleop_controllers/cartesian_impedance_teleop_controller.hpp"

#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>

namespace teleop_controllers {

controller_interface::InterfaceConfiguration
CartesianImpedanceTeleopController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= kNumJoints; ++i) cfg.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/effort");
  return cfg;
}

controller_interface::InterfaceConfiguration
CartesianImpedanceTeleopController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  if (robot_model_) cfg.names = robot_model_->get_state_interface_names();
  for (int i = 1; i <= kNumJoints; ++i) cfg.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
  for (int i = 1; i <= kNumJoints; ++i) cfg.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
  return cfg;
}

CallbackReturn CartesianImpedanceTeleopController::on_init() {
  try {
    auto_declare<std::string>("arm_id", "fr3");
    auto_declare<std::string>("target_topic", "/teleop/target_pose");
    auto_declare<std::string>("ee_pose_topic", "/teleop/ee_pose");
    auto_declare<std::string>("ee_twist_topic", "/teleop/ee_twist");
    // 默认值 = Gazebo 实测稳定的一组（见 config/teleop_controllers.yaml）
    auto_declare<double>("translational_stiffness", 300.0);   // N/m
    auto_declare<double>("rotational_stiffness", 10.0);       // N·m/rad
    auto_declare<double>("translational_damping", 50.0);      // N·s/m；<0：2√K
    auto_declare<double>("rotational_damping", 1.0);
    auto_declare<double>("nullspace_stiffness", 0.5);
    auto_declare<double>("delta_tau_max", 1.0);               // N·m / 周期
    auto_declare<double>("max_linear_velocity", 0.5);         // m/s 目标限速
    auto_declare<double>("max_angular_velocity", 1.0);        // rad/s
    auto_declare<bool>("follow_target_orientation", true);    // false：保持激活时的姿态
    auto_declare<int>("publish_decimation", 1);               // 每 N 个周期发布一次末端状态
    auto_declare<std::string>("assist_config", "");          // key = value 文件，空 = 不用逐级加力
    auto_declare<std::vector<double>>("workspace_min", {0.25, -0.40, 0.05});
    auto_declare<std::vector<double>>("workspace_max", {0.75, 0.40, 0.80});
  } catch (const std::exception& e) {
    fprintf(stderr, "初始化时出现异常：%s\n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartesianImpedanceTeleopController::on_configure(const rclcpp_lifecycle::State&) {
  auto node = get_node();
  arm_id_ = node->get_parameter("arm_id").as_string();
  target_topic_ = node->get_parameter("target_topic").as_string();
  ee_pose_topic_ = node->get_parameter("ee_pose_topic").as_string();
  ee_twist_topic_ = node->get_parameter("ee_twist_topic").as_string();
  k_trans_ = node->get_parameter("translational_stiffness").as_double();
  k_rot_ = node->get_parameter("rotational_stiffness").as_double();
  d_trans_ = node->get_parameter("translational_damping").as_double();
  d_rot_ = node->get_parameter("rotational_damping").as_double();
  k_null_ = node->get_parameter("nullspace_stiffness").as_double();
  delta_tau_max_ = node->get_parameter("delta_tau_max").as_double();
  max_lin_vel_ = node->get_parameter("max_linear_velocity").as_double();
  max_ang_vel_ = node->get_parameter("max_angular_velocity").as_double();
  follow_orientation_ = node->get_parameter("follow_target_orientation").as_bool();
  publish_decimation_ = std::max<int64_t>(1, node->get_parameter("publish_decimation").as_int());
  auto wmin = node->get_parameter("workspace_min").as_double_array();
  auto wmax = node->get_parameter("workspace_max").as_double_array();
  if (wmin.size() != 3 || wmax.size() != 3) {
    RCLCPP_ERROR(node->get_logger(), "workspace_min / workspace_max 需要 3 个数");
    return CallbackReturn::ERROR;
  }
  ws_min_ = Eigen::Vector3d(wmin[0], wmin[1], wmin[2]);
  ws_max_ = Eigen::Vector3d(wmax[0], wmax[1], wmax[2]);
  if ((ws_min_.array() >= ws_max_.array()).any() || k_trans_ < 0 || k_rot_ < 0) {
    RCLCPP_ERROR(node->get_logger(), "工作空间盒无效，或刚度为负");
    return CallbackReturn::ERROR;
  }
  if (d_trans_ < 0) d_trans_ = 2.0 * std::sqrt(k_trans_);  // 方案：初始取临界阻尼 D = 2√K
  if (d_rot_ < 0) d_rot_ = 2.0 * std::sqrt(k_rot_);

  K_.setZero();
  D_.setZero();
  K_.topLeftCorner<3, 3>() = k_trans_ * Eigen::Matrix3d::Identity();
  K_.bottomRightCorner<3, 3>() = k_rot_ * Eigen::Matrix3d::Identity();
  D_.topLeftCorner<3, 3>() = d_trans_ * Eigen::Matrix3d::Identity();
  D_.bottomRightCorner<3, 3>() = d_rot_ * Eigen::Matrix3d::Identity();

  robot_model_ = std::make_unique<franka_semantic_components::FrankaRobotModel>(
      arm_id_ + "/" + k_robot_model_interface_name_, arm_id_ + "/" + k_robot_state_interface_name_);

  assist_config_ = node->get_parameter("assist_config").as_string();
  if (!assist_config_.empty()) {
    try {
      teleop::Config c;
      c.loadFile(assist_config_);
      if (!c.has("assist_surface_z")) throw std::runtime_error("缺少 assist_surface_z");
      assist_params_ = teleop::PressAssistParams::fromConfig(c, 0.0, true, max_lin_vel_);
      noise_n_ = c.getDouble("sim_noise_n", 0.0);
      noise_m_ = c.getDouble("sim_noise_mm", 0.0) * 1e-3;
      noise_ = std::make_unique<teleop::BoundedNoise>(static_cast<unsigned>(c.getInt("sim_seed", 1)),
                                                      c.getDouble("sim_noise_bound", 3.0));
    } catch (const std::exception& e) {
      RCLCPP_ERROR(node->get_logger(), "逐级加力配置 %s 无效：%s", assist_config_.c_str(), e.what());
      return CallbackReturn::ERROR;
    }
    operator_sub_ = node->create_subscription<OperatorMsg>(
        "/teleop/operator", rclcpp::QoS(1).reliable(),
        [this](std::shared_ptr<OperatorMsg> m) { if (m->data.size() == 3) operator_buffer_.writeFromNonRT(m); });
    wrench_sub_ = node->create_subscription<WrenchMsg>(
        "/teleop/ee_wrench", rclcpp::SensorDataQoS().keep_last(1),
        [this](std::shared_ptr<WrenchMsg> m) { wrench_buffer_.writeFromNonRT(m); });
    press_pub_raw_ = node->create_publisher<OperatorMsg>("/teleop/press", rclcpp::SensorDataQoS());
    press_pub_ = std::make_unique<realtime_tools::RealtimePublisher<OperatorMsg>>(press_pub_raw_);
    press_pub_->msg_.data.resize(teleop::kPressValues);
    RCLCPP_INFO(node->get_logger(), "逐级加力已启用：板面对应的末端高度 %.3f m，%s", assist_params_.surface_z, assist_config_.c_str());
  }

  target_sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      target_topic_, rclcpp::QoS(1).reliable(),
      [this](std::shared_ptr<geometry_msgs::msg::PoseStamped> msg) { target_buffer_.writeFromNonRT(msg); });

  pose_pub_raw_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(ee_pose_topic_, rclcpp::SensorDataQoS());
  twist_pub_raw_ = node->create_publisher<geometry_msgs::msg::TwistStamped>(ee_twist_topic_, rclcpp::SensorDataQoS());
  pose_pub_ = std::make_unique<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>>(pose_pub_raw_);
  twist_pub_ = std::make_unique<realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistStamped>>(twist_pub_raw_);

  RCLCPP_INFO(node->get_logger(),
              "配置完成：arm_id=%s K=(%.0f, %.0f) D=(%.1f, %.1f) k_null=%.1f vmax=%.2f m/s, 目标话题 %s",
              arm_id_.c_str(), k_trans_, k_rot_, d_trans_, d_rot_, k_null_, max_lin_vel_, target_topic_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartesianImpedanceTeleopController::on_activate(const rclcpp_lifecycle::State&) {
  auto node = get_node();
  robot_model_->assign_loaned_state_interfaces(state_interfaces_);

  // 按名字找关节状态接口，不依赖排列顺序
  pos_idx_.fill(-1);
  vel_idx_.fill(-1);
  for (size_t k = 0; k < state_interfaces_.size(); ++k) {
    const std::string name = state_interfaces_[k].get_name();
    for (int i = 0; i < kNumJoints; ++i) {
      const std::string j = arm_id_ + "_joint" + std::to_string(i + 1);
      if (name == j + "/position") pos_idx_[i] = static_cast<int>(k);
      if (name == j + "/velocity") vel_idx_[i] = static_cast<int>(k);
    }
  }
  for (int i = 0; i < kNumJoints; ++i) {
    if (pos_idx_[i] < 0 || vel_idx_[i] < 0) {
      RCLCPP_ERROR(node->get_logger(), "找不到关节 %d 的状态接口", i + 1);
      return CallbackReturn::ERROR;
    }
  }

  Vector7d q, dq;
  readJointState(q, dq);
  const std::array<double, 16> pose = robot_model_->getPoseMatrix(franka::Frame::kEndEffector);
  Eigen::Affine3d T(Eigen::Matrix4d::Map(pose.data()));

  // 激活位姿必须在工作空间盒内。否则第一个目标（哪怕 Leader 还处于松开状态、只是“保持”）
  // 会被裁剪进盒子，机械臂在没人操作时就被拉动。拒绝激活后 --strict 切换整体失败：controller_manager 会把初始控制器也停掉，
  // 本控制器回到 unconfigured。仿真里机械臂靠插件的重力补偿停在原地（已实测），要重新 launch。
  const Eigen::Vector3d p0 = T.translation();
  if (!p0.allFinite() || (p0.array() < ws_min_.array()).any() || (p0.array() > ws_max_.array()).any()) {
    RCLCPP_ERROR(node->get_logger(),
                 "拒绝激活 (refusing to activate)：末端 (%.3f %.3f %.3f) 在工作空间盒外 "
                 "[%.2f %.2f %.2f]..[%.2f %.2f %.2f]。请先把机械臂移到盒内（例如用 "
                 "initial_controller:=gravity_compensation_example_controller 让它停在 ready 位姿）。",
                 p0.x(), p0.y(), p0.z(), ws_min_.x(), ws_min_.y(), ws_min_.z(), ws_max_.x(), ws_max_.y(),
                 ws_max_.z());
    robot_model_->release_interfaces();
    return CallbackReturn::ERROR;
  }

  // 初始目标 = 当前末端位姿：激活瞬间不动
  position_d_ = goal_position_ = T.translation();
  orientation_d_ = goal_orientation_ = initial_orientation_ = Eigen::Quaterniond(T.rotation()).normalized();
  q_d_nullspace_ = q;
  tau_prev_.setZero();
  write_fail_streak_ = 0;
  // 清掉激活之前收到的旧目标
  target_buffer_.writeFromNonRT(nullptr);
  last_msg_.reset();
  cycle_ = 0;
  if (!assist_config_.empty()) {
    operator_buffer_.writeFromNonRT(nullptr);
    wrench_buffer_.writeFromNonRT(nullptr);
    last_operator_.reset();
    last_wrench_.reset();
    operator_age_ = wrench_age_ = 1e9;
    assist_ = std::make_unique<teleop::PressAssist>(assist_params_, teleop::Vec3(p0.x(), p0.y(), p0.z()));
  }

  RCLCPP_INFO(node->get_logger(), "已激活，位姿 p=(%.3f %.3f %.3f) q=(%.3f %.3f %.3f %.3f)", position_d_.x(),
              position_d_.y(), position_d_.z(), orientation_d_.x(), orientation_d_.y(), orientation_d_.z(),
              orientation_d_.w());
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartesianImpedanceTeleopController::on_deactivate(const rclcpp_lifecycle::State&) {
  robot_model_->release_interfaces();
  return CallbackReturn::SUCCESS;
}

bool CartesianImpedanceTeleopController::readJointState(Vector7d& q, Vector7d& dq) const {
  for (int i = 0; i < kNumJoints; ++i) {
    q(i) = state_interfaces_[pos_idx_[i]].get_value();
    dq(i) = state_interfaces_[vel_idx_[i]].get_value();
  }
  return q.allFinite() && dq.allFinite();
}

void CartesianImpedanceTeleopController::processNewTarget(const geometry_msgs::msg::PoseStamped& msg) {
  Eigen::Vector3d p(msg.pose.position.x, msg.pose.position.y, msg.pose.position.z);
  if (!p.allFinite()) return;
  Eigen::Vector3d clipped = p.cwiseMax(ws_min_).cwiseMin(ws_max_);  // 工作空间盒裁剪
  if ((clipped - p).norm() > 1e-9) ++clip_count_;
  goal_position_ = clipped;

  if (follow_orientation_) {
    Eigen::Quaterniond q(msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y,
                         msg.pose.orientation.z);
    if (q.coeffs().allFinite() && q.norm() > 1e-6) goal_orientation_ = q.normalized();
  } else {
    goal_orientation_ = initial_orientation_;
  }
}

// 逐级加力：输入手的目标和传感器读数，返回这一周期的末端目标。全部判断都在控制循环里完成
Eigen::Vector3d CartesianImpedanceTeleopController::assistTarget(const Eigen::Vector3d& position, double dt) {
  constexpr double kCommandTimeout = 0.1, kWrenchTimeout = 0.05;  // s，与 bridge.yaml 的看门狗一致
  const auto op = *operator_buffer_.readFromRT();
  const auto w = *wrench_buffer_.readFromRT();
  operator_age_ = op && op != last_operator_ ? 0.0 : operator_age_ + dt;
  wrench_age_ = w && w != last_wrench_ ? 0.0 : wrench_age_ + dt;
  last_operator_ = op;
  last_wrench_ = w;
  const bool fresh = op && operator_age_ <= kCommandTimeout;
  const bool force_ok = w && wrench_age_ <= kWrenchTimeout;
  // 噪声每个周期只在这里加一次；发布的位姿和外力话题仍是原始值
  const double fz = (w ? w->wrench.force.z : 0.0) + (*noise_)(noise_n_ + 1e-6);
  const teleop::Vec3 measured(position.x(), position.y(), position.z() + (*noise_)(noise_m_ + 1e-9));
  const teleop::Vec3 out = assist_->update(dt, teleop::Vec3(goal_position_.x(), goal_position_.y(), goal_position_.z()),
                                           op && op->data[1] > 0.5, fresh, force_ok, measured, fz, op && op->data[2] > 0.5);
  if (cycle_ % 5 == 0 && press_pub_->trylock()) {
    teleop::MonitorPacket m{};
    teleop::fillPress(m, assist_->report());
    const auto v = teleop::pressValues(m);
    std::copy(v.begin(), v.end(), press_pub_->msg_.data.begin());
    press_pub_->unlockAndPublish();
  }
  return Eigen::Vector3d(out.x, out.y, out.z).cwiseMax(ws_min_).cwiseMin(ws_max_);
}

CartesianImpedanceTeleopController::Vector7d CartesianImpedanceTeleopController::saturateTorqueRate(
    const Vector7d& tau_d, const Vector7d& tau_prev) const {
  Vector7d out;
  for (int i = 0; i < kNumJoints; ++i) {
    double diff = tau_d(i) - tau_prev(i);
    out(i) = tau_prev(i) + std::clamp(diff, -delta_tau_max_, delta_tau_max_);
  }
  return out;
}

// 接口被别的线程占用时 set_value() 返回 false，接口保持旧值。
// tau_prev_ 只记实际写进去的值：否则恢复时的变化量会超过 delta_tau_max。
// 连续 kMaxWriteFailures 个周期有关节写不进去就返回 false，由 controller_manager 停用本控制器。
bool CartesianImpedanceTeleopController::writeTorques(const Vector7d& tau_d) {
  int failed = 0;  // 第几个关节（多个时取最后一个），0 = 全部成功
  for (int i = 0; i < kNumJoints; ++i) {
    if (command_interfaces_[i].set_value(tau_d(i))) {
      tau_prev_(i) = tau_d(i);
    } else {
      failed = i + 1;
    }
  }
  if (failed == 0) {
    write_fail_streak_ = 0;
    return true;
  }
  ++write_fail_count_;
  ++write_fail_streak_;
  RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                        "关节 %d 的力矩没有写入，保持旧值（连续 %d 个周期，累计 %llu 个周期）", failed, write_fail_streak_,
                        static_cast<unsigned long long>(write_fail_count_));
  return write_fail_streak_ < kMaxWriteFailures;
}

controller_interface::return_type CartesianImpedanceTeleopController::update(const rclcpp::Time& time,
                                                                             const rclcpp::Duration& period) {
  double dt = period.seconds();
  if (!(dt > 0.0) || dt > 0.01) dt = 0.001;

  // ---- 新目标 ----
  auto msg = *target_buffer_.readFromRT();
  if (msg && msg != last_msg_) {
    processNewTarget(*msg);
    last_msg_ = msg;
  }

  // ---- 机器人状态与模型 ----
  Vector7d q, dq;
  const bool joints_ok = readJointState(q, dq);
  const std::array<double, 42> jac_arr = robot_model_->getZeroJacobian(franka::Frame::kEndEffector);
  const std::array<double, 16> pose_arr = robot_model_->getPoseMatrix(franka::Frame::kEndEffector);
  const std::array<double, 7> cor_arr = robot_model_->getCoriolisForceVector();
  Eigen::Map<const Eigen::Matrix<double, 6, 7>> J(jac_arr.data());
  Eigen::Map<const Vector7d> coriolis(cor_arr.data());
  Eigen::Affine3d T(Eigen::Matrix4d::Map(pose_arr.data()));
  const Eigen::Vector3d position = T.translation();
  Eigen::Quaterniond orientation(T.rotation());

  // ---- 目标限速（位置 + 姿态） ----
  const Eigen::Vector3d goal = assist_ ? assistTarget(position, dt) : goal_position_;
  Eigen::Vector3d step = goal - position_d_;
  const double max_step = max_lin_vel_ * dt;
  if (step.norm() > max_step) step *= max_step / step.norm();
  position_d_ += step;
  const double ang = orientation_d_.angularDistance(goal_orientation_);
  const double max_ang = max_ang_vel_ * dt;
  if (ang > 1e-9) orientation_d_ = orientation_d_.slerp(std::min(1.0, max_ang / ang), goal_orientation_);

  // ---- 误差 ----
  Eigen::Matrix<double, 6, 1> error;
  error.head<3>() = position - position_d_;
  if (orientation_d_.coeffs().dot(orientation.coeffs()) < 0.0) orientation.coeffs() << -orientation.coeffs();
  Eigen::Quaterniond err_q(orientation.inverse() * orientation_d_);
  // 姿态误差用完整转角 θ·axis（末端坐标系），再转到基座系。
  // 以前用四元数虚部 sin(θ/2)·axis，小角度时只有 θ/2，实际旋转刚度只有 rotational_stiffness 的一半。
  const Eigen::AngleAxisd err_aa(err_q.normalized());
  error.tail<3>() = -T.rotation() * (err_aa.angle() * err_aa.axis());

  // ---- 阻抗 + 零空间 ----
  const Eigen::Matrix<double, 6, 1> xdot = J * dq;
  const Vector7d tau_task = J.transpose() * (-K_ * error - D_ * xdot);
  // Jᵀ 的阻尼伪逆：(J Jᵀ + λ²I)⁻¹ J
  const Eigen::Matrix<double, 6, 6> JJt = J * J.transpose() + 1e-4 * Eigen::Matrix<double, 6, 6>::Identity();
  const Eigen::Matrix<double, 6, 7> Jt_pinv = JJt.ldlt().solve(J);
  const Eigen::Matrix<double, 7, 7> N = Eigen::Matrix<double, 7, 7>::Identity() - J.transpose() * Jt_pinv;
  const Vector7d tau_null = N * (k_null_ * (q_d_nullspace_ - q) - 2.0 * std::sqrt(k_null_) * dq);

  Vector7d tau_d = tau_task + tau_null + coriolis;
  if (!joints_ok || !tau_d.allFinite()) {
    // 数值异常：不输出任务力矩（重力补偿仍由 Franka / Gazebo 插件提供）
    ++nan_count_;
    tau_d.setZero();
    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                          "状态或力矩出现非有限值，任务力矩置零（累计 %llu 次）",
                          static_cast<unsigned long long>(nan_count_));
  }
  tau_d = saturateTorqueRate(tau_d, tau_prev_);
  const bool write_ok = writeTorques(tau_d);

  // ---- 发布末端状态（给桥接节点） ----
  if (++cycle_ % static_cast<uint64_t>(publish_decimation_) == 0) {
    if (pose_pub_ && pose_pub_->trylock()) {
      auto& m = pose_pub_->msg_;
      m.header.stamp = time;
      m.header.frame_id = arm_id_ + "_link0";
      m.pose.position.x = position.x();
      m.pose.position.y = position.y();
      m.pose.position.z = position.z();
      m.pose.orientation.x = orientation.x();
      m.pose.orientation.y = orientation.y();
      m.pose.orientation.z = orientation.z();
      m.pose.orientation.w = orientation.w();
      pose_pub_->unlockAndPublish();
    }
    if (twist_pub_ && twist_pub_->trylock()) {
      auto& m = twist_pub_->msg_;
      m.header.stamp = time;
      m.header.frame_id = arm_id_ + "_link0";
      m.twist.linear.x = xdot(0);
      m.twist.linear.y = xdot(1);
      m.twist.linear.z = xdot(2);
      m.twist.angular.x = xdot(3);
      m.twist.angular.y = xdot(4);
      m.twist.angular.z = xdot(5);
      twist_pub_->unlockAndPublish();
    }
  }
  return write_ok ? controller_interface::return_type::OK : controller_interface::return_type::ERROR;
}

}  // namespace teleop_controllers

PLUGINLIB_EXPORT_CLASS(teleop_controllers::CartesianImpedanceTeleopController,
                       controller_interface::ControllerInterface)

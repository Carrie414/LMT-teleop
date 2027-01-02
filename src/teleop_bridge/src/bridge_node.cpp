// bridge_node.cpp —— UDP <-> ROS 2 桥接节点（只做翻译，不做控制计算）
//
//   UDP 命令包 (:50001)  ──>  /teleop/target_pose  (geometry_msgs/PoseStamped)  ──> 阻抗控制器
//                        ──>  /teleop/operator     (Float64MultiArray：序号、离合、主端故障) ──> 控制器的逐级加力
//   /teleop/ee_pose + /teleop/ee_twist (+ 可选 /teleop/ee_wrench)  ──>  1 kHz 状态包 ──> Leader:50002
//
// 看门狗：超过 watchdog_ms 收不到命令包，就不再发布目标（控制器保持最后目标，机械臂停在原地），
//         状态包里置 kStatusWatchdog。
// 线程：UDP 接收线程、1 kHz 发送线程（RateLoop，比 ROS wall timer 抖动小）、ROS executor（订阅回调）
#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "teleop_common/async_logger.hpp"
#include "teleop_common/log_rows.hpp"
#include "teleop_common/net_stats.hpp"
#include "teleop_common/platform.hpp"
#include "teleop_common/protocol.hpp"
#include "teleop_common/session_logs.hpp"
#include "teleop_common/time_utils.hpp"
#include "teleop_common/udp.hpp"

using namespace std::chrono_literals;

namespace teleop {

class BridgeNode : public rclcpp::Node {
 public:
  BridgeNode() : Node("teleop_bridge") {
    cmd_port_ = declare_parameter<int>("cmd_port", 50001);
    state_port_ = declare_parameter<int>("state_port", 50002);
    leader_ip_ = declare_parameter<std::string>("leader_ip", "");  // 空 = 从第一个命令包学习
    send_rate_hz_ = declare_parameter<double>("send_rate_hz", 1000.0);
    watchdog_s_ = declare_parameter<double>("watchdog_ms", 100.0) / 1e3;
    // 发送循环每周期最后 spin_us 微秒忙等。忙等持续占用一个核约 10%，虚拟机里会和 Gazebo 抢 CPU，默认关闭
    spin_us_ = resolveSpinUs(static_cast<int>(declare_parameter<int>("spin_us", -1)));  // -1 = 按运行环境自动选
    simulated_ = declare_parameter<bool>("simulated", false);  // 仿真：状态包带上“模拟从端”标志，自动操作者才肯工作
    frame_id_ = declare_parameter<std::string>("base_frame", "base");
    const auto target_topic = declare_parameter<std::string>("target_topic", "/teleop/target_pose");
    const auto pose_topic = declare_parameter<std::string>("ee_pose_topic", "/teleop/ee_pose");
    const auto twist_topic = declare_parameter<std::string>("ee_twist_topic", "/teleop/ee_twist");
    const auto wrench_topic = declare_parameter<std::string>("ee_wrench_topic", "");  // 空 = 不回传外力
    wrench_timeout_s_ = declare_parameter<double>("wrench_timeout_ms", 50.0) / 1e3;
    wrench_sign_ = declare_parameter<double>("wrench_sign", -1.0);
    if (wrench_sign_ != 1.0 && wrench_sign_ != -1.0)
      throw std::invalid_argument("wrench_sign 只能是 1.0 或 -1.0");
    const bool log = declare_parameter<bool>("log", true);
    const auto log_dir = declare_parameter<std::string>("log_dir", "logs");
    auto tag = declare_parameter<std::string>("tag", "");

    // 目标位姿：可靠传输、只保留最新
    target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(target_topic, rclcpp::QoS(1).reliable());

    operator_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
        declare_parameter<std::string>("operator_topic", "/teleop/operator"), rclcpp::QoS(1).reliable());

    auto qos = rclcpp::SensorDataQoS().keep_last(1);
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        pose_topic, qos, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(robot_mtx_);
          const auto& p = m->pose.position;
          const auto& q = m->pose.orientation;
          p_[0] = p.x; p_[1] = p.y; p_[2] = p.z;
          q_[0] = q.x; q_[1] = q.y; q_[2] = q.z; q_[3] = q.w;
          have_pose_ = true;
        });
    twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        twist_topic, qos, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(robot_mtx_);
          v_[0] = m->twist.linear.x; v_[1] = m->twist.linear.y; v_[2] = m->twist.linear.z;
        });
    // 已统一符号的外力（环境作用在末端上，基座系），给探索节点用，避免每个节点各自处理符号
    const auto wrench_out = declare_parameter<std::string>("ee_wrench_out_topic", "/teleop/ee_wrench");
    if (!wrench_topic.empty()) {
      if (wrench_out == wrench_topic) throw std::invalid_argument("ee_wrench_out_topic 不能和 ee_wrench_topic 相同");
      wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>(wrench_out, qos);
      wrench_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
          wrench_topic, qos, [this](geometry_msgs::msg::WrenchStamped::ConstSharedPtr m) {
            std::lock_guard<std::mutex> lk(robot_mtx_);
            const auto& f = m->wrench.force;
            if (!std::isfinite(f.x) || !std::isfinite(f.y) || !std::isfinite(f.z)) return;  // 等超时失效
            // 协议约定：f_ext = 环境作用在末端上的力。来源相反时用 wrench_sign = -1 翻转
            f_[0] = wrench_sign_ * f.x; f_[1] = wrench_sign_ * f.y; f_[2] = wrench_sign_ * f.z;
            wrench_rx_mono_ = monoNs();
            geometry_msgs::msg::WrenchStamped out;
            out.header = m->header;
            out.wrench.force.x = f_[0]; out.wrench.force.y = f_[1]; out.wrench.force.z = f_[2];
            wrench_pub_->publish(out);
          });
    }

    rx_ = std::make_shared<UdpEndpoint>("0.0.0.0", static_cast<uint16_t>(cmd_port_), "", 0);
    if (leader_ip_.empty()) {
      tx_ = std::make_shared<UdpEndpoint>("0.0.0.0", 0, "", static_cast<uint16_t>(state_port_));
    } else {
      // 指定了树莓派 IP：由本机先发包，收发共用 cmd_port 这一个端口。
      // 本机在 WSL / 虚拟机 NAT 后面时，树莓派的命令包靠这条映射回来，不需要端口转发
      if (!rx_->setRemote(leader_ip_, static_cast<uint16_t>(state_port_)))
        throw std::invalid_argument("leader_ip 格式错误：" + leader_ip_);
      tx_ = rx_;
    }

    // 日志：<log_dir>/<tag>/session_<时间>/follower_{net,track}.csv，每个 Leader 会话（每次实验）一组
    if (log) {
      if (tag.empty()) {
        char b[32];
        std::time_t now = std::time(nullptr);
        std::strftime(b, sizeof(b), "bridge_%Y%m%d_%H%M%S", std::localtime(&now));
        tag = b;
      }
      auto dir = std::filesystem::path(log_dir) / tag;
      std::filesystem::create_directories(dir);
      sessions_ = std::make_unique<SessionDirs>(dir.string());
      net_log_ = std::make_unique<SessionLogger<NetLogRow>>(sessions_.get(), "follower_net.csv");
      trk_log_ = std::make_unique<SessionLogger<FollowerLogRow>>(sessions_.get(), "follower_track.csv");
      RCLCPP_INFO(get_logger(), "日志目录：%s/session_*", dir.string().c_str());
    }

    running_ = true;
    rx_thread_ = std::thread([this] { rxLoop(); });
    tx_thread_ = std::thread([this] { txLoop(); });
    stats_timer_ = create_wall_timer(1s, [this] { printStats(); });

    RCLCPP_INFO(get_logger(), "UDP 命令端口 %d -> %s | 状态 -> %s:%d，%.0f Hz | 看门狗 %.0f ms",
                cmd_port_, target_topic.c_str(), leader_ip_.empty() ? "<自动识别>" : leader_ip_.c_str(),
                state_port_, send_rate_hz_, watchdog_s_ * 1e3);
  }

  ~BridgeNode() override {
    running_ = false;
    if (rx_thread_.joinable()) rx_thread_.join();
    if (tx_thread_.joinable()) tx_thread_.join();
    if (net_log_) net_log_->close();
    if (trk_log_) trk_log_->close();
  }

 private:
  // ---------------- UDP -> ROS 2 ----------------
  void rxLoop() {
    char buf[512];
    while (running_ && rclcpp::ok()) {
      int n = rx_->receive(buf, sizeof(buf), 100);
      if (n <= 0) continue;
      const uint64_t t_rx = wallNs();
      CommandPacket cp;
      if (!parsePacket(buf, static_cast<size_t>(n), PacketType::Command, cp)) {
        ++bad_packets_;
        continue;
      }
      bool acc;
      {
        std::lock_guard<std::mutex> lk(cmd_mtx_);
        const bool first = !tracker_.have();
        acc = tracker_.accept(cp.h.seq, monoNs());
        if (first || tracker_.newSession()) {
          if (sessions_) sessions_->newSession();
          new_session_ = true;
        }
        ++rx_window_;
        if (acc) {
          cmd_ = cp;
          have_cmd_ = true;
          cmd_rx_mono_ = monoNs();
        }
      }
      if (new_session_.exchange(false)) RCLCPP_INFO(get_logger(), "新的 Leader 会话（序号 %u）", cp.h.seq);
      if (acc && !tx_->hasRemote()) {
        tx_->setRemote(rx_->lastSender(), static_cast<uint16_t>(state_port_));
        RCLCPP_INFO(get_logger(), "已识别 Leader：%s", rx_->lastSender().c_str());
      }
      if (net_log_) net_log_->push(NetLogRow::make(t_rx, cp.h, acc, static_cast<size_t>(n)));
      if (!acc) continue;
      if (!(cp.flags & kCmdFlagNoTarget)) publishTarget(cp);
      // 在目标之后发：控制器看到“离合接合”时，目标已经是同一包里的
      std_msgs::msg::Float64MultiArray op;
      op.data = {double(cp.h.seq), cp.clutch && !(cp.flags & kCmdFlagNoTarget) ? 1.0 : 0.0,
                 cp.flags & kCmdFlagFault ? 1.0 : 0.0};
      operator_pub_->publish(op);
    }
  }

  void publishTarget(const CommandPacket& cp) {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = frame_id_;
    msg.pose.position.x = cp.p_target[0];
    msg.pose.position.y = cp.p_target[1];
    msg.pose.position.z = cp.p_target[2];
    msg.pose.orientation.x = cp.q_target[0];
    msg.pose.orientation.y = cp.q_target[1];
    msg.pose.orientation.z = cp.q_target[2];
    msg.pose.orientation.w = cp.q_target[3];
    target_pub_->publish(msg);
  }

  // ---------------- ROS 2 -> UDP（1 kHz） ----------------
  void txLoop() {
    RateLoop loop(send_rate_hz_, spin_us_);
    uint32_t seq = 0;
    while (running_ && rclcpp::ok()) {
      StatePacket sp{};
      CommandPacket cp{};
      bool have_cmd;
      uint64_t cmd_rx;
      {
        std::lock_guard<std::mutex> lk(cmd_mtx_);
        have_cmd = have_cmd_;
        cp = cmd_;
        cmd_rx = cmd_rx_mono_;
      }
      uint32_t status = kStatusOk | (simulated_ ? uint32_t(kStatusSimulated) : 0u);
      const uint64_t now_mono = monoNs();
      if (have_cmd && ageSec(now_mono, cmd_rx) > watchdog_s_) status |= kStatusWatchdog;
      bool have_pose;
      {
        std::lock_guard<std::mutex> lk(robot_mtx_);
        have_pose = have_pose_;
        std::copy(p_, p_ + 3, sp.p_actual);
        std::copy(q_, q_ + 4, sp.q_actual);
        std::copy(v_, v_ + 3, sp.v_actual);
        // 力过期就发 0 且不置 kStatusForceValid，Leader 的 P-F 会清零并松开离合
        if (wrench_rx_mono_ != 0 && ageSec(monoNs(), wrench_rx_mono_) <= wrench_timeout_s_) {
          std::copy(f_, f_ + 3, sp.f_ext);
          status |= kStatusForceValid;
        }
      }
      if (!have_pose) status = (status & ~kStatusOk) | kStatusNoRobotState;
      sp.status = status;
      fillHeader(sp.h, PacketType::State, ++seq, wallNs(), have_cmd ? cp.h.seq : 0,
                 have_cmd ? cp.h.t_send_ns : 0,
                 have_cmd ? static_cast<uint32_t>(ageSec(monoNs(), cmd_rx) * 1e6) : 0);
      // 没有机器人状态时不发：Leader 会一直停在 WAIT_STATE，不会用全 0 的位置当锚点
      if (have_pose && tx_->hasRemote()) tx_->send(&sp, sizeof(sp));

      if (trk_log_ && have_cmd && have_pose && !(cp.flags & kCmdFlagNoTarget)) {
        FollowerLogRow r{};
        r.t_ns = sp.h.t_send_ns;
        r.cmd_seq = cp.h.seq;
        r.clutch = cp.clutch;
        std::copy(cp.p_target, cp.p_target + 3, r.p_target);
        std::copy(sp.p_actual, sp.p_actual + 3, r.p_actual);
        std::copy(sp.v_actual, sp.v_actual + 3, r.v_actual);
        std::copy(sp.f_ext, sp.f_ext + 3, r.f_ext);
        r.status = status;
        trk_log_->push(r);
      }
      last_status_ = status;
      loop.sleep();
    }
  }

  void printStats() {
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    const char* st = !have_cmd_ ? "等待 Leader"
                     : (last_status_ & kStatusWatchdog) ? "命令超时"
                     : (last_status_ & kStatusNoRobotState) ? "没有机器人状态"
                     : (cmd_.clutch ? "跟随中" : "已松开");
    RCLCPP_INFO(get_logger(), "命令 %4llu Hz | 丢包 %.2f%% 乱序 %llu 坏包 %llu | %s",
                (unsigned long long)rx_window_, 100.0 * tracker_.lossRate(),
                (unsigned long long)tracker_.outOfOrder(), (unsigned long long)bad_packets_.load(), st);
    rx_window_ = 0;
  }

  // 参数
  int cmd_port_, state_port_;
  std::string leader_ip_, frame_id_;
  double send_rate_hz_, watchdog_s_;
  double wrench_timeout_s_ = 0.05, wrench_sign_ = -1.0;
  int spin_us_ = 0;
  bool simulated_ = false;

  // ROS
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr operator_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_sub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  // UDP
  std::shared_ptr<UdpEndpoint> rx_, tx_;  // 指定 leader_ip 时两者是同一个端点
  std::thread rx_thread_, tx_thread_;
  std::atomic<bool> running_{false};

  // 最新命令（rx 线程写，tx 线程读）
  std::mutex cmd_mtx_;
  CommandPacket cmd_{};
  bool have_cmd_ = false;
  uint64_t cmd_rx_mono_ = 0;
  SeqTracker tracker_;
  uint64_t rx_window_ = 0;
  std::atomic<uint64_t> bad_packets_{0};
  std::atomic<uint32_t> last_status_{0};

  // 最新机器人状态（订阅回调写，tx 线程读）
  std::mutex robot_mtx_;
  bool have_pose_ = false;
  uint64_t wrench_rx_mono_ = 0;  // 最近一次有效外力的接收时刻，0 = 还没收到
  double p_[3] = {0, 0, 0}, q_[4] = {0, 0, 0, 1}, v_[3] = {0, 0, 0}, f_[3] = {0, 0, 0};

  std::unique_ptr<SessionDirs> sessions_;
  std::unique_ptr<SessionLogger<NetLogRow>> net_log_;
  std::unique_ptr<SessionLogger<FollowerLogRow>> trk_log_;
  std::atomic<bool> new_session_{false};
};

}  // namespace teleop

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<teleop::BridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

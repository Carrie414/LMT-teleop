// teleop_common 单元测试：协议打包/解析、序号跟踪、UDP 回环、RTT 计算
#include <cassert>
#include <cmath>
#include <cstdio>
#include <thread>

#include "teleop_common/board_sim.hpp"
#include "teleop_common/bounded_noise.hpp"
#include "teleop_common/config.hpp"
#include "teleop_common/log_rows.hpp"
#include "teleop_common/net_stats.hpp"
#include "teleop_common/platform.hpp"
#include "teleop_common/protocol.hpp"
#include "teleop_common/time_utils.hpp"
#include "teleop_common/udp.hpp"
#include "teleop_common/vec.hpp"

using namespace teleop;

static int failures = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
      ++failures;                                                      \
    }                                                                  \
  } while (0)

static void testProtocol() {
  CommandPacket c{};
  fillHeader(c.h, PacketType::Command, 42, 1000, 7, 900, 15);
  c.clutch = 1;
  c.p_target[2] = 0.5;
  char buf[256];
  std::memcpy(buf, &c, sizeof(c));
  CommandPacket out{};
  CHECK(parsePacket(buf, sizeof(c), PacketType::Command, out));
  CHECK(out.h.seq == 42 && out.clutch == 1 && out.p_target[2] == 0.5);
  StatePacket s{};
  CHECK(!parsePacket(buf, sizeof(c), PacketType::State, s));     // 长度不符
  CHECK(!parsePacket(buf, sizeof(c) - 1, PacketType::Command, out));
  reinterpret_cast<CommandPacket*>(buf)->h.magic = 0xdeadbeef;
  CHECK(!parsePacket(buf, sizeof(c), PacketType::Command, out));  // magic 不符
  std::printf("sizeof(CommandPacket)=%zu sizeof(StatePacket)=%zu\n", sizeof(CommandPacket),
              sizeof(StatePacket));
}

static void testSeq() {
  SeqTracker t;
  CHECK(t.accept(10));
  CHECK(t.accept(11));
  CHECK(!t.accept(11));  // 重复
  CHECK(t.accept(14));   // 丢了 12, 13
  CHECK(!t.accept(12));  // 乱序晚到
  CHECK(t.lost() == 2 && t.duplicates() == 1 && t.outOfOrder() == 1);
  CHECK(std::fabs(t.lossRate() - 2.0 / 5.0) < 1e-12);
  SeqTracker w;  // uint32 回绕
  CHECK(w.accept(0xFFFFFFFEu));
  CHECK(w.accept(0xFFFFFFFFu));
  CHECK(w.accept(0u));
  CHECK(w.lost() == 0);
}

static void testSession() {
  SeqTracker t(500);  // 500 ns 间隔
  CHECK(t.accept(50000, 10));
  CHECK(t.accept(50001, 20));
  CHECK(!t.newSession());
  CHECK(t.accept(1, 30));        // 序号倒退很多 -> 新会话（不是乱序）
  CHECK(t.newSession());
  CHECK(t.accept(2, 40));
  CHECK(t.accept(3, 2000));      // 间隔超过 reset_gap -> 新会话
  CHECK(t.newSession() && t.lost() == 0);
  CHECK(!t.accept(2, 2010));     // 小幅倒退仍然算乱序
  CHECK(t.outOfOrder() == 1);
  // 会话计数会清零，但累计值不清零：一共 6 个包、3 个会话
  CHECK(t.received() == 2);
  CHECK(t.totalReceived() == 6);
  CHECK(t.sessions() == 3);
}

static void testTotalsAcrossGap() {
  SeqTracker t(500);
  CHECK(t.accept(1, 10));
  CHECK(t.accept(4, 20));        // 跳过 2、3 -> 当前会话 lost = 2
  CHECK(t.lost() == 2);
  CHECK(t.accept(5, 5000));      // 长间隔 -> 新会话，会话计数清零
  CHECK(t.received() == 1 && t.lost() == 0);
  CHECK(t.totalReceived() == 3 && t.totalLost() == 2 && t.sessions() == 2);
}

static void testRtt() {
  PacketHeader h{};
  h.echo_t_ns = 1'000'000;
  h.echo_delay_us = 300;
  CHECK(NetLogRow::rttNs(3'000'000, h) == 1'700'000);
  h.echo_t_ns = 0;
  CHECK(NetLogRow::rttNs(3'000'000, h) == -1);
}

static void testUdpLoopback() {
  UdpEndpoint rx("127.0.0.1", 55901, "", 55902);  // 学习对端地址，回发到 55902
  UdpEndpoint tx("127.0.0.1", 55902, "127.0.0.1", 55901);
  CommandPacket c{};
  fillHeader(c.h, PacketType::Command, 1, wallNs(), 0, 0, 0);
  CHECK(tx.send(&c, sizeof(c)));
  char buf[512];
  int n = rx.receive(buf, sizeof(buf), 500);
  CHECK(n == static_cast<int>(sizeof(c)));
  CHECK(rx.hasRemote());
  StatePacket s{};
  fillHeader(s.h, PacketType::State, 1, wallNs(), c.h.seq, c.h.t_send_ns, 5);
  CHECK(rx.send(&s, sizeof(s)));  // 回发给学到的地址
  n = tx.receive(buf, sizeof(buf), 500);
  CHECK(n == static_cast<int>(sizeof(s)));
  CHECK(tx.receive(buf, sizeof(buf), 20) == 0);  // 超时
}

// 单端口模式：电脑端用绑定端口先发，Leader 把包发回“来源 IP + 来源端口”
static void testSinglePort() {
  UdpEndpoint pc("127.0.0.1", 55911, "127.0.0.1", 55912);
  UdpEndpoint pi("127.0.0.1", 55912, "", 0);
  char buf[16] = "abc";
  CHECK(!pi.send(buf, 3));  // 还没有对端
  CHECK(pc.send(buf, 3));
  CHECK(pi.receive(buf, sizeof(buf), 500) == 3);
  CHECK(pi.lastSender() == "127.0.0.1" && pi.lastSenderPort() == 55911);
  CHECK(pi.setRemote(pi.lastSender(), pi.lastSenderPort()));
  CHECK(pi.send(buf, 3));
  CHECK(pc.receive(buf, sizeof(buf), 500) == 3);
}

static void testBoard() {
  Config c;
  c.set("board_map", "01000/00000/00000/00000/00001");
  c.set("board_origin", "0.5 0 0.4");
  BoardSim b(c);
  // yaw = -90°：右边一列在 -y，第 1 行在 +x。第 1 行第 2 列 = (0.58, 0.04)
  CHECK(std::fabs(b.force(Vec3(0.58, 0.04, 0.395), Vec3()).z - 400 * 0.005) < 1e-9);
  CHECK(std::fabs(b.force(Vec3(0.58, 0.08, 0.399), Vec3()).z - 8000 * 0.001) < 1e-9);
  CHECK(std::fabs(b.force(Vec3(0.42, -0.08, 0.395), Vec3()).z - 400 * 0.005) < 1e-9);  // 第 5 行第 5 列
  CHECK(b.force(Vec3(0.58, 0.04, 0.41), Vec3()).norm() == 0);   // 悬空
  CHECK(b.force(Vec3(0.70, 0.04, 0.30), Vec3()).norm() == 0);   // 板外
  CHECK(!BoardSim(Config()).enabled());
  // 三种材料；离开时不产生吸力；快速抬起时阻尼也不会把力变成负的
  Config m;
  m.set("board_map", "HMSHH/HHHHH/HHHHH/HHHHH/HHHHH");
  m.set("board_origin", "0.5 0 0.4");
  const Vec3 medium(0.58, 0.04, 0.398), soft(0.58, 0.0, 0.398), hard(0.58, 0.08, 0.398);
  BoardSim three(m);
  CHECK(std::fabs(three.force(hard, Vec3()).z - 16) < 1e-9 && std::fabs(three.force(medium, Vec3()).z - 4) < 1e-9 &&
        std::fabs(three.force(soft, Vec3()).z - 0.8) < 1e-9);
  CHECK(three.force(soft, Vec3(0, 0, 1)).z == 0);
  // 逐格数值（N/m、N·s/m）优先于材料默认值，行列与地图一致
  std::string ks, ds;
  for (int i = 0; i < 25; ++i) ks += std::to_string(1000 + i) + ",", ds += std::to_string(i) + ",";
  m.set("board_k_cells", ks);
  m.set("board_d_cells", ds);
  BoardSim cells(m);
  CHECK(std::fabs(cells.force(medium, Vec3()).z - 1001 * 0.002) < 1e-9);
  CHECK(std::fabs(cells.force(soft, Vec3(0, 0, -0.01)).z - (1002 * 0.002 + 2 * 0.01)) < 1e-9);
  CHECK(std::fabs(cells.force(Vec3(0.42, -0.08, 0.398), Vec3()).z - 1024 * 0.002) < 1e-9);
  m.set("board_k_cells", "1,2,3");
  bool short_list = false;
  try { BoardSim bad(m); } catch (const std::exception&) { short_list = true; }
  CHECK(short_list);
  c.set("board_map", "0100/00000/00000/00000/00001");
  bool thrown = false;
  try { BoardSim bad(c); } catch (const std::exception&) { thrown = true; }
  CHECK(thrown);
}

// 有界、可复现、均值约为 0，标准差为 0 时不改变读数
static void testNoise() {
  BoundedNoise a(7, 2.0), b(7, 2.0), c(8, 2.0);
  double sum = 0, top = 0;
  bool same = true, other = false;
  for (int i = 0; i < 20000; ++i) {
    const double v = a(0.1), w = b(0.1);
    same = same && v == w;
    other = other || v != c(0.1);
    sum += v;
    top = std::max(top, std::fabs(v));
  }
  CHECK(same && other && top <= 0.2 + 1e-12 && top > 0.19 && std::fabs(sum / 20000) < 0.005 && a(0.0) == 0);
}

static void testPlatform() {
  CHECK(classifyPlatform("Linux version 5.15 Microsoft-standard-WSL2", "flags: hypervisor", "") == Platform::Wsl);
  CHECK(classifyPlatform("Linux version 6.8 Ubuntu", "flags: hypervisor", "") == Platform::VirtualMachine);
  CHECK(classifyPlatform("Linux version 6.6", "", "Raspberry Pi 4 Model B") == Platform::RaspberryPi);
  CHECK(classifyPlatform("Linux version 6.8 Ubuntu", "flags: fpu", "") == Platform::Native);
  CHECK(autoSpinUs(Platform::Wsl, 16) == 0 && autoSpinUs(Platform::VirtualMachine, 8) == 0);
  CHECK(autoSpinUs(Platform::RaspberryPi, 4) == 100 && autoSpinUs(Platform::RaspberryPi, 1) == 0);
  Config c;
  c.set("spin_us", "30");
  CHECK(resolveSpinUs(c) == 30);
  c.set("spin_us", "auto");
  CHECK(resolveSpinUs(c) >= 0);
}

static void testMat() {
  double r[9] = {-1, 0, 0, 0, -1, 0, 0, 0, 1};
  Mat3 R = Mat3::fromRowMajor(r);
  CHECK(R.isOrthonormal());
  Vec3 v = R * Vec3(1, 2, 3);
  CHECK(v.x == -1 && v.y == -2 && v.z == 3);
  double bad[9] = {2, 0, 0, 0, 1, 0, 0, 0, 1};
  CHECK(!Mat3::fromRowMajor(bad).isOrthonormal());
}

static void testConfig() {
  Config c;
  const char* argv[] = {"x", "--kp=150", "--axis_map=-1,0,0, 0,-1,0, 0,0,1", "--flag"};
  c.parseArgs(4, const_cast<char**>(argv));
  CHECK(c.getDouble("kp", 0) == 150);
  CHECK(c.getVector("axis_map", {}).size() == 9);
  CHECK(c.getBool("flag", false));
}

int main() {
  testProtocol();
  testSeq();
  testSession();
  testTotalsAcrossGap();
  testRtt();
  testUdpLoopback();
  testSinglePort();
  testPlatform();
  testBoard();
  testNoise();
  testMat();
  testConfig();
  if (failures) {
    std::printf("%d test(s) FAILED\n", failures);
    return 1;
  }
  std::printf("teleop_common: all tests passed\n");
  return 0;
}

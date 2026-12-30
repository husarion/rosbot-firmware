// Copyright 2026 Husarion S.A.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rosbot_mavlink_bridge/bridge_node.hpp"

using rosbot_mavlink_bridge::BridgeNode;
using rosbot_mavlink_bridge::EmcSettings;

namespace
{

struct Sent
{
  int id;
  std::int64_t value;
  std::uint8_t request;
};

// Answers from inside send(), as a fast MCU would.
struct Client
{
  std::vector<Sent> sent;
  std::vector<std::pair<EmcSettings::Level, std::string>> logs;
  bool answer = true;
  std::uint8_t result = MAV_RESULT_ACCEPTED;
  std::int32_t in_use = 0;
  EmcSettings emc{
    [this](std::uint8_t id, std::int64_t value, std::uint8_t request) {
      sent.push_back({id, value, request});
      if (answer) {emc.onAck(request, result, in_use);}
    },
    [this](EmcSettings::Level level, const std::string & text) {logs.emplace_back(level, text);}};

  int warnings() const
  {
    int n = 0;
    for (const auto & l : logs) {n += l.first == EmcSettings::Level::kWarn;}
    return n;
  }
  void poll(int times) {for (int i = 0; i < times; ++i) {emc.poll();}}
};

}  // namespace

TEST(EmcSettings, SetReportsWhyTheMcuRefused)
{
  Client c;
  EXPECT_EQ(c.emc.set(0, 1000000), "");
  c.result = MAV_RESULT_TEMPORARILY_REJECTED;
  EXPECT_EQ(c.emc.set(1, 30000), "wheels are moving");
  c.result = MAV_RESULT_DENIED;
  EXPECT_EQ(c.emc.set(1, 5), "out of range");
  c.result = MAV_RESULT_UNSUPPORTED;
  EXPECT_EQ(c.emc.set(2, -1), "not supported by this board");
}

TEST(EmcSettings, SilentMcuEndsBelowTheWheelCommandTimeout)
{
  Client c;
  c.answer = false;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(c.emc.set(1, 30000), "no answer from the MCU (firmware too old?)");
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(250));
  EXPECT_EQ(c.sent.size(), 3u);
  EXPECT_FALSE(c.emc.status("hw"));
}

TEST(EmcSettings, LateAckOfAnEarlierRequestIsIgnored)
{
  Client c;
  c.answer = false;
  c.emc.onConnected();
  c.emc.poll();
  const std::uint8_t old_request = c.sent.back().request;
  std::thread late([&] {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      c.emc.onAck(old_request, MAV_RESULT_ACCEPTED, 2625000);
    });
  EXPECT_NE(c.emc.set(0, 656250), "");
  late.join();
}

TEST(EmcSettings, ConnectionSendsAllValuesOneAtATime)
{
  Client c;
  c.emc.setInitial(1, 30000);
  c.poll(3);
  EXPECT_TRUE(c.sent.empty());
  c.emc.onConnected();
  c.poll(1);
  EXPECT_EQ(c.sent.size(), 1u);
  c.poll(9);
  ASSERT_EQ(c.sent.size(), 4u);
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(c.sent[i].id, i + 1);
    EXPECT_EQ(c.sent[i].value, i == 1 ? 30000 : 0);
  }
}

TEST(EmcSettings, RefusedBecauseMovingIsRetriedUntilAccepted)
{
  Client c;
  c.emc.setInitial(1, 30000);
  c.emc.onConnected();
  c.result = MAV_RESULT_TEMPORARILY_REJECTED;
  c.poll(20);
  EXPECT_EQ(c.sent.size(), 20u);
  EXPECT_LE(c.logs.size(), 4u);
  c.result = MAV_RESULT_ACCEPTED;
  c.in_use = 30000;
  c.poll(10);
  const auto status = c.emc.status("hw");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->values.at(0).value, "30000, in use: 30000");
  const auto n = c.sent.size();
  c.poll(5);
  EXPECT_EQ(c.sent.size(), n);
}

TEST(EmcSettings, OldFirmwareWithDefaultsStaysQuiet)
{
  Client c;
  c.answer = false;
  c.emc.onConnected();
  c.poll(30);
  EXPECT_EQ(c.sent.size(), 12u);
  EXPECT_EQ(c.warnings(), 0);
  c.emc.setInitial(3, 1);
  c.emc.onConnected();
  c.poll(30);
  EXPECT_EQ(c.warnings(), 1);
}

TEST(EmcSettings, StatusListsOnlyNonDefaultSettings)
{
  Client c;
  EXPECT_FALSE(c.emc.status("hw"));
  c.in_use = 656250;
  ASSERT_EQ(c.emc.set(0, 1000000), "");
  const auto s = c.emc.status("hw");
  ASSERT_TRUE(s);
  EXPECT_EQ(s->level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  ASSERT_EQ(s->values.size(), 1u);
  EXPECT_EQ(s->values[0].key, "emc.led_spi_hz");
  EXPECT_EQ(s->values[0].value, "1000000, in use: 656250");
  ASSERT_EQ(c.emc.set(0, 0), "");
  EXPECT_FALSE(c.emc.status("hw"));
}

namespace
{

// An MCU on the other end of the link: accepts everything it is asked.
class FakeMcu : public rosbot_mavlink_bridge::Transport
{
public:
  bool open() override {return true;}
  void close() override {}

  std::size_t write(const std::uint8_t * buf, std::size_t len) override
  {
    std::lock_guard<std::mutex> lk(mutex_);
    mavlink_message_t msg;
    mavlink_status_t status;
    for (std::size_t i = 0; i < len; ++i) {
      if (!mavlink_parse_char(MAVLINK_COMM_1, buf[i], &msg, &status)) {continue;}
      if (msg.msgid != MAVLINK_MSG_ID_COMMAND_LONG) {continue;}
      mavlink_command_long_t cmd;
      mavlink_msg_command_long_decode(&msg, &cmd);
      if (cmd.command != MAV_CMD_USER_5) {continue;}
      received_.emplace_back(static_cast<int>(cmd.param1), static_cast<int>(cmd.param2));
      mavlink_message_t ack;
      mavlink_msg_command_ack_pack(1, MAV_COMP_ID_AUTOPILOT1, &ack, MAV_CMD_USER_5,
        MAV_RESULT_ACCEPTED, static_cast<std::uint8_t>(cmd.param3),
        static_cast<std::int32_t>(cmd.param2), msg.sysid, msg.compid);
      queue(ack);
    }
    return len;
  }

  std::size_t read(std::uint8_t * buf, std::size_t len, int timeout_ms) override
  {
    std::unique_lock<std::mutex> lk(mutex_);
    cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [this] {return !to_host_.empty();});
    if (to_host_.empty()) {return 0;}
    const auto frame = to_host_.front();
    to_host_.pop_front();
    std::memcpy(buf, frame.data(), std::min(len, frame.size()));
    return std::min(len, frame.size());
  }

  void heartbeat()
  {
    std::lock_guard<std::mutex> lk(mutex_);
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack(1, MAV_COMP_ID_AUTOPILOT1, &m, 0, 0, 0, 0, 0);
    queue(m);
  }

  void diagnostics(std::uint32_t uptime_ms)
  {
    std::lock_guard<std::mutex> lk(mutex_);
    mavlink_rosbot_diagnostics_t d{};
    d.uptime_ms = uptime_ms;
    mavlink_message_t m;
    mavlink_msg_rosbot_diagnostics_encode(1, MAV_COMP_ID_AUTOPILOT1, &m, &d);
    queue(m);
  }

  std::vector<std::pair<int, int>> received()
  {
    std::lock_guard<std::mutex> lk(mutex_);
    return received_;
  }

private:
  void queue(const mavlink_message_t & msg)
  {
    std::vector<std::uint8_t> frame(MAVLINK_MAX_PACKET_LEN);
    frame.resize(mavlink_msg_to_send_buffer(frame.data(), &msg));
    to_host_.push_back(frame);
    cv_.notify_all();
  }

  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<std::vector<std::uint8_t>> to_host_;
  std::vector<std::pair<int, int>> received_;
};

class EmcNode : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void start(bool rosbot_xl)
  {
    auto transport = std::make_unique<FakeMcu>();
    mcu = transport.get();
    node = std::make_shared<BridgeNode>(
      rclcpp::NodeOptions().parameter_overrides({{"enable_led_strip", rosbot_xl}}),
      std::move(transport));
  }

  void spinUntilReceived(std::size_t count)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (mcu->received().size() < count && std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_EQ(mcu->received().size(), count);
  }

  FakeMcu * mcu = nullptr;
  std::shared_ptr<BridgeNode> node;
};

}  // namespace

TEST_F(EmcNode, ParameterReachesTheMcuAndSurvivesItsReboot)
{
  start(true);
  mcu->heartbeat();
  mcu->diagnostics(60000);
  spinUntilReceived(4);

  EXPECT_TRUE(node->set_parameter({"emc.motor_pwm_hz", 30000}).successful);
  EXPECT_EQ(node->get_parameter("emc.motor_pwm_hz").as_int(), 30000);
  EXPECT_EQ(mcu->received().back(), std::make_pair(2, 30000));

  mcu->diagnostics(1000);
  spinUntilReceived(9);
  EXPECT_EQ(mcu->received()[6], std::make_pair(2, 30000));
}

TEST_F(EmcNode, OneSettingPerCall)
{
  start(true);
  const auto r = node->set_parameters_atomically(
    {{"emc.motor_pwm_hz", 30000}, {"emc.fan_pwm_hz", 30000}});
  EXPECT_FALSE(r.successful);
  EXPECT_EQ(r.reason, "change one emc.* parameter per call");
  EXPECT_TRUE(mcu->received().empty());
}

TEST_F(EmcNode, RosbotHasNoEmcParameters)
{
  start(false);
  EXPECT_FALSE(node->has_parameter("emc.motor_pwm_hz"));
}

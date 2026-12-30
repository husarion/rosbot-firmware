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

#include "rosbot_mavlink_bridge/emc_settings.hpp"

#include <algorithm>
#include <string>
#include <utility>

#include "mavlink.h"  // NOLINT(build/include_subdir) -- mavgen's flat vendored layout

namespace rosbot_mavlink_bridge
{

using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{
constexpr const char * kNoAnswer = "no answer from the MCU (firmware too old?)";
}  // namespace

EmcSettings::EmcSettings(Send send, Log log)
: send_(std::move(send)), log_(std::move(log)) {}

std::optional<std::size_t> EmcSettings::indexOf(const std::string & name)
{
  const auto it = std::find(kNames.begin(), kNames.end(), name);
  if (it == kNames.end()) {return std::nullopt;}
  return static_cast<std::size_t>(it - kNames.begin());
}

void EmcSettings::setInitial(std::size_t index, std::int64_t value)
{
  std::lock_guard<std::mutex> lk(mutex_);
  settings_[index].value = value;
}

std::string EmcSettings::set(std::size_t index, std::int64_t value)
{
  std::unique_lock<std::mutex> lk(mutex_);
  // An interrupted resend starts again with the next poll().
  resending_.reset();
  const std::uint8_t request = newRequest();
  for (int i = 0; i < kTries && !ack_; ++i) {
    lk.unlock();
    send_(static_cast<std::uint8_t>(index + 1), value, request);
    lk.lock();
    cv_.wait_for(lk, kAckTimeout, [this] {return ack_.has_value();});
  }
  if (!ack_) {return kNoAnswer;}
  if (ack_->result != MAV_RESULT_ACCEPTED) {return refusal(ack_->result);}

  Setting & s = settings_[index];
  s = Setting{};
  s.value = value;
  s.in_use = ack_->in_use;
  const std::string text = std::string(kNames[index]) + " = " + std::to_string(value) +
    ", in use: " + std::to_string(s.in_use);
  lk.unlock();
  log_(Level::kInfo, text);
  return "";
}

void EmcSettings::onConnected()
{
  std::lock_guard<std::mutex> lk(mutex_);
  resending_.reset();
  for (Setting & s : settings_) {
    s.resend = true;
    s.unanswered = 0;
    s.busy_logged = false;
  }
}

void EmcSettings::onAck(std::uint8_t request, std::uint8_t result, std::int32_t in_use)
{
  {
    std::lock_guard<std::mutex> lk(mutex_);
    if (request != request_) {return;}
    ack_ = Ack{result, in_use};
  }
  cv_.notify_all();
}

void EmcSettings::poll()
{
  std::uint8_t id = 0;
  std::int64_t value = 0;
  std::uint8_t request = 0;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    if (resending_) {
      finishResend(settings_[*resending_], *resending_);
      resending_.reset();
    }
    const auto next = std::find_if(settings_.begin(), settings_.end(),
        [](const Setting & s) {return s.resend;});
    if (next == settings_.end()) {return;}
    resending_ = static_cast<std::size_t>(next - settings_.begin());
    request = newRequest();
    id = static_cast<std::uint8_t>(*resending_ + 1);
    value = next->value;
  }
  send_(id, value, request);
}

void EmcSettings::finishResend(Setting & s, std::size_t index)
{
  const std::string name = std::string(kNames[index]) + " = " + std::to_string(s.value);
  if (!ack_) {
    if (++s.unanswered < kTries) {return;}
    s.resend = false;
    s.problem = kNoAnswer;
    log_(s.value == 0 ? Level::kDebug : Level::kWarn, name + ": " + s.problem);
    return;
  }
  if (ack_->result == MAV_RESULT_ACCEPTED) {
    s.resend = false;
    s.problem.clear();
    s.in_use = ack_->in_use;
    log_(s.value == 0 ? Level::kDebug : Level::kInfo,
      name + ", in use: " + std::to_string(s.in_use));
    return;
  }
  s.problem = refusal(ack_->result);
  if (ack_->result == MAV_RESULT_TEMPORARILY_REJECTED) {
    s.unanswered = 0;
    if (!s.busy_logged) {log_(Level::kInfo, name + ": waiting, " + s.problem);}
    s.busy_logged = true;
    return;
  }
  s.resend = false;
  log_(s.value == 0 ? Level::kDebug : Level::kWarn, name + ": " + s.problem);
}

std::optional<DiagnosticStatus> EmcSettings::status(const std::string & hardware_id) const
{
  DiagnosticStatus out;
  out.name = hardware_id + ": EMC";
  out.hardware_id = hardware_id;
  out.level = DiagnosticStatus::WARN;
  out.message = "EMC test settings active";
  std::lock_guard<std::mutex> lk(mutex_);
  for (std::size_t i = 0; i < kCount; ++i) {
    const Setting & s = settings_[i];
    if (s.value == 0) {continue;}
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = kNames[i];
    kv.value = std::to_string(s.value) +
      (s.problem.empty() ? ", in use: " + std::to_string(s.in_use) : ", " + s.problem);
    out.values.push_back(kv);
  }
  if (out.values.empty()) {return std::nullopt;}
  return out;
}

std::uint8_t EmcSettings::newRequest()
{
  ack_.reset();
  // 0 is what a sender without request numbers gets back.
  request_ = request_ == 255 ? 1 : request_ + 1;
  return request_;
}

std::string EmcSettings::refusal(std::uint8_t result)
{
  switch (result) {
    case MAV_RESULT_TEMPORARILY_REJECTED:
      return "wheels are moving";
    case MAV_RESULT_DENIED:
      return "out of range";
    case MAV_RESULT_UNSUPPORTED:
      return "not supported by this board";
    default:
      return "refused by the MCU (MAV_RESULT " + std::to_string(result) + ")";
  }
}

}  // namespace rosbot_mavlink_bridge

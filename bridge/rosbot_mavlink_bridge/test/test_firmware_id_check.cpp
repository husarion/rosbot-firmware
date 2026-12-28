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

#include <cstring>
#include <string>

#include "rosbot_mavlink_bridge/firmware_id_check.hpp"

using rosbot_mavlink_bridge::FirmwareIdCheck;
using Verdict = FirmwareIdCheck::Verdict;
using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{

struct Hash
{
  uint8_t b[32];
  explicit Hash(uint8_t v) {std::memset(b, v, sizeof(b));}
  std::string hex() const {return FirmwareIdCheck::hex(b, sizeof(b));}
};

}  // namespace

TEST(FirmwareIdCheck, MatchingReleaseIsOfficial)
{
  FirmwareIdCheck check(Hash(0xAB).hex(), {Hash(0x11).hex()});
  EXPECT_TRUE(check.update(Hash(0xAB).b, Hash(0x11).b));
  EXPECT_EQ(check.mcu(), Verdict::kOfficial);
  EXPECT_EQ(check.powerBoard(), Verdict::kOfficial);
  EXPECT_EQ(check.status("rosbot_mcu").level, DiagnosticStatus::OK);
}

TEST(FirmwareIdCheck, ExpectationIsCaseInsensitive)
{
  std::string upper = Hash(0xAB).hex();
  for (auto & c : upper) {
    c = static_cast<char>(std::toupper(c));
                                                                 }
  FirmwareIdCheck check(upper, {});
  check.update(Hash(0xAB).b, Hash(0).b);
  EXPECT_EQ(check.mcu(), Verdict::kOfficial);
}

TEST(FirmwareIdCheck, OtherImageIsModified)
{
  FirmwareIdCheck check(Hash(0xAB).hex(), {Hash(0x11).hex()});
  check.update(Hash(0xAC).b, Hash(0x12).b);
  EXPECT_EQ(check.mcu(), Verdict::kModified);
  EXPECT_EQ(check.powerBoard(), Verdict::kModified);
  const auto s = check.status("rosbot_mcu");
  EXPECT_EQ(s.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(s.message, "MCU firmware modified");
}

TEST(FirmwareIdCheck, NoExpectationOrNoReportIsNotChecked)
{
  FirmwareIdCheck check("", {});
  check.update(Hash(0xAB).b, Hash(0x11).b);
  EXPECT_EQ(check.mcu(), Verdict::kNotChecked);
  EXPECT_EQ(check.powerBoard(), Verdict::kNotChecked);

  FirmwareIdCheck pb_list(Hash(0xAB).hex(), {Hash(0x11).hex()});
  pb_list.update(Hash(0xAB).b, Hash(0).b);  // PB firmware without the hash
  EXPECT_EQ(pb_list.powerBoard(), Verdict::kNotChecked);
  EXPECT_EQ(pb_list.powerBoardSha256(), "");
}

TEST(FirmwareIdCheck, UpdateReportsChangesOnly)
{
  FirmwareIdCheck check("", {});
  EXPECT_TRUE(check.update(Hash(1).b, Hash(0).b));
  EXPECT_FALSE(check.update(Hash(1).b, Hash(0).b));
  EXPECT_TRUE(check.update(Hash(1).b, Hash(2).b));
}

TEST(FirmwareIdCheck, UuidFormat)
{
  uint8_t id[16];
  for (int i = 0; i < 16; ++i) {
    id[i] = static_cast<uint8_t>(i);
                                                                }
  EXPECT_EQ(FirmwareIdCheck::uuid(id), "00010203-0405-0607-0809-0a0b0c0d0e0f");
}

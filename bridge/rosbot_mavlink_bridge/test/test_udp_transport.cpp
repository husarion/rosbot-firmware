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

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <string>

#include "rosbot_mavlink_bridge/transport/udp_transport.hpp"

namespace rosbot_mavlink_bridge
{
namespace
{

sockaddr_in address(const std::string & ip, std::uint16_t port)
{
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  inet_pton(AF_INET, ip.c_str(), &addr.sin_addr);
  return addr;
}

std::uint16_t freePort()
{
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in addr = address("127.0.0.1", 0);
  ::bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  socklen_t len = sizeof(addr);
  ::getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len);
  ::close(fd);
  return ntohs(addr.sin_port);
}

void sendFrom(const std::string & source_ip, std::uint16_t port, const std::string & payload)
{
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  const sockaddr_in source = address(source_ip, 0);
  ASSERT_EQ(::bind(fd, reinterpret_cast<const sockaddr *>(&source), sizeof(source)), 0);
  const sockaddr_in target = address("127.0.0.1", port);
  ASSERT_EQ(
    ::sendto(
      fd, payload.data(), payload.size(), 0,
      reinterpret_cast<const sockaddr *>(&target), sizeof(target)),
    static_cast<ssize_t>(payload.size()));
  ::close(fd);
}

class UdpTransportTest : public ::testing::Test
{
protected:
  void SetUp() override {ASSERT_TRUE(transport_.open());}

  std::string read()
  {
    std::array<std::uint8_t, 64> buf{};
    const std::size_t n = transport_.read(buf.data(), buf.size(), 200);
    return std::string(buf.begin(), buf.begin() + n);
  }

  const std::uint16_t port_ = freePort();
  UdpTransport transport_{UdpConfig{"127.0.0.1", 14555, port_}};
};

TEST_F(UdpTransportTest, ReadsDatagramFromPeer)
{
  sendFrom("127.0.0.1", port_, "mcu");
  EXPECT_EQ(read(), "mcu");
}

TEST_F(UdpTransportTest, DropsDatagramFromOtherHost)
{
  sendFrom("127.0.0.2", port_, "stranger");
  EXPECT_EQ(read(), "");
}

TEST_F(UdpTransportTest, PeerIsStillReadAfterDroppedDatagram)
{
  sendFrom("127.0.0.2", port_, "stranger");
  sendFrom("127.0.0.1", port_, "mcu");
  EXPECT_EQ(read(), "");
  EXPECT_EQ(read(), "mcu");
}

}  // namespace
}  // namespace rosbot_mavlink_bridge

// Copyright 2026 Universidad Politécnica de Madrid
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Universidad Politécnica de Madrid nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include "as2_kb_interface/kb_interface.hpp"

class KBInterfaceTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("kb_interface_test");
    kb_ = std::make_unique<as2::KBInterface>(node_.get());
    added_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "kb/add_fact", 10, [this](const std_msgs::msg::String & m) {added_.push_back(m.data);});
    removed_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "kb/remove_fact", 10, [this](const std_msgs::msg::String & m) {removed_.push_back(m.data);});
  }

  void spin_until(const std::vector<std::string> & v, size_t n)
  {
    for (int i = 0; i < 50 && v.size() < n; ++i) {
      rclcpp::spin_some(node_);
      rclcpp::sleep_for(std::chrono::milliseconds(20));
    }
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<as2::KBInterface> kb_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr added_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr removed_sub_;
  std::vector<std::string> added_;
  std::vector<std::string> removed_;
};

TEST_F(KBInterfaceTest, AddFactPublishesTriple)
{
  rclcpp::sleep_for(std::chrono::milliseconds(200));  // let pub/sub match
  kb_->add_fact("wp_1", "assignedTo", "drone0");
  spin_until(added_, 1);
  ASSERT_EQ(added_.size(), 1u);
  EXPECT_EQ(added_[0], "wp_1 assignedTo drone0");
}

TEST_F(KBInterfaceTest, AddFactsPublishesOneMessage)
{
  rclcpp::sleep_for(std::chrono::milliseconds(200));
  kb_->add_facts({{"wp_1", "xCoord", "\"1.0\""}, {"wp_1", "yCoord", "\"2.0\""}});
  spin_until(added_, 1);
  ASSERT_EQ(added_.size(), 1u);
  EXPECT_EQ(added_[0], "wp_1 xCoord \"1.0\"\nwp_1 yCoord \"2.0\"");
}

TEST_F(KBInterfaceTest, RemoveFactPublishesTriple)
{
  rclcpp::sleep_for(std::chrono::milliseconds(200));
  kb_->remove_fact("drone0", "auctionStatus", "started");
  spin_until(removed_, 1);
  ASSERT_EQ(removed_.size(), 1u);
  EXPECT_EQ(removed_[0], "drone0 auctionStatus started");
}

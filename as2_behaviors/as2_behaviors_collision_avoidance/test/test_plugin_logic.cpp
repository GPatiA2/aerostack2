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

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "as2_behaviors_collision_avoidance/collision_avoidance_base.hpp"
#include "as2_behaviors_collision_avoidance/pairwise_path_lock_plugin.hpp"
#include "as2_behaviors_collision_avoidance/path_geometry.hpp"

// Helper to build a path with PoseStampedWithID elements
static std::vector<as2_msgs::msg::PoseStampedWithID> make_path(
  double x0, double y0, double x1, double y1, const std::string & id_prefix = "p")
{
  std::vector<as2_msgs::msg::PoseStampedWithID> path;
  as2_msgs::msg::PoseStampedWithID p0, p1;
  p0.id = id_prefix + "0";
  p0.pose.pose.position.x = x0;
  p0.pose.pose.position.y = y0;
  p1.id = id_prefix + "1";
  p1.pose.pose.position.x = x1;
  p1.pose.pose.position.y = y1;
  path.push_back(p0);
  path.push_back(p1);
  return path;
}

// Basic placeholder test to verify the plugin can be linked
TEST(PluginLogic, BasicCompile)
{
  // This test verifies that the plugin headers compile correctly
  // and basic path geometry functions work.
  auto path_a = make_path(0, 0, 1, 0);
  auto path_b = make_path(0, 2, 1, 2);
  double dist = path_geometry::min_polyline_distance(path_a, path_b);
  EXPECT_NEAR(dist, 2.0, 1e-9);
}

// Test that paths don't conflict when far apart
TEST(PluginLogic, NonConflictingPaths)
{
  auto path_a = make_path(0, 0, 1, 0, "a");
  auto path_b = make_path(0, 5, 1, 5, "b");
  double dist = path_geometry::min_polyline_distance(path_a, path_b);
  // Minimum distance should be 5 (y-axis separation)
  EXPECT_NEAR(dist, 5.0, 1e-9);
}

// Test that crossing paths have zero distance
TEST(PluginLogic, CrossingPaths)
{
  auto path_a = make_path(-1, 0, 1, 0, "a");
  auto path_b = make_path(0, -1, 0, 1, "b");
  double dist = path_geometry::min_polyline_distance(path_a, path_b);
  EXPECT_NEAR(dist, 0.0, 1e-9);
}

// Records the lock requests the plugin sends instead of forwarding them.
class RecordingPlugin : public pairwise_path_lock_plugin::Plugin
{
public:
  std::vector<std::string> requested;

  using pairwise_path_lock_plugin::Plugin::resend_pending;

protected:
  void send_request(const pairwise_path_lock_plugin::Request &, const std::string & peer) override
  {
    requested.push_back(peer);
  }
};

class PathLockResend : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("path_lock_resend_test");
    plugin_.initialize(node_.get(), nullptr, "drone0");
    plugin_.start_acquisition(make_path(0, 0, 1, 0), {"drone1", "drone2"}, 7, 1.5);
    plugin_.requested.clear();
    start_ = std::chrono::steady_clock::now();
  }

  void grant_from(const std::string & peer)
  {
    as2_msgs::msg::CAPathLockGrant g;
    g.granter_id = peer;
    g.requester_id = "drone0";
    g.req_id = 7;
    plugin_.on_grant(g, peer);
  }

  std::shared_ptr<rclcpp::Node> node_;
  RecordingPlugin plugin_;
  std::chrono::steady_clock::time_point start_;
};

// A request lost on its way to one peer (or a lost grant) must not leave the
// requester waiting forever: it is sent again to the peers that have not granted.
TEST_F(PathLockResend, ResendsOnlyToPeersWithoutGrant)
{
  grant_from("drone1");
  plugin_.resend_pending(start_ + std::chrono::seconds(6));
  EXPECT_EQ(plugin_.requested, std::vector<std::string>{"drone2"});
  EXPECT_FALSE(plugin_.status().lock_held);

  grant_from("drone2");
  EXPECT_TRUE(plugin_.status().lock_held);
}

TEST_F(PathLockResend, WaitsBeforeResending)
{
  plugin_.resend_pending(start_ + std::chrono::seconds(1));
  EXPECT_TRUE(plugin_.requested.empty());
}

TEST_F(PathLockResend, NoResendOnceHolding)
{
  grant_from("drone1");
  grant_from("drone2");
  plugin_.resend_pending(start_ + std::chrono::seconds(6));
  EXPECT_TRUE(plugin_.requested.empty());
}

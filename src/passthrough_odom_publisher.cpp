// Copyright 2026 Thornbots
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

// Navigation adds the referee team start to zero-origin, field-aligned odometry.
// Publish that navigation pose as nav_odom; the raw /odom stream stays untouched.
#include <algorithm>
#include <iterator>
#include <memory>
#include <string>
#include <utility>

#include "dji_serial_bridge/msg/ref_sys_status.hpp"
#include "sentry_localization/navigation_offset.hpp"
#include "sentry_localization/scan_anchor.hpp"
#include "rclcpp/rclcpp.hpp"

class PassthroughOdomPublisher : public rclcpp::Node
{
public:
  PassthroughOdomPublisher()
  : Node("passthrough_odom_publisher"),
    offset_(
      {declare_parameter<double>("red_start_x"), declare_parameter<double>("red_start_y"),
        declare_parameter<double>("blue_start_x"), declare_parameter<double>("blue_start_y")},
      declare_parameter("require_team", true),
      declare_parameter("explicit_team", std::string("")))
  {
    // Seconds from the input's stamp to when its pose was true; see README.md (ekf.yaml).
    const auto stamp_offset =
      rclcpp::Duration::from_seconds(declare_parameter("stamp_offset_s", 0.0));
    navigation_frame_ = declare_parameter("navigation_frame", std::string("nav_odom"));
    pub_ = create_publisher<nav_msgs::msg::Odometry>("/localization/odom", 10);
    team_sub_ = create_subscription<dji_serial_bridge::msg::RefSysStatus>(
      "/dji_serial_bridge/ref_sys", rclcpp::SensorDataQoS(),
      [this](dji_serial_bridge::msg::RefSysStatus::ConstSharedPtr msg) {
        offset_.observe(msg->robot_id, msg->is_on_blue_team);
      });
    // Set for rf2o's odometry on the robot: continue the running navigation pose instead of
    // adding the team start, so neither an rf2o restart nor our own moves it. See ScanAnchor.
    // The topic has its own name because the launch remaps our output's.
    if (declare_parameter("continue_navigation", false)) {
      anchor_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/localization/anchor_odom", 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          anchor_.add_navigation(*msg);
        });
      sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, [this, stamp_offset](
          nav_msgs::msg::Odometry::UniquePtr msg, const rclcpp::MessageInfo & info) {
          // Age counts from the scan; the anchor looks up navigation when the pose was true.
          const rclcpp::Time stamp(msg->header.stamp);
          const double age = (now() - stamp).seconds();
          msg->header.stamp = stamp + stamp_offset;
          anchored_callback(*msg, age, info);
        });
      return;
    }
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this, stamp_offset](nav_msgs::msg::Odometry::UniquePtr msg) {
        auto navigation = offset_.apply(*msg, navigation_frame_);
        if (navigation) {
          navigation->header.stamp = rclcpp::Time(navigation->header.stamp) + stamp_offset;
          pub_->publish(*navigation);
        } else if (offset_.displaced()) {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 15000,
            "NAVIGATION UNAVAILABLE: %s is more than 0.3 m from zero, so the field position is "
            "unknown", sub_->get_topic_name());
        }
      });
  }

private:
  void anchored_callback(
    const nav_msgs::msg::Odometry & msg, double age, const rclcpp::MessageInfo & info)
  {
    sentry_localization::ScanAnchor::Source source{};
    const auto & gid = info.get_rmw_message_info().publisher_gid.data;
    std::copy_n(std::begin(gid), std::min(source.size(), std::size(gid)), source.begin());
    const auto navigation = anchor_.apply(msg, source, navigation_frame_, age);
    if (!navigation) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 15000,
        "Withholding %s (%.2f s old): it needs to be under %.1f s old, with %s at its stamp to "
        "continue from", sub_->get_topic_name(), age, sentry_localization::ScanAnchor::kMaxFirstAge,
        anchor_sub_->get_topic_name());
      return;
    }
    if (source != logged_source_) {
      logged_source_ = source;
      RCLCPP_INFO(get_logger(), "Continuing navigation with %s offset by (%.3f, %.3f)",
        sub_->get_topic_name(), anchor_.x(), anchor_.y());
    }
    pub_->publish(*navigation);
  }

  sentry_localization::NavigationOffset offset_;
  sentry_localization::ScanAnchor anchor_;
  sentry_localization::ScanAnchor::Source logged_source_{};
  std::string navigation_frame_;
  rclcpp::Subscription<dji_serial_bridge::msg::RefSysStatus>::SharedPtr team_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_, anchor_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PassthroughOdomPublisher>());
  rclcpp::shutdown();
  return 0;
}

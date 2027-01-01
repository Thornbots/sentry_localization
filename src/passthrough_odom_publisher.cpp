// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include <algorithm>
#include <iterator>
#include <memory>
#include <optional>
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
    const auto stamp_offset =
      rclcpp::Duration::from_seconds(declare_parameter("stamp_offset_s", 0.0));
    navigation_frame_ = declare_parameter("navigation_frame", std::string("nav_odom"));
    pub_ = create_publisher<nav_msgs::msg::Odometry>("/localization/odom", 10);
    team_sub_ = create_subscription<dji_serial_bridge::msg::RefSysStatus>(
      "/dji_serial_bridge/ref_sys", rclcpp::SensorDataQoS(),
      [this](dji_serial_bridge::msg::RefSysStatus::ConstSharedPtr msg) {
        offset_.observe(msg->robot_id, msg->is_on_blue_team);
      });
    // Not /localization/odom: launch remaps that name to this node's output.
    if (declare_parameter("continue_navigation", false)) {
      anchor_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/localization/anchor_odom", 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          anchor_.add_navigation(*msg);
          if (waiting_) {retry();}
        });
      sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, [this, stamp_offset](
          nav_msgs::msg::Odometry::UniquePtr msg, const rclcpp::MessageInfo & info) {
          // Age counts from the scan; the anchor looks up navigation when the pose was true.
          const rclcpp::Time scan_stamp(msg->header.stamp, get_clock()->get_clock_type());
          msg->header.stamp = scan_stamp + stamp_offset;
          ScanAnchor::Source source{};
          const auto & gid = info.get_rmw_message_info().publisher_gid.data;
          std::copy_n(std::begin(gid), std::min(source.size(), std::size(gid)), source.begin());
          anchored_callback({*msg, scan_stamp, source});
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
  using ScanAnchor = sentry_localization::ScanAnchor;
  struct Scan
  {
    nav_msgs::msg::Odometry odom;
    rclcpp::Time stamp;  // the scan's own, without stamp_offset_s
    ScanAnchor::Source source;
  };

  void anchored_callback(const Scan & scan)
  {
    waiting_.reset();
    if (publish_anchored(scan)) {return;}
    // A scan often arrives before the navigation output that covers it. In step with the filter
    // every scan does, so dropping it here would withhold them all.
    waiting_ = scan;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 15000,
      "Withholding %s (%.2f s old): it needs to be under %.1f s old, with %s at its stamp to "
      "continue from", sub_->get_topic_name(), (now() - scan.stamp).seconds(),
      ScanAnchor::kMaxFirstAge, anchor_sub_->get_topic_name());
  }

  void retry()
  {
    if (publish_anchored(*waiting_)) {waiting_.reset();}
  }

  bool publish_anchored(const Scan & scan)
  {
    const auto navigation = anchor_.apply(
      scan.odom, scan.source, navigation_frame_, (now() - scan.stamp).seconds());
    if (!navigation) {return false;}
    if (scan.source != logged_source_) {
      logged_source_ = scan.source;
      RCLCPP_INFO(get_logger(), "Continuing navigation with %s offset by (%.3f, %.3f)",
        sub_->get_topic_name(), anchor_.x(), anchor_.y());
    }
    pub_->publish(*navigation);
    return true;
  }

  sentry_localization::NavigationOffset offset_;
  ScanAnchor anchor_;
  ScanAnchor::Source logged_source_{};
  std::optional<Scan> waiting_;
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

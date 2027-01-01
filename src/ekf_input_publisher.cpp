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
#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "sentry_localization/ekf_input.hpp"

class EkfInputPublisher : public rclcpp::Node
{
public:
  EkfInputPublisher()
  : Node("ekf_input_publisher")
  {
    navigation_frame_ = declare_parameter("navigation_frame", std::string("nav_odom"));
    pub_ = create_publisher<nav_msgs::msg::Odometry>("/localization/ekf_input", 10);
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr raw) {
        pub_->publish(sentry_localization::ekf_input(*raw, navigation_frame_));
      });
  }

private:
  std::string navigation_frame_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EkfInputPublisher>());
  rclcpp::shutdown();
  return 0;
}

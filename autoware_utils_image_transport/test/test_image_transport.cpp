// Copyright 2026 The Autoware Contributors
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

#include "autoware_utils_image_transport/image_transport.hpp"

#include <sensor_msgs/msg/image.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <memory>

namespace
{
using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;
using Image = sensor_msgs::msg::Image;

class ImageTransportTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("image_transport_test");
};

TEST_F(ImageTransportTest, DefaultPublisher)
{
  auto publisher = autoware_utils_image_transport::create_publisher(*node, "~/image");
  EXPECT_EQ(publisher.getTopic(), "/image_transport_test/image");
}

TEST_F(ImageTransportTest, RawImageDelivery)
{
  const rclcpp::SensorDataQoS qos;
  auto publisher = autoware_utils_image_transport::create_publisher(*node, "~/raw_image", qos);
  bool received = false;
  bool filtered = false;
  rclcpp::SubscriptionOptions options;
  options.callback_group =
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto subscriber = autoware_utils_image_transport::create_subscription(
    *node, "~/raw_image", [&](const Image::ConstSharedPtr & msg) { received = msg->width == 42; },
    "raw", qos, options);

  image_transport::SubscriberFilter filter;
  auto discovered = qos;
  discovered.get_rmw_qos_profile().history = RMW_QOS_POLICY_HISTORY_UNKNOWN;
  autoware_utils_image_transport::subscribe(*node, filter, "~/raw_image", "raw", discovered);
  filter.registerCallback([&](const Image::ConstSharedPtr & msg) { filtered = msg->width == 42; });

  Image image;
  image.width = 42;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while ((!received || !filtered) && std::chrono::steady_clock::now() < deadline) {
    publisher.publish(image);
    executor.spin_once(50ms);
    executor.spin_some();
  }
  EXPECT_TRUE(received);
  EXPECT_TRUE(filtered);
}
}  // namespace

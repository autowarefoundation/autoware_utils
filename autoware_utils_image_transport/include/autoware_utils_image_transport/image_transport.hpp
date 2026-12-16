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

#ifndef AUTOWARE_UTILS_IMAGE_TRANSPORT__IMAGE_TRANSPORT_HPP_
#define AUTOWARE_UTILS_IMAGE_TRANSPORT__IMAGE_TRANSPORT_HPP_

#include <image_transport/image_transport.hpp>
#include <image_transport/subscriber_filter.hpp>
#include <rclcpp/rclcpp.hpp>

#include <rmw/qos_profiles.h>

#include <string>
#include <type_traits>

namespace autoware_utils_image_transport
{

// Lyrical accepts node interfaces and rclcpp::QoS. Humble and Jazzy require a node pointer
// and an RMW profile. Probe each call separately so backports select the available overload.
template <typename NodeT>
image_transport::Publisher create_publisher(
  NodeT & node, const std::string & topic,
  const rclcpp::QoS & qos = rclcpp::QoS{
    rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default)})
{
  auto accepts_qos =
    [](auto && n) -> std::void_t<decltype(image_transport::create_publisher(n, topic, qos))> {};
  if constexpr (std::is_invocable_v<decltype(accepts_qos), NodeT &>) {
    return image_transport::create_publisher(node, topic, qos);
  } else {
    return image_transport::create_publisher(&node, topic, qos.get_rmw_qos_profile());
  }
}

template <typename NodeT>
image_transport::Subscriber create_subscription(
  NodeT & node, const std::string & topic, const image_transport::Subscriber::Callback & callback,
  const std::string & transport, const rclcpp::QoS & qos,
  const rclcpp::SubscriptionOptions & options = rclcpp::SubscriptionOptions{})
{
  auto accepts_qos = [](auto && n) -> std::void_t<decltype(image_transport::create_subscription(
                                     n, topic, callback, transport, qos, options))> {};
  if constexpr (std::is_invocable_v<decltype(accepts_qos), NodeT &>) {
    return image_transport::create_subscription(node, topic, callback, transport, qos, options);
  } else {
    return image_transport::create_subscription(
      &node, topic, callback, transport, qos.get_rmw_qos_profile(), options);
  }
}

template <typename NodeT>
void subscribe(
  NodeT & node, image_transport::SubscriberFilter & subscriber, const std::string & topic,
  const std::string & transport, const rclcpp::QoS & qos)
{
  auto accepts_qos =
    [](auto && n) -> std::void_t<decltype(subscriber.subscribe(n, topic, transport, qos))> {};
  if constexpr (std::is_invocable_v<decltype(accepts_qos), NodeT &>) {
    // Discovery can report unknown history. Keep the legacy SubscriberFilter conversion.
    const auto & profile = qos.get_rmw_qos_profile();
    subscriber.subscribe(
      node, topic, transport, rclcpp::QoS{rclcpp::QoSInitialization::from_rmw(profile), profile});
  } else {
    subscriber.subscribe(&node, topic, transport, qos.get_rmw_qos_profile());
  }
}

}  // namespace autoware_utils_image_transport

#endif  // AUTOWARE_UTILS_IMAGE_TRANSPORT__IMAGE_TRANSPORT_HPP_

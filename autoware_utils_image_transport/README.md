# autoware_utils_image_transport

Use these header-only helpers to publish and subscribe to images across ROS 2 distributions. Each helper tests the available `image_transport` overload at compile time. Humble and Jazzy take a node pointer and an RMW QoS profile. Lyrical takes node interfaces and `rclcpp::QoS`.

## Usage

Include `autoware_utils_image_transport/image_transport.hpp`. Pass a node by reference and keep the returned publisher and subscriber alive.

```cpp
namespace transport = autoware_utils_image_transport;

const rclcpp::SensorDataQoS qos;
auto publisher = transport::create_publisher(node, "image", qos);
auto subscriber = transport::create_subscription(node, "image", callback, "raw", qos);

image_transport::SubscriberFilter filter;
transport::subscribe(node, filter, "image", "raw", qos);
```

Omit the publisher QoS to use the default RMW profile. Pass subscription options as the last argument to `create_subscription` to select a callback group.

The filter helper preserves the history and depth conversion used by the old `SubscriberFilter` API. This matters when discovery reports an unknown history policy.

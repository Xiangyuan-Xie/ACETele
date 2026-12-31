// SPDX-License-Identifier: Apache-2.0
#include "controller.hpp"
#include <acetele_interfaces/srv/d1_control.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace d1 {
void serve_ros(Controller &controller, const std::string &ns) {
    using Service = acetele_interfaces::srv::D1Control;
    using Message = std_msgs::msg::String;
    rclcpp::init(0, nullptr);
    auto node = std::make_shared<rclcpp::Node>("controller", ns);
    auto service = node->create_service<Service>(
        "control",
        [&controller](Service::Request::SharedPtr request, Service::Response::SharedPtr response) {
            response->response = controller.handle(request->request, now_ns());
        });
    auto state = node->create_publisher<Message>("state", 1);
    auto command = node->create_subscription<Message>(
        "command", 1, [&controller, state](Message::ConstSharedPtr message) {
            Message reply;
            reply.data = controller.handle(message->data, now_ns());
            state->publish(reply);
        });
    auto timer = node->create_wall_timer(std::chrono::milliseconds(5),
                                         [&controller]() { controller.tick(now_ns()); });
    rclcpp::spin(node);
    rclcpp::shutdown();
}
} // namespace d1

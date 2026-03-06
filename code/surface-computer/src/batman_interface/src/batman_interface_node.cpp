// Copyright 2024 Batman ROV Project

#include "batman_interface/batman_interface_component.hpp"
#include <rclcpp/rclcpp.hpp>
#include <memory>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::executors::SingleThreadedExecutor exec{};
    auto options = rclcpp::NodeOptions{};
    auto batman_comp = std::make_shared<batman::BatmanInterfaceComponent>(options);

    exec.add_node(batman_comp);
    exec.spin();

    rclcpp::shutdown();

    return 0;
}

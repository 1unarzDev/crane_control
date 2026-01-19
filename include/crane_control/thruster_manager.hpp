#ifndef CRANE_CONTROL_THRUSTER_MANAGER_HPP
#define CRANE_CONTROL_THRUSTER_MANAGER_HPP

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <mavros_msgs/msg/override_rc_in.hpp>
#include "thruster_model.hpp"
#include "thruster_allocator.hpp"

namespace crane_control
{

class ThrusterManager : public rclcpp::Node
{
public:
    ThrusterManager();

private:
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

    ThrusterModel model_;
    ThrusterAllocator allocator_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Publisher<mavros_msgs::msg::OverrideRCIn>::SharedPtr rc_pub_;
};

}

#endif
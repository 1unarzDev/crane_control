#include <crane_control/thruster_manager.hpp>

namespace crane_control
{

ThrusterManager::ThrusterManager() : Node("thruster_manager")
{
    // get URDF
    auto urdf_param = this->declare_parameter<std::string>("robot_description", "");
    if (!model_.loadURDF(urdf_param)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load URDF");
        throw std::runtime_error("Failed to load URDF");
    }

    allocator_.setThrusters(model_.getThrusters());

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&ThrusterManager::cmdVelCallback, this, std::placeholders::_1)
    );

    rc_pub_ = this->create_publisher<mavros_msgs::msg::OverrideRCIn>(
        "/mavros/rc/override", 10
    );
}

void ThrusterManager::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    double vx = msg->linear.x;
    double vy = msg->linear.y;
    double wz = msg->angular.z;

    auto thrusts = allocator_.allocate(vx, vy, wz, 1000.0); // example max thrust

    mavros_msgs::msg::OverrideRCIn rc_msg;
    rc_msg.channels.fill(0);

    // Map thrusts to channels (example, assumes max 8 channels)
    for (size_t i = 0; i < thrusts.size() && i < rc_msg.channels.size(); ++i) {
        rc_msg.channels[i] = static_cast<uint16_t>(1500 + thrusts[i]);
    }

    rc_pub_->publish(rc_msg);
}

}
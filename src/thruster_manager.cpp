#include <crane_control/thruster_manager.hpp>
#include <yaml-cpp/yaml.h>

namespace crane_control
{

ThrusterManager::ThrusterManager(const rclcpp::NodeOptions & options)
: Node("thruster_manager", options)
{
    RCLCPP_INFO(this->get_logger(), "Starting thruster manager node...");

    // Load continuous
    auto urdf_param = this->declare_parameter<std::string>("robot_description", "");
    if (!model_.loadURDF(urdf_param)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load URDF");
        throw std::runtime_error("Failed to load URDF");
    }

    allocator_.setThrusters(model_.getThrusters());

    loadThrustPWMMaps();

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&ThrusterManager::cmdVelCallback, this, std::placeholders::_1)
    );

    RCLCPP_INFO(this->get_logger(), "Subscribed to /cmd_vel!");

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10,
        std::bind(&ThrusterManager::odomCallback, this, std::placeholders::_1)
    );

    RCLCPP_INFO(this->get_logger(), "Subscribed to /odom!");

    rc_pub_ = this->create_publisher<mavros_msgs::msg::OverrideRCIn>(
        "/mavros/rc/override", 10
    );

    RCLCPP_INFO(this->get_logger(), "Publishing thruster outputs to /mavros/rc/override!");
}

void ThrusterManager::loadThrustPWMMaps()
{
    auto yaml_path = this->declare_parameter<std::string>(
        "thruster_map", ""
    );

    YAML::Node config = YAML::LoadFile(yaml_path);
    const auto& thrusters = allocator_.getThrusters();

    thrust_to_pwm_.resize(thrusters.size());
    min_thrust_.resize(thrusters.size());
    max_thrust_.resize(thrusters.size());

    for (size_t i = 0; i < thrusters.size(); ++i) {
        const std::string& link_name = thrusters[i].link_name;

        if (!config[link_name]) {
            throw std::runtime_error("PWM map missing thruster: " + link_name);
        }

        std::vector<std::pair<double,uint16_t>> map;

        for (auto node : config[link_name]) {
            double thrust = node[0].as<double>();
            uint16_t pwm = node[1].as<uint16_t>();
            map.emplace_back(thrust, pwm);
        }

        if (map.empty()) throw std::runtime_error("Empty PWM map for thruster: " + link_name);

        thrust_to_pwm_[i] = map;
        min_thrust_[i] = map.front().first;
        max_thrust_[i] = map.back().first;
        
        // RCLCPP_INFO(this->get_logger(), "thruster[%ld] min: %f, max: %f", i, min_thrust_[i], max_thrust_[i]);
    }
}

void ThrusterManager::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    // Current body velocities
    Eigen::VectorXd v_cur;
    if (mode_ == AllocationMode::TWIST_2D) {
        v_cur.resize(3);
        v_cur << msg->twist.twist.linear.x,
                 msg->twist.twist.linear.y,
                 msg->twist.twist.angular.z;
    } else {
        v_cur.resize(6);
        v_cur << msg->twist.twist.linear.x,
                 msg->twist.twist.linear.y,
                 msg->twist.twist.linear.z,
                 msg->twist.twist.angular.x,
                 msg->twist.twist.angular.y,
                 msg->twist.twist.angular.z;
    }
    current_velocity_ = v_cur;
}

void ThrusterManager::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    Eigen::VectorXd v_des;
    if (mode_ == AllocationMode::TWIST_2D) {
        v_des.resize(3);
        v_des << msg->linear.x, msg->linear.y, msg->angular.z;

        // RCLCPP_INFO(this->get_logger(), "Forces: %f, %f, %f", msg->linear.x, msg->linear.y, msg->angular.z);
    } else {
        v_des.resize(6);
        v_des << msg->linear.x, msg->linear.y, msg->linear.z,
                 msg->angular.x, msg->angular.y, msg->angular.z;
    }

    // Compute desired wrench using vehicle dynamics
    Eigen::VectorXd desired_wrench;
    if (mode_ == AllocationMode::TWIST_2D)
        desired_wrench = model_.wrenchFromTwist2D(v_des, current_velocity_);
    else
        desired_wrench = model_.wrenchFromTwist3D(v_des, current_velocity_);

    // Compute thruster forces
    auto thrusts = allocator_.allocate(
        desired_wrench,
        mode_,
        min_thrust_,
        max_thrust_ 
    );

    // Map to PWM
    mavros_msgs::msg::OverrideRCIn rc_msg;
    rc_msg.channels.fill(0);

    for (size_t i = 0; i < thrusts.size() && i < rc_msg.channels.size(); ++i) {
        rc_msg.channels[i] = thrustToPWM(i, thrusts[i]);
        // RCLCPP_INFO(this->get_logger(), "Thruster [%ld] %f", i, thrusts[i]);
    }

    rc_pub_->publish(rc_msg);
}

uint16_t ThrusterManager::thrustToPWM(size_t thruster_idx, double thrust)
{
    const auto& map = thrust_to_pwm_[thruster_idx];

    if (thrust <= map.front().first) return map.front().second;
    if (thrust >= map.back().first) return map.back().second;

    for (size_t j = 1; j < map.size(); ++j) {
        if (thrust < map[j].first) {
            double t0 = map[j-1].first, t1 = map[j].first;
            uint16_t p0 = map[j-1].second, p1 = map[j].second;
            return static_cast<uint16_t>(p0 + (thrust - t0) * (p1 - p0) / (t1 - t0));
        }
    }

    return map.back().second;
}

}

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(crane_control::ThrusterManager)
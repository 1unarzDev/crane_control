#ifndef CRANE_CONTROL_THRUSTER_MANAGER_HPP
#define CRANE_CONTROL_THRUSTER_MANAGER_HPP

#include <string>
#include <vector>
#include <stdexcept>
#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <mavros_msgs/msg/override_rc_in.hpp>

#include <crane_control/thruster_allocator.hpp>
#include <crane_control/thruster_model.hpp>

#include <realtime_tools/realtime_publisher.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>

namespace crane_control
{

class ThrusterManager : public rclcpp::Node
{
public:
    explicit ThrusterManager(const rclcpp::NodeOptions & options);
    ~ThrusterManager();

    void setAllocationMode(AllocationMode mode) { mode_ = mode; }

    struct ThrusterRCConfig
    {
      int channel;
      int neutral_pwm = 1500;
    };
    
    std::vector<ThrusterRCConfig> rc_configs_;
    
    bool rc_active_{false};
    int max_retries_{5};

private:
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

    void loadThrustPWMMaps(std::string yaml_path);

    uint16_t thrustToPWM(size_t thruster_idx, double thrust);

    void enablePassthrough();
    void stopThrusters();

    ThrusterModel model_;
    ThrusterAllocator allocator_;

    AllocationMode mode_{AllocationMode::TWIST_2D};

    Eigen::VectorXd current_velocity_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

    std::shared_ptr<rclcpp::Node> mavros_node_;
    std::shared_ptr<rclcpp::Client<rcl_interfaces::srv::SetParameters>> set_params_client_;
    std::unique_ptr<
      realtime_tools::RealtimePublisher<mavros_msgs::msg::OverrideRCIn>
    > rt_override_rc_pub_;

    std::vector<std::vector<std::pair<double, uint16_t>>> thrust_to_pwm_;

    std::vector<double> min_thrust_;
    std::vector<double> max_thrust_;
};

}

#endif

#ifndef CRANE_CONTROL_ACTUATOR_ALLOCATOR_HPP
#define CRANE_CONTROL_ACTUATOR_ALLOCATOR_HPP

#include <rclcpp/node.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <Eigen/Core>
#include "thruster_model.hpp"

namespace crane_control
{

class ThrusterAllocator
{

public:
    ThrusterAllocator() = default;
    void setThrusters(const std::vector<Thruster>& thrusters) { thrusters_ = thrusters; }

    std::vector<double> allocate(double vx, double vy, double wz, double max_thrust=1.0) const;

private:
    std::vector<Thruster> thrusters_;
};

}

#endif
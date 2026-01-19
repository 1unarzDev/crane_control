#ifndef CRANE_CONTROL_ACTUATOR_ALLOCATOR_HPP
#define CRANE_CONTROL_ACTUATOR_ALLOCATOR_HPP

#include <rclcpp/node.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <Eigen/Core>
#include <Eigen/SVD>
#include "thruster_model.hpp"

namespace crane_control
{

enum class AllocationMode
{
    TWIST_2D,    // vx, vy, wz
    WRENCH_3D    // fx, fy, fz, tx, ty, tz
};

class ThrusterAllocator
{

public:
    ThrusterAllocator() = default;
    void setThrusters(const std::vector<Thruster>& thrusters) { thrusters_ = thrusters; }


    std::vector<double> allocate(
        const Eigen::VectorXd& desired,
        AllocationMode mode,
        const std::vector<double>& min_thrusts,
        const std::vector<double>& max_thrusts) const;
    
    const std::vector<Thruster> getThrusters() const; 

private:
    std::vector<Thruster> thrusters_;

    static Eigen::MatrixXd pseudoInverse(
        const Eigen::MatrixXd& A,
        double tolerance);

};

}

#endif
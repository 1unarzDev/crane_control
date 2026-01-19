#ifndef CRANE_CONTROL_THRUSTER_MODEL_HPP
#define CRANE_CONTROL_THRUSTER_MODEL_HPP

#include <string>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <urdf/model.h>

namespace crane_control
{

struct Thruster
{
    std::string joint_name;
    std::string link_name;
    Eigen::Vector3d axis;     // Unit vector
    Eigen::Vector3d position; // meters (body frame)
};

class ThrusterModel
{
public:
    ThrusterModel() = default;

    bool loadURDF(
        const std::string& urdf_xml,
        const std::string& base_link = "base_link");

    // Geometry
    const std::vector<Thruster>& getThrusters() const { return thrusters_; }

    // Inertial properties
    double mass() const { return mass_; }
    const Eigen::Matrix3d& inertia() const { return inertia_; }

    // 2D planar velocity → wrench [fx, fy, tz]
    Eigen::Vector3d wrenchFromTwist2D(
        const Eigen::Vector3d& v_des,
        const Eigen::Vector3d& v_cur) const;

    // 3D velocity → wrench [fx, fy, fz, tx, ty, tz]
    Eigen::VectorXd wrenchFromTwist3D(
        const Eigen::VectorXd& v_des,
        const Eigen::VectorXd& v_cur) const;

    // Optional damping configuration
    void setLinearDamping(const Eigen::Vector3d& d) { linear_damping_2d_ = d; }
    void setAngularDamping(double d) { angular_damping_z_ = d; }

    void setLinearDamping3D(const Eigen::Vector3d& d) { linear_damping_3d_ = d; }
    void setAngularDamping3D(const Eigen::Vector3d& d) { angular_damping_3d_ = d; }

private:
    bool loadInertialFromURDF(
        const urdf::Model& model,
        const std::string& base_link);

private:
    std::vector<Thruster> thrusters_;

    // Rigid-body properties
    double mass_{0.0};
    Eigen::Matrix3d inertia_{Eigen::Matrix3d::Zero()};

    // Damping (very important in water)
    Eigen::Vector3d linear_damping_2d_{Eigen::Vector3d::Zero()};
    double angular_damping_z_{0.0};

    Eigen::Vector3d linear_damping_3d_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_damping_3d_{Eigen::Vector3d::Zero()};
};

} // namespace crane_control

#endif
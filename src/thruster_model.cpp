#include <crane_control/thruster_model.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/tree.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <Eigen/Geometry>
#include <tinyxml2.h>
#include <rclcpp/rclcpp.hpp>

namespace crane_control
{

bool ThrusterModel::loadURDF(const std::string &urdf_path, const std::string &base_link)
{
    urdf::Model model;
    if (!model.initFile(urdf_path)) {
        RCLCPP_ERROR(rclcpp::get_logger("ThrusterModel"), "Failed to parse URDF");
        return false;
    }

    KDL::Tree tree;
    if (!kdl_parser::treeFromUrdfModel(model, tree)) {
        RCLCPP_ERROR(rclcpp::get_logger("ThrusterModel"), "Failed to build KDL tree");
        return false;
    }

    thrusters_.clear();

    for (auto const& [name, joint] : model.joints_) {
        if (joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::CONTINUOUS)
            continue;

        // position of joint in base link
        KDL::Chain chain;
        if (!tree.getChain(base_link, joint->child_link_name, chain))
            continue;

        KDL::ChainFkSolverPos_recursive solver(chain);
        KDL::JntArray q(chain.getNrOfJoints());
        KDL::Frame frame;
        solver.JntToCart(q, frame);

        Thruster t;
        t.joint_name = joint->name;
        t.link_name = joint->child_link_name;
        t.axis = Eigen::Vector3d(joint->axis.x, joint->axis.y, joint->axis.z);
        t.position = Eigen::Vector3d(frame.p[0], frame.p[1], frame.p[2]);

        thrusters_.push_back(t);
    }

    return !thrusters_.empty();
}

bool ThrusterModel::loadInertialFromURDF(
    const urdf::Model& model,
    const std::string& base_link)
{
    auto link = model.getLink(base_link);
    if (!link || !link->inertial)
        return false;

    mass_ = link->inertial->mass;

    inertia_ <<
        link->inertial->ixx, link->inertial->ixy, link->inertial->ixz,
        link->inertial->ixy, link->inertial->iyy, link->inertial->iyz,
        link->inertial->ixz, link->inertial->iyz, link->inertial->izz;

    return true;
}

Eigen::Vector3d ThrusterModel::wrenchFromTwist2D(
    const Eigen::Vector3d& v_des,
    const Eigen::Vector3d& v_cur) const
{
    Eigen::Vector3d v_err = v_des - v_cur;

    Eigen::Vector3d wrench;
    wrench.x() = mass_ * v_err.x() - linear_damping_2d_.x() * v_cur.x();
    wrench.y() = mass_ * v_err.y() - linear_damping_2d_.y() * v_cur.y();
    wrench.z() = inertia_(2,2) * v_err.z() - angular_damping_z_ * v_cur.z();

    return wrench;
}

Eigen::VectorXd ThrusterModel::wrenchFromTwist3D(
    const Eigen::VectorXd& v_des,
    const Eigen::VectorXd& v_cur) const
{
    Eigen::VectorXd wrench(6);
    Eigen::Vector3d v_err_lin = v_des.head<3>() - v_cur.head<3>();
    Eigen::Vector3d v_err_ang = v_des.tail<3>() - v_cur.tail<3>();

    // Linear forces
    wrench.head<3>() =
        mass_ * v_err_lin - linear_damping_3d_.cwiseProduct(v_cur.head<3>());

    // Angular torques
    wrench.tail<3>() =
        inertia_ * v_err_ang
        - angular_damping_3d_.cwiseProduct(v_cur.tail<3>());

    return wrench;
}

}
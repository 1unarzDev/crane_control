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

        KDL::Chain chain;
        if (!tree.getChain(base_link, joint->parent_link_name, chain))
            continue;
        
        KDL::ChainFkSolverPos_recursive solver(chain);
        KDL::JntArray q(chain.getNrOfJoints());
        KDL::Frame frame_parent;
        solver.JntToCart(q, frame_parent);
        
        // Convert rotations
        Eigen::Matrix3d R_base_parent;
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j)
            R_base_parent(i,j) = frame_parent.M(i,j);
        
        // Joint origin rotation
        const auto &rot = joint->parent_to_joint_origin_transform.rotation;
        Eigen::Quaterniond q_joint_origin(rot.w, rot.x, rot.y, rot.z);
        Eigen::Matrix3d R_joint_origin = q_joint_origin.toRotationMatrix();
        
        // Base → Joint
        Eigen::Matrix3d R_base_joint = R_base_parent * R_joint_origin;
        
        Eigen::Vector3d axis_joint(joint->axis.x,
                                   joint->axis.y,
                                   joint->axis.z);
        
        Eigen::Vector3d axis_base = R_base_joint * axis_joint;
        axis_base.normalize();
        
        // Position
        Eigen::Vector3d p_parent(frame_parent.p[0],
                                 frame_parent.p[1],
                                 frame_parent.p[2]);
        
        Eigen::Vector3d p_joint_origin(
            joint->parent_to_joint_origin_transform.position.x,
            joint->parent_to_joint_origin_transform.position.y,
            joint->parent_to_joint_origin_transform.position.z
        );
        
        Eigen::Vector3d position_base = p_parent + R_base_parent * p_joint_origin;
        
        Thruster t;
        t.joint_name = joint->name;
        t.link_name = joint->child_link_name;
        t.axis = axis_base;
        t.position = position_base;
        
        // std::cout << t.axis << '\n' << t.position << '\n';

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
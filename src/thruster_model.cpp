#include <crane_control/thruster_model.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/tree.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <Eigen/Geometry>
#include <tinyxml2.h>
#include <rclcpp/rclcpp.hpp>

namespace crane_control
{

bool ThrusterModel::loadURDF(const std::string &urdf_xml, const std::string &base_link)
{
    urdf::Model model;
    if (!model.initString(urdf_xml)) {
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

}
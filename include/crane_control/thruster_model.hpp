#ifndef CRANE_CONTROL_THRUSTER_MODEL_HPP
#define CRANE_CONTROL_THRUSTER_MODEL_HPP

#include <string>
#include <algorithm>
#include <vector>
#include <Eigen/Core>
#include <urdf/model.h>
#include <geometry_msgs/msg/wrench_stamped.hpp>

namespace crane_control
{

struct Thruster
{
    std::string joint_name;
    std::string link_name;
    Eigen::Vector3d axis;
    Eigen::Vector3d position;
};

class ThrusterModel
{
public:
    ThrusterModel() = default;

    // Load from URDF XML string
    bool loadURDF(const std::string &urdf_xml, const std::string &base_link="base_link");

    // Return the thrusters
    const std::vector<Thruster>& getThrusters() const { return thrusters_; }

private:

    std::vector<Thruster> thrusters_;
};

// struct ThrusterLink
// {
//   std::string frame;
//   std::string joint;
//   Eigen::Vector3d axis;
//
//   explicit ThrusterLink(const std::string &frame, const std::string &joint, double x, double y, double z) 
//       : frame{frame}, joint{joint}, axis{x,y,z} { }
//
//   void write(geometry_msgs::msg::WrenchStamped &wrench, double f) const
//   {
//     wrench.header.frame_id = frame;
//     wrench.wrench.force.x = -f*axis(0);
//     wrench.wrench.force.y = -f*axis(1);
//     wrench.wrench.force.z = -f*axis(2);
//   }
//
//   std::string topicName() const
//   {
//     auto name{this->frame};
//     std::replace(name.begin(), name.end(), '/', '_');
//     return name + "_wrench";
//   }
// };

}

#endif
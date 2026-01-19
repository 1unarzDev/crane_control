#include <crane_control/thruster_allocator.hpp>

namespace crane_control 
{

std::vector<double> ThrusterAllocator::allocate(double vx, double vy, double wz, double max_thrust) const
{
    size_t n = thrusters_.size();
    Eigen::MatrixXd B(3, n); // 3: fx, fy, torque_z
    for (size_t i = 0; i < n; ++i) {
        const auto &t = thrusters_[i];
        // 2D planar forces
        B(0,i) = t.axis.x();
        B(1,i) = t.axis.y();
        // torque_z = r x F
        B(2,i) = t.position.x()*t.axis.y() - t.position.y()*t.axis.x();
    }

    Eigen::Vector3d desired(vx, vy, wz);
    // Use pseudo-inverse to solve least-squares
    Eigen::VectorXd thrusts = B.transpose() * (B*B.transpose()).inverse() * desired;

    // Clamp thrusts
    std::vector<double> result(n);
    for (size_t i = 0; i < n; ++i)
        result[i] = std::clamp(thrusts(i), -max_thrust, max_thrust);

    return result;
}

}
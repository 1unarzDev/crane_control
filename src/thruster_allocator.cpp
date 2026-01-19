#include <crane_control/thruster_allocator.hpp>
#include <algorithm>

namespace crane_control
{

const std::vector<Thruster> ThrusterAllocator::getThrusters() const
{
    return thrusters_;
}

Eigen::MatrixXd ThrusterAllocator::pseudoInverse(
    const Eigen::MatrixXd& A,
    double tolerance = 1e-6)
{
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(
        A, Eigen::ComputeThinU | Eigen::ComputeThinV);

    const auto& S = svd.singularValues();
    Eigen::VectorXd S_inv = S;

    for (int i = 0; i < S.size(); ++i)
        S_inv(i) = (S(i) > tolerance) ? 1.0 / S(i) : 0.0;

    return svd.matrixV() * S_inv.asDiagonal() * svd.matrixU().transpose();
}

std::vector<double> ThrusterAllocator::allocate(
    const Eigen::VectorXd& desired,
    AllocationMode mode,
    const std::vector<double>& min_thrusts,
    const std::vector<double>& max_thrusts) const
{
    const size_t n = thrusters_.size();
    if (min_thrusts.size() != n || max_thrusts.size() != n)
        throw std::runtime_error("min/max thrust vectors must match number of thrusters");

    Eigen::MatrixXd B;

    if (mode == AllocationMode::TWIST_2D)
    {
        B.resize(3, n);
        for (size_t i = 0; i < n; ++i)
        {
            const auto& t = thrusters_[i];
            B(0, i) = t.axis.x();
            B(1, i) = t.axis.y();
            B(2, i) = t.position.x() * t.axis.y() - t.position.y() * t.axis.x();
        }
    }
    else // WRENCH_3D
    {
        B.resize(6, n);
        for (size_t i = 0; i < n; ++i)
        {
            const auto& t = thrusters_[i];
            const Eigen::Vector3d& a = t.axis;
            const Eigen::Vector3d& r = t.position;

            // Force
            B.block<3,1>(0, i) = a;
            // Torque = r × F
            B.block<3,1>(3, i) = r.cross(a);
        }
    }

    // Moore–Penrose pseudoinverse
    Eigen::MatrixXd B_pinv = pseudoInverse(B);

    // Least-squares solution (best effort)
    Eigen::VectorXd thrusts = B_pinv * desired;

    std::vector<double> result(n);
    for (size_t i = 0; i < n; ++i)
    {
        result[i] = std::max(min_thrusts[i],
                    std::min(thrusts(i), max_thrusts[i]));
    }

    return result;
}

}
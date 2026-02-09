#include <crane_control/thruster_allocator.hpp>
#include <algorithm>

namespace crane_control
{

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
            B(2, i) = t.position.x() * t.axis.y()
                    - t.position.y() * t.axis.x();
        }
    }
    else // WRENCH_3D
    {
        B.resize(6, n);
        for (size_t i = 0; i < n; ++i)
        {
            const auto& t = thrusters_[i];
            B.block<3,1>(0, i) = t.axis;
            B.block<3,1>(3, i) = t.position.cross(t.axis);
        }
    }

    constexpr double lambda = 1e-4;   // thrust regularization
    constexpr int max_iters = 100;
    constexpr double tol = 1e-6;

    Eigen::MatrixXd H = B.transpose() * B
                      + lambda * Eigen::MatrixXd::Identity(n, n);
    Eigen::VectorXd f = -B.transpose() * desired;

    // Initial guess: zero thrust
    Eigen::VectorXd u = Eigen::VectorXd::Zero(n);

    // Precompute a conservative step size
    double alpha = 1.0 / H.norm();

    // Projected gradient descent
    for (int k = 0; k < max_iters; ++k)
    {
        Eigen::VectorXd grad = H * u + f;
        Eigen::VectorXd u_next = u - alpha * grad;

        // Projection onto box constraints
        for (size_t i = 0; i < n; ++i)
        {
            u_next(i) = std::max(min_thrusts[i],
                        std::min(u_next(i), max_thrusts[i]));
        }

        if ((u_next - u).norm() < tol)
            break;

        u = u_next;
    }

    return std::vector<double>(u.data(), u.data() + u.size());
}

}

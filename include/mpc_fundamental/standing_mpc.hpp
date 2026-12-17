#pragma once

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>

namespace mpc_fundamental
{
constexpr int stateSize = 12;
constexpr int inputSize = 12;
constexpr int horizon = 15;
constexpr double dt = 0.04;
constexpr double gravity = 9.81;
constexpr double friction = 0.6;

using State = Eigen::Matrix<double, stateSize, 1>;
using Forces = Eigen::Matrix<double, inputSize, 1>;
using Matrix = Eigen::Matrix<double, stateSize, stateSize>;

struct StandingModel
{
    double mass;
    Eigen::Vector3d com;
    Eigen::Matrix3d inertia;
    std::array<Eigen::Vector3d, 4> feet;
};

inline Eigen::Matrix3d crossMatrix(const Eigen::Vector3d& r)
{
    Eigen::Matrix3d cross;
    cross << 0.0, -r.z(), r.y(),
             r.z(), 0.0, -r.x(),
             -r.y(), r.x(), 0.0;
    return cross;
}

inline Forces supportForces(const StandingModel& robot)
{
    // Find vertical loads with zero roll/pitch moment and total force mg.
    Eigen::Matrix<double, 3, 4> balance;
    for (int i = 0; i < 4; ++i)
    {
        const Eigen::Vector3d arm = robot.feet[i] - robot.com;
        balance.col(i) << 1.0, arm.y(), -arm.x();
    }

    const Eigen::Vector3d weight(robot.mass * gravity, 0.0, 0.0);
    const Eigen::Vector4d load = balance.completeOrthogonalDecomposition().solve(weight);
    if (!load.allFinite() || (load.array() <= 0.0).any() ||
        (balance * load - weight).norm() > 1e-8)
        throw std::runtime_error("Could not find positive nominal vertical loads");

    Forces forces = Forces::Zero();
    for (int i = 0; i < 4; ++i)
        forces(3 * i + 2) = load(i);
    return forces;
}

// Euclidean projection onto 0 <= fz <= forceLimit and ||[fx, fy]|| <= mu*fz.
inline Eigen::Vector3d projectForce(Eigen::Vector3d force, double forceLimit)
{
    const double tangential = force.head<2>().norm();
    const double z = force.z();
    const double projectedZ = tangential <= friction * z
        ? z : (z + friction * tangential) / (1.0 + friction * friction);
    force.z() = std::clamp(projectedZ, 0.0, forceLimit);
    if (tangential > friction * force.z())
        force.head<2>() *= friction * force.z() / tangential;
    return force;
}

struct StandingMpc
{
    Matrix A = Matrix::Identity();
    Matrix B = Matrix::Zero();
    Eigen::MatrixXd Sx{horizon * stateSize, stateSize};
    Eigen::MatrixXd Su = Eigen::MatrixXd::Zero(horizon * stateSize, horizon * inputSize);
    Eigen::MatrixXd weightedSuTranspose;
    Eigen::MatrixXd H;
    Eigen::VectorXd plan = Eigen::VectorXd::Zero(horizon * inputSize);
    Forces equilibrium;
    double forceLimit;
    double inverseLipschitz;

    explicit StandingMpc(const StandingModel& robot)
        : equilibrium(supportForces(robot)), forceLimit(robot.mass * gravity)
    {
        // x = [CoM displacement, small roll/pitch/yaw, linear velocity, angular velocity].
        // u = [FL, FR, RL, RR forces], each expressed in world XYZ.
        Matrix continuousA = Matrix::Zero();
        Matrix continuousB = Matrix::Zero();
        continuousA.topRightCorner<6, 6>().setIdentity();
        const auto inertia = robot.inertia.llt();

        // A CoM displacement changes the moment of the nominal supporting force.
        const Eigen::Vector3d support(0.0, 0.0, robot.mass * gravity);
        continuousA.block<3, 3>(9, 0) = inertia.solve(crossMatrix(support));
        for (int i = 0; i < 4; ++i)
        {
            const Eigen::Vector3d r = robot.feet[i] - robot.com;
            continuousB.block<3, 3>(6, 3 * i) = Eigen::Matrix3d::Identity() / robot.mass;
            continuousB.block<3, 3>(9, 3 * i) = inertia.solve(crossMatrix(r));
        }

        // Exact zero-order hold. The fourth power of continuousA is zero.
        const Matrix a1 = dt * continuousA;
        const Matrix a2 = a1 * a1;
        const Matrix a3 = a2 * a1;
        A += a1 + a2 / 2.0 + a3 / 6.0;
        B = (Matrix::Identity() + a1 / 2.0 + a2 / 6.0 + a3 / 24.0) * (dt * continuousB);

        State weights;
        weights << 180.0, 180.0, 250.0, 65.0, 65.0, 40.0,
                   20.0, 20.0, 25.0, 4.0, 4.0, 3.0;
        Eigen::VectorXd stackedWeights(horizon * stateSize);
        Matrix aPower = Matrix::Identity();
        for (int k = 0; k < horizon; ++k)
        {
            aPower = A * aPower;
            Sx.middleRows(k * stateSize, stateSize) = aPower;
            Matrix response = B;
            for (int j = k; j >= 0; --j)
            {
                Su.block(k * stateSize, j * inputSize, stateSize, inputSize) = response;
                response = A * response;
            }
            stackedWeights.segment<stateSize>(k * stateSize) =
                (k == horizon - 1 ? 4.0 : 1.0) * weights;
        }

        weightedSuTranspose = Su.transpose() * stackedWeights.asDiagonal();
        H = weightedSuTranspose * Su;
        H.diagonal().array() += 0.004;
        const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> spectrum(H, Eigen::EigenvaluesOnly);
        if (spectrum.info() != Eigen::Success)
            throw std::runtime_error("Could not compute MPC gradient step size");
        inverseLipschitz = 1.0 / spectrum.eigenvalues().maxCoeff();
    }

    Forces solve(const State& state)
    {
        const Eigen::VectorXd linearTerm = weightedSuTranspose * (Sx * state);
        Eigen::VectorXd candidate = plan;
        for (int iteration = 0; iteration < 250; ++iteration)
        {
            Eigen::VectorXd next = candidate - inverseLipschitz * (H * candidate + linearTerm);
            for (int i = 0; i < horizon * 4; ++i)
            {
                const auto offset = equilibrium.segment<3>(3 * (i % 4));
                next.segment<3>(3 * i) =
                    projectForce(next.segment<3>(3 * i) + offset, forceLimit) - offset;
            }
            const Eigen::VectorXd change = next - plan;
            // Extrapolation speeds up projected gradient. Apply only the feasible iterate.
            candidate = next + (double(iteration) / (iteration + 3.0)) * change;
            plan.swap(next);
            if (change.lpNorm<Eigen::Infinity>() < 1e-6)
                break;
        }

        const Forces first = equilibrium + plan.head<inputSize>();
        if (!first.allFinite())
            throw std::runtime_error("Non-finite contact force from MPC");
        plan.head((horizon - 1) * inputSize) = plan.tail((horizon - 1) * inputSize).eval();
        return first;
    }
};

}  // namespace mpc_fundamental

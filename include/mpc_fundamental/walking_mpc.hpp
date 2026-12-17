#pragma once

#include "mpc_fundamental/21.swing_trajectory.hpp"
#include "mpc_fundamental/standing_mpc.hpp"

namespace mpc_fundamental
{
using FootPositions = std::array<Eigen::Vector3d, 4>;

struct WalkingStage
{
    int swingFoot;
    FootPositions feet;
    State reference;
    State nextReference;
};

class CrawlGait
{
public:
    static constexpr int startTick = 25;
    static constexpr int slotTicks = 10;
    static constexpr int swingTicks = 7;
    static constexpr double swingTime = swingTicks * dt;
    static constexpr double clearance = 0.060;
    static constexpr double speed = 0.10;

    CrawlGait(const StandingModel& robot) : robot_(robot) {}

    static int swingFoot(int tick)
    {
        if (tick < startTick || (tick - startTick) % slotTicks >= swingTicks)
            return -1;
        // Rear-left, front-left, rear-right, front-right.
        constexpr std::array<int, 4> sequence{2, 0, 3, 1};
        return sequence[((tick - startTick) / slotTicks) % sequence.size()];
    }

    static State reference(int tick)
    {
        const double elapsed = std::max(0.0, (tick - startTick) * dt);
        constexpr double ramp = 0.6;
        State target = State::Zero();
        target(6) = speed * std::min(elapsed / ramp, 1.0);
        target(0) = speed * (elapsed < ramp ? 0.5 * elapsed * elapsed / ramp
                                          : elapsed - 0.5 * ramp);
        return target;
    }

    void update(int tick, const State& measured, const FootPositions& feet)
    {
        const int nextSwing = swingFoot(tick);
        if (nextSwing >= 0 && nextSwing != activeFoot_)
        {
            liftOff_ = feet[nextSwing];
            touchdown_ = foothold(nextSwing, tick, measured);
            touchdown_.z() -= 0.012;
            liftOffTick_ = tick;
        }
        activeFoot_ = nextSwing;
    }

    SwingState swing(double time) const
    {
        return SwingTrajectory::evaluate(liftOff_, touchdown_, clearance,
                                         swingTime, time - liftOffTick_ * dt);
    }

    int activeFoot() const { return activeFoot_; }

    std::array<WalkingStage, horizon> plan(int tick, const State& measured,
                                          FootPositions feet) const
    {
        std::array<WalkingStage, horizon> stages;
        int previous = -1;
        for (int k = 0; k < horizon; ++k)
        {
            const int node = tick + k;
            const int foot = swingFoot(node);
            if (foot >= 0 && foot != previous)
            {
                // During swing this entry is the planned touchdown location.
                feet[foot] = (k == 0 && foot == activeFoot_)
                    ? touchdown_ : foothold(foot, node, measured);
                // The swing servo seeks the floor with a small downward offset.
                // Predict ground reaction at the nominal ground surface.
                feet[foot].z() = robot_.feet[foot].z();
            }
            stages[k] = {foot, feet, reference(node), reference(node + 1)};
            previous = foot;
        }
        return stages;
    }

private:
    Eigen::Vector3d foothold(int foot, int tick, const State& measured) const
    {
        constexpr double leadTime = (swingTicks + 0.5 * (4 * slotTicks - swingTicks)) * dt;
        Eigen::Vector3d target = robot_.feet[foot];
        const State desired = reference(tick);
        // Keep the footfall reachable if the measured body lags the reference.
        const double center = std::clamp(desired(0), measured(0) - 0.04, measured(0) + 0.04);
        target.x() += center + leadTime * std::max(0.035, desired(6)) +
            0.10 * std::clamp(measured(6) - desired(6), -0.25, 0.25);
        return target;
    }

    const StandingModel& robot_;
    int activeFoot_ = -1;
    int liftOffTick_ = 0;
    Eigen::Vector3d liftOff_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d touchdown_ = Eigen::Vector3d::Zero();
};

class WalkingMpc
{
public:
    explicit WalkingMpc(const StandingModel& robot)
        : robot_(robot), inverseInertia_(robot.inertia.llt().solve(Eigen::Matrix3d::Identity()))
    {
        Matrix continuous = Matrix::Zero();
        continuous.topRightCorner<6, 6>().setIdentity();
        continuous.block<3, 3>(9, 0) = inverseInertia_ *
            crossMatrix(Eigen::Vector3d(0.0, 0.0, robot.mass * gravity));
        const Matrix a1 = dt * continuous;
        const Matrix a2 = a1 * a1;
        const Matrix a3 = a2 * a1;
        A_ = Matrix::Identity() + a1 + a2 / 2.0 + a3 / 6.0;
        integral_ = dt * (Matrix::Identity() + a1 / 2.0 + a2 / 6.0 + a3 / 24.0);
    }

    Forces solve(const State& state, const std::array<WalkingStage, horizon>& stages)
    {
        constexpr int size = horizon * inputSize;
        Eigen::MatrixXd prediction = Eigen::MatrixXd::Zero(horizon * stateSize, size);
        Eigen::MatrixXd response = Eigen::MatrixXd::Zero(stateSize, size);
        Eigen::VectorXd trackingError(horizon * stateSize);
        Eigen::VectorXd weights(horizon * stateSize);
        Eigen::VectorXd nominalForces(size);
        State noInput = state;
        State q;
        q << 130.0, 200.0, 300.0, 40.0, 55.0, 65.0,
             24.0, 16.0, 22.0, 0.8, 2.0, 2.0;
        const double weight = robot_.mass * gravity;
        for (int k = 0; k < horizon; ++k)
        {
            const auto& stage = stages[k];
            const double normal = weight / (stage.swingFoot < 0 ? 4.0 : 3.0);
            Matrix B = Matrix::Zero();
            Forces f = Forces::Zero();
            for (int i = 0; i < 4; ++i)
            {
                if (i == stage.swingFoot)
                    continue;
                const Eigen::Vector3d arm = stage.feet[i] - robot_.com - stage.reference.head<3>();
                B.block<3, 3>(6, 3 * i) = Eigen::Matrix3d::Identity() / robot_.mass;
                B.block<3, 3>(9, 3 * i) = inverseInertia_ * crossMatrix(arm);
                f(3 * i + 2) = normal;
            }

            // Nominal contact loads contribute both gravity compensation and a moment.
            State offset = B * f;
            offset(8) -= gravity;
            offset.tail<3>() -= inverseInertia_ *
                Eigen::Vector3d(0.0, 0.0, weight).cross(stage.reference.head<3>());
            noInput = A_ * noInput + integral_ * offset;
            response = A_ * response;
            response.middleCols(k * inputSize, inputSize) = integral_ * B;
            prediction.middleRows(k * stateSize, stateSize) = response;
            trackingError.segment<stateSize>(k * stateSize) = noInput - stage.nextReference;
            weights.segment<stateSize>(k * stateSize) = (k == horizon - 1 ? 4.0 : 1.0) * q;
            nominalForces.segment<inputSize>(k * inputSize) = f;
        }

        const Eigen::MatrixXd weightedTranspose = prediction.transpose() * weights.asDiagonal();
        Eigen::MatrixXd H = weightedTranspose * prediction;
        H.diagonal().array() += 0.012;
        const Eigen::VectorXd linear = weightedTranspose * trackingError;
        // Largest absolute row sum bounds the Hessian spectral norm.
        const double step = 1.0 / H.cwiseAbs().rowwise().sum().maxCoeff();
        Eigen::VectorXd candidate = plan_;
        for (int iteration = 0; iteration < 120; ++iteration)
        {
            Eigen::VectorXd next = candidate - step * (H * candidate + linear);
            for (int k = 0; k < horizon; ++k)
            {
                for (int i = 0; i < 4; ++i)
                {
                    const int index = k * inputSize + 3 * i;
                    const Eigen::Vector3d f0 = nominalForces.segment<3>(index);
                    if (i == stages[k].swingFoot)
                        next.segment<3>(index).setZero();
                    else
                        next.segment<3>(index) = projectForce(next.segment<3>(index) + f0, weight) - f0;
                }
            }
            const Eigen::VectorXd change = next - plan_;
            candidate = next + (double(iteration) / (iteration + 3.0)) * change;
            plan_.swap(next);
            if (change.lpNorm<Eigen::Infinity>() < 1e-5)
                break;
        }

        const Forces first = nominalForces.head<inputSize>() + plan_.head<inputSize>();
        if (!first.allFinite())
            throw std::runtime_error("Walking MPC produced a non-finite contact force");
        plan_.head(size - inputSize) = plan_.tail(size - inputSize).eval();
        plan_.tail<inputSize>().setZero();
        return first;
    }

private:
    const StandingModel& robot_;
    Eigen::Matrix3d inverseInertia_;
    Matrix A_;
    Matrix integral_;
    Eigen::VectorXd plan_ = Eigen::VectorXd::Zero(horizon * inputSize);
};
}  // namespace mpc_fundamental

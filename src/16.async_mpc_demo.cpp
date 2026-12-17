#include <algorithm>
#include <iostream>
#include <thread>
#include <atomic>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_mpc/SystemObservation.h>

#include "mpc_fundamental/14.robot_interface.hpp"
#include "mpc_fundamental/15.reference_generator.hpp"

int main()
{
    using namespace ocs2;
    using namespace std::chrono_literals;

    // 1. Robot interface
    mpc_fundamental::TutorialRobotInterface robot;

    // 2. MPC configuration
    mpc::Settings mpcSettings;

    mpcSettings.timeHorizon_ = 2.0;
    mpcSettings.solutionTimeWindow_ = -1.0;
    mpcSettings.coldStart_ = false;

    ddp::Settings ddpSettings;

    ddpSettings.algorithm_ = ddp::Algorithm::SLQ;
    ddpSettings.maxNumIterations_ = 5;
    ddpSettings.nThreads_ = 1;
    ddpSettings.useFeedbackPolicy_ = true;

    // 3. Construct MPC
    GaussNewtonDDP_MPC controller(
        mpcSettings,
        ddpSettings,
        robot.getRollout(),
        robot.getOptimalControlProblem(),
        robot.getInitializer()
    );

    controller.getSolverPtr()->setReferenceManager(
        robot.getReferenceManager()
    );

    MPC_MRT_Interface mrt(controller);

    // 4. Initial observation
    SystemObservation observation;

    observation.time = 0.0;
    observation.state = vector_t::Zero(2);
    observation.input = vector_t::Zero(1);
    observation.mode = 0;

    // 5. Initial target
    auto targets =  mpc_fundamental::ReferenceGenerator::positionTarget(
            0.0, 5.0
        );

    mrt.resetMpcNode(targets);

    // Obtain initial policy before starting both loops
    mrt.setCurrentObservation(observation);
    mrt.advanceMpc();

    if (!mrt.updatePolicy())
    {
        std::cerr << "Initial policy unavailable\n";
        return 1;
    }

    // 6. Thread synchronization
    std::atomic<bool> running{true};
    std::atomic<bool> failed{false};

    std::atomic<int> mpcIterations{0};

    // 7. MPC thread: nominally 20 Hz
    std::thread mpcThread([&]()
    {
        try
        {
            while (running.load())
            {
                auto start = std::chrono::steady_clock::now();

                mrt.advanceMpc();

                ++mpcIterations;

                std::this_thread::sleep_until(
                    start + 50ms
                );
            }
        }
        catch (const std::exception& e)
        {
            std::cerr << "MPC error: "
                      << e.what() << "\n";

            failed.store(true);
            running.store(false);
        }
    });

    // 8. Control loop: nominally 200 Hz
    const double dt = 0.005;

    vector_t optimalState;
    vector_t optimalInput;

    size_t mode = 0;

    int policyUpdates = 1;

    try
    {
        for (int i = 0; i < 2000; ++i)
        {
            if (!running.load())
                break;

            auto start = std::chrono::steady_clock::now();

            // Dynamic target change at 4 seconds
            if (i == 800)
            {
                auto newTarget = mpc_fundamental::ReferenceGenerator::positionTarget(
                            observation.time, -3.0
                        );

                robot.getReferenceManager()->setTargetTrajectories(newTarget);
            }

            // Send latest observation
            mrt.setCurrentObservation(observation);

            // Accept a new policy if available
            if (mrt.updatePolicy())
            {
                ++policyUpdates;
            }

            // Check the active policy's time window
            const auto& times = mrt.getPolicy().timeTrajectory_;

            // OCS2 may offset the first rollout knot slightly from the observation.
            constexpr double knotTolerance = 1e-7;
            if (times.empty() ||
                observation.time + knotTolerance < times.front() ||
                observation.time >= times.back())
            {
                throw std::runtime_error(
                    "MPC policy expired or invalid at time " + std::to_string(observation.time) +
                    (times.empty() ? " (empty policy)" :
                        " (policy window " + std::to_string(times.front()) + " to " +
                        std::to_string(times.back()) + ")")
                );
            }

            // Evaluate currently active policy
            mrt.evaluatePolicy(
                std::max(observation.time, times.front()),
                observation.state,
                optimalState,
                optimalInput,
                mode
            );

            if (optimalInput.size() != 1 ||
                !optimalInput.allFinite())
            {
                throw std::runtime_error(
                    "Invalid MPC input"
                );
            }

            double u = optimalInput(0);

            // Simulate double-integrator dynamics
            observation.state(0) += observation.state(1) * dt + 0.5 * u * dt * dt;
            observation.state(1) += u * dt;
            observation.input = optimalInput;
            observation.time += dt;

            // Print at approximately 2 Hz
            if (i % 100 == 0)
            {
                std::cout
                    << "Time: " << observation.time
                    << " | State: "
                    << observation.state.transpose()
                    << " | Input: " << u
                    << " | MPC iterations: "
                    << mpcIterations.load()
                    << " | Policy updates: "
                    << policyUpdates
                    << "\n";
            }

            std::this_thread::sleep_until(
                start + 5ms
            );
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "Control error: "
                  << e.what() << "\n";

        failed.store(true);
    }

    // 9. Stop MPC thread safely
    running.store(false);

    mpcThread.join();

    std::cout << "Final state: "
              << observation.state.transpose()
              << "\n";

    return failed.load() ? 1 : 0;
}
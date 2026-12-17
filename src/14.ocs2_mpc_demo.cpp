#include <iostream>
#include <iomanip>

#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_mpc/SystemObservation.h>

#include "mpc_fundamental/15.reference_generator.hpp"
#include "mpc_fundamental/14.robot_interface.hpp"

int main()
{
    using namespace ocs2;

    // 1. Construct robot interface
    mpc_fundamental::TutorialRobotInterface robot;

    // 2. MPC settings
    mpc::Settings mpcSettings;

    mpcSettings.timeHorizon_ = 2.0;
    mpcSettings.coldStart_ = false;

    // 3. Solver settings
    ddp::Settings ddpSettings;

    ddpSettings.algorithm_ =
        ddp::Algorithm::SLQ;

    ddpSettings.maxNumIterations_ = 5;
    ddpSettings.nThreads_ = 1;
    ddpSettings.useFeedbackPolicy_ = true;

    // 4. Construct MPC
    GaussNewtonDDP_MPC mpcController(
        mpcSettings,
        ddpSettings,
        robot.getRollout(),
        robot.getOptimalControlProblem(),
        robot.getInitializer()
    );

    // 5. Connect reference manager
    mpcController.getSolverPtr()->setReferenceManager(robot.getReferenceManager());

    // 6. Create MPC-MRT interface
    MPC_MRT_Interface mrt(mpcController);

    // 7. Initial observation
    SystemObservation observation;

    observation.time = 0.0;
    observation.state = vector_t::Zero(2);
    observation.input = vector_t::Zero(1);
    observation.mode = 0;

    // 8. Target trajectory
    vector_t x_ref(2);
    x_ref << 5.0, 0.0;

    vector_t u_ref = vector_t::Zero(1);

    // TargetTrajectories targets(
    //     {0.0, 20.0},
    //     {x_ref, x_ref},
    //     {u_ref, u_ref}
    // );

    auto targets =mpc_fundamental::ReferenceGenerator::positionTarget(
        0.0, 5.0, 2.0
    );

    // 9. Initialize MPC
    mrt.resetMpcNode(targets);

    // 10. Simulation settings
    const double dt = 0.05;

    vector_t optimalState;
    vector_t optimalInput;

    size_t mode = 0;

    std::cout << std::fixed << std::setprecision(4);

    // 11. Closed-loop control
    for (int i = 0; i < 200; ++i)
    {
        if (i == 80)
        {
            auto newTarget = mpc_fundamental::ReferenceGenerator::positionTarget(
                    observation.time,
                    -3.0,
                    2.0
                );

            robot.getReferenceManager()->setTargetTrajectories(newTarget);
        }

        if (i == 140)
        {
            auto newTarget = mpc_fundamental::ReferenceGenerator::positionTarget(
                    observation.time,
                    2.0,
                    2.0
                );

            robot.getReferenceManager()->setTargetTrajectories(newTarget);
        }

        // Send current measured state
        mrt.setCurrentObservation(observation);

        // Solve optimal control problem
        mrt.advanceMpc();

        // Receive latest policy
        if (!mrt.updatePolicy())
        {
            std::cerr << "No new MPC policy\n";
            return 1;
        }

        // Evaluate optimal control
        mrt.evaluatePolicy(
            observation.time,
            observation.state,
            optimalState,
            optimalInput,
            mode
        );

        double u = optimalInput(0);

        // Display current state
        std::cout
            << "Time: " << observation.time
            << " | Position: " << observation.state(0)
            << " | Velocity: " << observation.state(1)
            << " | Input: " << u
            << "\n";

        // Exact double-integrator simulation
        observation.state(0) += observation.state(1) * dt + 0.5 * u * dt * dt;
        observation.state(1) += u * dt;
        observation.input = optimalInput;
        observation.time += dt;
    }

    std::cout << "\nFinal state: " << observation.state.transpose() << "\n";

    return 0;
}
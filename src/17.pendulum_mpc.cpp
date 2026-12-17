#include <iostream>
#include <memory>
#include <cmath>
#include <algorithm>

#include <ocs2_core/cost/QuadraticStateCost.h>
#include <ocs2_core/cost/QuadraticStateInputCost.h>
#include <ocs2_core/initialization/DefaultInitializer.h>

#include <ocs2_oc/oc_problem/OptimalControlProblem.h>
#include <ocs2_oc/rollout/TimeTriggeredRollout.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>

#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>

#include "mpc_fundamental/13.pendulum_dynamics_ad.hpp"
#include "mpc_fundamental/17.pendulum_simulator.hpp"

int main()
{
    using namespace ocs2;

    const double pi = std::acos(-1.0);
    const double dt = 0.02;

    // 1. Optimal control problem
    OptimalControlProblem problem;

    problem.dynamicsPtr = std::make_unique<mpc_fundamental::PendulumDynamicsAD>(true);

    // 2. Cost matrices
    matrix_t Q(2, 2);

    Q << 50, 0,
          0, 2;

    matrix_t R(1, 1);
    R << 0.1;

    matrix_t Qf = 10.0 * Q;

    problem.costPtr->add(
        "tracking",
        std::make_unique<
            QuadraticStateInputCost>(Q, R)
    );

    problem.finalCostPtr->add(
        "terminal",
        std::make_unique<
            QuadraticStateCost>(Qf)
    );

    // 3. Rollout and initializer
    TimeTriggeredRollout rollout(*problem.dynamicsPtr);

    DefaultInitializer initializer(1);

    auto referenceManager = std::make_shared<ReferenceManager>();

    // 4. MPC settings
    mpc::Settings mpcSettings;

    mpcSettings.timeHorizon_ = 1.0;
    mpcSettings.coldStart_ = false;

    ddp::Settings ddpSettings;

    ddpSettings.algorithm_ = ddp::Algorithm::SLQ;

    ddpSettings.maxNumIterations_ = 5;
    ddpSettings.nThreads_ = 1;
    ddpSettings.useFeedbackPolicy_ = true;

    // 5. MPC solver
    GaussNewtonDDP_MPC controller(
        mpcSettings,
        ddpSettings,
        rollout,
        problem,
        initializer
    );

    controller.getSolverPtr()->setReferenceManager(referenceManager);

    MPC_MRT_Interface mrt(controller);

    // 6. Initial observation
    SystemObservation observation;

    observation.time = 0.0;

    observation.state.resize(2);
    observation.state << pi - 0.2, 0.0;

    observation.input = vector_t::Zero(1);
    observation.mode = 0;

    // 7. Desired upright state
    vector_t x_ref(2);
    x_ref << pi, 0.0;

    vector_t u_ref = vector_t::Zero(1);

    TargetTrajectories targets(
        {0.0, 20.0},
        {x_ref, x_ref},
        {u_ref, u_ref}
    );

    mrt.resetMpcNode(targets);

    // 8. Independent robot simulator
    mpc_fundamental::PendulumSimulator simulator;

    vector_t optimalState;
    vector_t optimalInput;

    size_t mode = 0;

    // 9. Closed-loop simulation
    for (int i = 0; i < 500; ++i)
    {
        // Simulate an external disturbance
        if (i == 200)
        {
            observation.state(1) += 1.0;
        }

        mrt.setCurrentObservation(observation);

        mrt.advanceMpc();

        if (!mrt.updatePolicy())
        {
            std::cerr << "MPC policy unavailable\n";
            return 1;
        }

        mrt.evaluatePolicy(
            observation.time,
            observation.state,
            optimalState,
            optimalInput,
            mode
        );

        if (optimalInput.size() != 1 || !optimalInput.allFinite())
        {
            return 1;
        }

        // Simulated actuator saturation
        double u = std::clamp(optimalInput(0), -10.0, 10.0);

        // Apply control to independent simulator
        observation.state = simulator.step(
            observation.state,
            u,
            dt
        );

        observation.input(0) = u;
        observation.time += dt;

        if (i % 1 == 0)
        {
            std::cout
                << "Time: " << observation.time
                << " | Angle error: "
                << observation.state(0) - pi
                << " | Velocity: "
                << observation.state(1)
                << " | Torque: " << u
                << "\n";
        }
    }

    return 0;
}
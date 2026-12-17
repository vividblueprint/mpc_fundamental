#include <iostream>
#include <iomanip>
#include <string>
#include <vector>
#include <memory>
#include <stdexcept>
#include <utility>

#include <Eigen/Dense>
#include <Eigen/SVD>

#include <pinocchio/multibody/model.hpp>

#include <ocs2_centroidal_model/FactoryFunctions.h>

#include <ocs2_core/cost/QuadraticStateCost.h>
#include <ocs2_core/cost/QuadraticStateInputCost.h>

#include <ocs2_core/initialization/Initializer.h>

#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>
#include <ocs2_core/penalties/penalties/RelaxedBarrierPenalty.h>

#include <ocs2_oc/oc_problem/OptimalControlProblem.h>
#include <ocs2_oc/rollout/TimeTriggeredRollout.h>
#include <ocs2_oc/rollout/RolloutSettings.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>

#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>

#include "mpc_fundamental/22.foot_velocity_constraint.hpp"
#include "mpc_fundamental/mvrgo_stance.hpp"


// ============================================================
// Standing initializer
// ============================================================

class StandingInitializer final : public ocs2::Initializer
{
public:

    explicit StandingInitializer(ocs2::vector_t input)
        : input_(std::move(input))
    {
    }

    StandingInitializer* clone() const override
    {
        return new StandingInitializer(*this);
    }

    void compute(
        ocs2::scalar_t /*time*/,
        const ocs2::vector_t& state,
        ocs2::scalar_t /*nextTime*/,
        ocs2::vector_t& input,
        ocs2::vector_t& nextState
    ) override
    {
        // Gravity-compensating contact forces.
        input = input_;

        // Approximate stationary initial trajectory.
        nextState = state;
    }

private:

    ocs2::vector_t input_;
};


// ============================================================
// Main
// ============================================================

int main(int argc, char** argv)
{
    using namespace ocs2;
    using namespace mpc_fundamental;

    try
    {
        // ====================================================
        // 1. Arguments and debugging mode
        // ====================================================

        if (argc < 2)
        {
            std::cerr
                << "Usage: quadruped_mpc robot.urdf "
                << "[baseline|friction|full]\n";

            return 1;
        }

        const std::string urdfPath = argv[1];

        const std::string testMode =
            argc >= 3 ? argv[2] : "baseline";

        if (testMode != "baseline" &&
            testMode != "friction" &&
            testMode != "full")
        {
            throw std::invalid_argument(
                "Unknown debugging mode: " + testMode);
        }

        const bool enableFriction =
            testMode == "friction" ||
            testMode == "full";

        const bool enableFootVelocity =
            testMode == "full";

        constexpr size_t NUM_FEET = 4;
        constexpr size_t NUM_JOINTS = 12;
        constexpr double GRAVITY = 9.81;
        constexpr size_t STANDING_MODE = 15;

        std::cout << std::boolalpha;

        std::cout
            << "\n========================================\n"
            << "          QUADRUPED MPC\n"
            << "========================================\n"
            << "URDF: " << urdfPath << "\n"
            << "Test mode: " << testMode << "\n"
            << "Friction constraints: "
            << enableFriction << "\n"
            << "Foot velocity constraints: "
            << enableFootVelocity << "\n";


        // ====================================================
        // 2. Load Pinocchio model
        // ====================================================

        auto interface =
            centroidal_model::createPinocchioInterface(
                urdfPath);

        const auto& model = interface.getModel();

        std::cout
            << "\nPinocchio model: "
            << model.name << "\n"
            << "nq: " << model.nq << "\n"
            << "nv: " << model.nv << "\n";

        const vector_t q = mvrgoStance(model);
        const vector_t jointAngles = q.tail(NUM_JOINTS);
        const std::vector<std::string> feet(mvrgoFeet.begin(), mvrgoFeet.end());

        // ====================================================
        // 5. Centroidal model
        // ====================================================

        auto info =
            centroidal_model::createCentroidalModelInfo(
                interface,
                CentroidalModelType::SingleRigidBodyDynamics,
                jointAngles,
                feet,
                {}
            );

        const size_t STATE_DIM = info.stateDim;
        const size_t INPUT_DIM = info.inputDim;

        const double mass = info.robotMass;
        const double weight = mass * GRAVITY;

        if (STATE_DIM != 24 || INPUT_DIM != 24)
        {
            throw std::runtime_error(
                "Unexpected centroidal model dimensions.");
        }

        std::cout
            << "\n========================================\n"
            << "Centroidal model information\n"
            << "========================================\n"
            << "Robot mass: " << mass << " kg\n"
            << "Robot weight: " << weight << " N\n"
            << "State dimension: " << STATE_DIM << "\n"
            << "Input dimension: " << INPUT_DIM << "\n";


        // ====================================================
        // 6. Quadruped dynamics
        // ====================================================

        QuadrupedDynamics dynamics(
            interface,
            info,
            "tutorial_mvrgo_mpc"
        );

        OptimalControlProblem problem;

        problem.dynamicsPtr.reset(
            dynamics.clone());


        // ====================================================
        // 7. Reference state
        // ====================================================

        vector_t x_ref =
            vector_t::Zero(STATE_DIM);

        // State:
        //
        // 0 - 2   Normalized linear momentum
        // 3 - 5   Normalized angular momentum
        // 6 - 8   Base position
        // 9 - 11  Base orientation
        // 12 - 23 Joint positions

        x_ref.tail(18) = q;


        // ====================================================
        // 8. Reference input
        // ====================================================

        vector_t u_ref =
            vector_t::Zero(INPUT_DIM);

        // Input:
        //
        // 0  - 2   FL contact force
        // 3  - 5   FR contact force
        // 6  - 8   RL contact force
        // 9  - 11  RR contact force
        // 12 - 23  Joint velocities

        const double fz =
            weight / static_cast<double>(NUM_FEET);

        for (size_t i = 0; i < NUM_FEET; ++i)
        {
            u_ref(3 * i + 2) = fz;
        }

        std::cout
            << "\nReference state:\n"
            << x_ref.transpose()
            << "\n";

        std::cout
            << "\nReference input:\n"
            << u_ref.transpose()
            << "\n";

        std::cout
            << "\nNominal vertical force per foot: "
            << fz << " N\n";


        // ====================================================
        // 9. Dynamics diagnostics
        // ====================================================

        PreComputation preComp;

        const vector_t dx =
            dynamics.computeFlowMap(
                0.0,
                x_ref,
                u_ref,
                preComp
            );

        const auto linearization =
            dynamics.linearApproximation(
                0.0,
                x_ref,
                u_ref,
                preComp
            );

        std::cout
            << "\n========================================\n"
            << "Dynamics diagnostics\n"
            << "========================================\n";

        std::cout
            << "State derivative:\n"
            << dx.transpose()
            << "\n";

        std::cout
            << "Linear momentum derivative: "
            << dx.head(3).transpose()
            << "\n";

        std::cout
            << "Angular momentum derivative: "
            << dx.segment<3>(3).transpose()
            << "\n";

        std::cout
            << "Dynamics finite: "
            << dx.allFinite()
            << "\n";

        std::cout
            << "A matrix norm: "
            << linearization.dfdx.norm()
            << "\n";

        std::cout
            << "B matrix norm: "
            << linearization.dfdu.norm()
            << "\n";

        if (!dx.allFinite() ||
            !linearization.dfdx.allFinite() ||
            !linearization.dfdu.allFinite())
        {
            throw std::runtime_error(
                "Non-finite centroidal dynamics or Jacobians.");
        }


        // ====================================================
        // 10. State cost matrix Q
        // ====================================================

        matrix_t Q =
            matrix_t::Identity(
                STATE_DIM,
                STATE_DIM);

        // Normalized linear momentum
        Q.diagonal()
            .segment<3>(0)
            .setConstant(10.0);

        // Normalized angular momentum
        Q.diagonal()
            .segment<3>(3)
            .setConstant(5.0);

        // Base position
        Q.diagonal()
            .segment<3>(6)
            .setConstant(20.0);

        // Base orientation
        Q.diagonal()
            .segment<3>(9)
            .setConstant(20.0);

        // Joint positions
        Q.diagonal()
            .tail(NUM_JOINTS)
            .setConstant(1.0);


        // ====================================================
        // 11. Input cost matrix R
        // ====================================================

        matrix_t R =
            matrix_t::Identity(
                INPUT_DIM,
                INPUT_DIM);

        // Contact forces
        R.diagonal()
            .head(12)
            .setConstant(0.1);

        // Joint velocities
        R.diagonal()
            .tail(NUM_JOINTS)
            .setConstant(10.0);


        // ====================================================
        // 12. Terminal cost
        // ====================================================

        const matrix_t Qf = 5.0 * Q;

        problem.costPtr->add(
            "tracking",
            std::make_unique<QuadraticStateInputCost>(
                Q,
                R
            )
        );

        problem.finalCostPtr->add(
            "terminal",
            std::make_unique<QuadraticStateCost>(
                Qf
            )
        );

        std::cout
            << "\nQ diagonal:\n"
            << Q.diagonal().transpose()
            << "\n";

        std::cout
            << "\nR diagonal:\n"
            << R.diagonal().transpose()
            << "\n";


        // ====================================================
        // 13. Reference trajectories
        // ====================================================

        TargetTrajectories targets(
            {0.0, 10.0},
            {x_ref, x_ref},
            {u_ref, u_ref}
        );


        // ====================================================
        // 14. Standing gait schedule
        // ====================================================

        ModeSchedule modeSchedule(
            {},
            {STANDING_MODE}
        );

        auto referenceManager =
            std::make_shared<ReferenceManager>(
                targets,
                modeSchedule
            );

        std::cout
            << "\nStanding mode: "
            << referenceManager
                   ->getModeSchedule()
                   .modeAtTime(0.0)
            << "\n";


        // ====================================================
        // 15. Contact constraints
        // ====================================================

        matrix_t D =
            matrix_t::Zero(12, INPUT_DIM);

        for (size_t i = 0; i < NUM_FEET; ++i)
        {
            // -----------------------------------------------
            // A. Swing-foot zero-force equality constraint
            // -----------------------------------------------

            auto zeroForce =
                std::make_unique<ContactForceConstraint>(
                    referenceManager,
                    i,
                    true
                );

            // All swing constraints should be inactive
            // during four-foot standing.

            if (zeroForce->isActive(0.0))
            {
                throw std::runtime_error(
                    "Unexpected swing contact mode for "
                    + feet[i]);
            }

            if (testMode == "full")
            {
                problem.equalityConstraintPtr->add(
                    "zero_force_" + std::to_string(i),
                    std::move(zeroForce)
                );
            }


            // -----------------------------------------------
            // B. Friction pyramid soft constraint
            // -----------------------------------------------

            if (enableFriction)
            {
                auto friction =
                    std::make_unique<ContactForceConstraint>(
                        referenceManager,
                        i,
                        false,
                        0.6
                    );

                if (!friction->isActive(0.0))
                {
                    throw std::runtime_error(
                        "Inactive stance contact for "
                        + feet[i]);
                }

                const auto residual =
                    friction->getValue(
                        0.0,
                        x_ref,
                        u_ref,
                        preComp
                    );

                std::cout
                    << "\nFriction residual "
                    << feet[i] << ": "
                    << residual.transpose()
                    << "\n";

                std::cout
                    << "Friction feasible: "
                    << (residual.array() >= 0.0).all()
                    << "\n";

                auto penalty =
                    std::make_unique<RelaxedBarrierPenalty>(
                        RelaxedBarrierPenalty::Config(
                            0.01,
                            0.1
                        )
                    );

                problem.softConstraintPtr->add(
                    "friction_" + std::to_string(i),

                    std::make_unique<StateInputSoftConstraint>(
                        std::move(friction),
                        std::move(penalty)
                    )
                );
            }


            // -----------------------------------------------
            // C. Stance-foot velocity equality constraint
            // -----------------------------------------------

            if (enableFootVelocity)
            {
                auto footVelocity =
                    std::make_unique<FootVelocityConstraint>(
                        referenceManager,
                        dynamics,
                        model,
                        feet[i],
                        i
                    );

                if (!footVelocity->isActive(0.0))
                {
                    throw std::runtime_error(
                        "Inactive foot velocity constraint for "
                        + feet[i]);
                }

                const auto approximation =
                    footVelocity->getLinearApproximation(
                        0.0,
                        x_ref,
                        u_ref,
                        preComp
                    );

                std::cout
                    << "\nFoot velocity: "
                    << feet[i]
                    << "\n";

                std::cout
                    << "Residual: "
                    << approximation.f.transpose()
                    << "\n";

                std::cout
                    << "dfdx norm: "
                    << approximation.dfdx.norm()
                    << "\n";

                std::cout
                    << "dfdu norm: "
                    << approximation.dfdu.norm()
                    << "\n";

                if (!approximation.f.allFinite() ||
                    !approximation.dfdx.allFinite() ||
                    !approximation.dfdu.allFinite())
                {
                    throw std::runtime_error(
                        "Non-finite foot constraint approximation.");
                }

                if (approximation.dfdu.rows() != 3 ||
                    approximation.dfdu.cols() !=
                        static_cast<Eigen::Index>(INPUT_DIM))
                {
                    throw std::runtime_error(
                        "Unexpected foot constraint dimensions.");
                }

                // Stack all foot constraint Jacobians.
                D.middleRows(3 * i, 3) =
                    approximation.dfdu;

                problem.equalityConstraintPtr->add(
                    "foot_velocity_" + std::to_string(i),
                    std::move(footVelocity)
                );
            }
        }


        // ====================================================
        // 16. Equality constraint rank diagnostics
        // ====================================================

        if (enableFootVelocity)
        {
            Eigen::JacobiSVD<matrix_t> svd(D);

            const auto singularValues =
                svd.singularValues();

            std::cout
                << "\n========================================\n"
                << "Equality constraint diagnostics\n"
                << "========================================\n";

            std::cout
                << "D rows: " << D.rows() << "\n"
                << "D cols: " << D.cols() << "\n"
                << "D rank: " << svd.rank() << "\n";

            std::cout
                << "Singular values:\n"
                << singularValues.transpose()
                << "\n";

            if (svd.rank() != D.rows())
            {
                throw std::runtime_error(
                    "Foot velocity constraint Jacobian "
                    "does not have full row rank.");
            }

            const double sigmaMax =
                singularValues(0);

            const double sigmaMin =
                singularValues(
                    singularValues.size() - 1);

            std::cout
                << "Maximum singular value: "
                << sigmaMax << "\n";

            std::cout
                << "Minimum singular value: "
                << sigmaMin << "\n";

            if (sigmaMin > 0.0)
            {
                const double conditionNumber =
                    sigmaMax / sigmaMin;

                std::cout
                    << "Condition number: "
                    << conditionNumber
                    << "\n";

                if (conditionNumber > 1e4)
                {
                    std::cerr
                        << "WARNING: Poorly conditioned "
                        << "foot constraint Jacobian.\n";
                }
            }
        }


        // ====================================================
        // 17. Forward rollout settings
        // ====================================================

        rollout::Settings rolloutSettings;

        rolloutSettings.timeStep = 0.005;

        rolloutSettings.absTolODE = 1e-6;
        rolloutSettings.relTolODE = 1e-3;

        rolloutSettings.maxNumStepsPerSecond = 10000;

        rolloutSettings.checkNumericalStability = true;

        TimeTriggeredRollout rollout(
            *problem.dynamicsPtr,
            rolloutSettings
        );


        // ====================================================
        // 18. Standing initializer
        // ====================================================

        StandingInitializer initializer(u_ref);


        // ====================================================
        // 19. MPC settings
        // ====================================================

        mpc::Settings mpcSettings;

        mpcSettings.timeHorizon_ = 0.2;

        mpcSettings.coldStart_ = true;


        // ====================================================
        // 20. DDP settings
        // ====================================================

        ddp::Settings ddpSettings;

        ddpSettings.algorithm_ =
            ddp::Algorithm::SLQ;

        ddpSettings.maxNumIterations_ = 5;

        ddpSettings.nThreads_ = 1;

        ddpSettings.useFeedbackPolicy_ = true;

        ddpSettings.displayInfo_ = true;

        ddpSettings.displayShortSummary_ = true;

        ddpSettings.checkNumericalStability_ = true;

        ddpSettings.debugPrintRollout_ = true;


        // -----------------------------------------------
        // Backward integration settings
        // -----------------------------------------------

        ddpSettings.timeStep_ = 0.005;

        ddpSettings.absTolODE_ = 1e-6;

        ddpSettings.relTolODE_ = 1e-3;


        // -----------------------------------------------
        // Line search
        // -----------------------------------------------

        ddpSettings.strategy_ =
            search_strategy::Type::LINE_SEARCH;

        ddpSettings.lineSearch_.minStepLength =
            0.001;

        ddpSettings.lineSearch_.maxStepLength =
            0.5;


        // -----------------------------------------------
        // Hessian regularization
        // -----------------------------------------------

        ddpSettings.lineSearch_
            .hessianCorrectionStrategy =
                hessian_correction::Strategy::DIAGONAL_SHIFT;

        ddpSettings.lineSearch_
            .hessianCorrectionMultiple =
                1e-3;


        // ====================================================
        // 21. Create MPC controller
        // ====================================================

        GaussNewtonDDP_MPC controller(
            mpcSettings,
            ddpSettings,
            rollout,
            problem,
            initializer
        );

        controller.getSolverPtr()
            ->setReferenceManager(
                referenceManager
            );

        MPC_MRT_Interface mrt(controller);


        // ====================================================
        // 22. Initial system observation
        // ====================================================

        SystemObservation observation;

        observation.time = 0.0;

        observation.state = x_ref;

        observation.input = u_ref;

        observation.mode = STANDING_MODE;


        // ====================================================
        // 23. Solve MPC
        // ====================================================

        std::cout
            << "\n========================================\n"
            << "Starting MPC optimization\n"
            << "========================================\n";

        mrt.resetMpcNode(targets);

        mrt.setCurrentObservation(observation);

        mrt.advanceMpc();

        if (!mrt.updatePolicy())
        {
            throw std::runtime_error(
                "MPC policy unavailable.");
        }


        // ====================================================
        // 24. Evaluate optimal policy
        // ====================================================

        vector_t optimalState;

        vector_t optimalInput;

        size_t mode = STANDING_MODE;

        mrt.evaluatePolicy(
            observation.time,
            observation.state,
            optimalState,
            optimalInput,
            mode
        );

        if (!optimalState.allFinite() ||
            !optimalInput.allFinite())
        {
            throw std::runtime_error(
                "MPC returned non-finite state or input.");
        }

        if (optimalInput.size() !=
            static_cast<Eigen::Index>(INPUT_DIM))
        {
            throw std::runtime_error(
                "Unexpected optimal input dimension.");
        }


        // ====================================================
        // 25. Print optimized contact forces
        // ====================================================

        std::cout
            << std::fixed
            << std::setprecision(4);

        std::cout
            << "\n========================================\n"
            << "MPC RESULTS\n"
            << "========================================\n";

        std::cout
            << "Contact mode: "
            << mode
            << "\n";

        double totalVerticalForce = 0.0;

        vector_t totalForce =
            vector_t::Zero(3);

        for (size_t i = 0; i < NUM_FEET; ++i)
        {
            const vector_t force =
                optimalInput.segment<3>(3 * i);

            totalForce += force;

            totalVerticalForce += force(2);

            std::cout
                << feet[i]
                << ": "
                << force.transpose()
                << " N\n";
        }

        std::cout
            << "\nTotal contact force:\n"
            << totalForce.transpose()
            << " N\n";


        // ====================================================
        // 26. Print desired joint velocities
        // ====================================================

        const vector_t jointVelocities =
            optimalInput.tail(NUM_JOINTS);

        std::cout
            << "\nDesired joint velocities:\n"
            << jointVelocities.transpose()
            << " rad/s\n";

        std::cout
            << "Maximum absolute joint velocity: "
            << jointVelocities.cwiseAbs().maxCoeff()
            << " rad/s\n";


        // ====================================================
        // 27. Force balance
        // ====================================================

        std::cout
            << "\nTotal vertical force: "
            << totalVerticalForce
            << " N\n";

        std::cout
            << "Robot weight: "
            << weight
            << " N\n";

        std::cout
            << "Vertical force error: "
            << totalVerticalForce - weight
            << " N\n";

        std::cout
            << "\nMPC optimization completed.\n";

        if (testMode != "full")
        {
            std::cout
                << "NOTE: Diagnostic mode only. "
                << "Not a complete contact-constrained "
                << "controller.\n";
        }

        return 0;
    }

    catch (const std::exception& e)
    {
        std::cerr
            << "\n========================================\n"
            << "MPC ERROR\n"
            << "========================================\n"
            << e.what()
            << "\n";

        return 1;
    }
}
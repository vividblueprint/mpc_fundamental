#pragma once

#include<memory>
#include<ocs2_oc/oc_problem/OptimalControlProblem.h>
#include<ocs2_oc/rollout/TimeTriggeredRollout.h>
#include<ocs2_oc/synchronized_module/ReferenceManager.h>

#include<ocs2_core/initialization/DefaultInitializer.h>
#include<ocs2_core/cost/QuadraticStateCost.h>
#include<ocs2_core/cost/QuadraticStateInputCost.h>
#include<ocs2_core/soft_constraint/StateInputSoftConstraint.h>
#include<ocs2_core/penalties/penalties/RelaxedBarrierPenalty.h>

#include<mpc_fundamental/10.ocs2_dynamics.hpp>
#include<mpc_fundamental/12.ocs2_constraint.hpp>

namespace mpc_fundamental
{
    class TutorialRobotInterface
    {
    private:
        ocs2::OptimalControlProblem problem_;
        std::unique_ptr<ocs2::TimeTriggeredRollout> rollout_;
        std::shared_ptr<ocs2::ReferenceManager> referenceManager_;
        std::unique_ptr<ocs2::DefaultInitializer> initializer_;

    public:
        TutorialRobotInterface()
        {
            // 1. Dynamic
            problem_.dynamicsPtr = std::make_unique<Ocs2DoubleIntegrator>();

            // 2. Cost matrics 
            ocs2::matrix_t Q(2, 2);
            Q << 10, 0,
                 0, 1;
            
            ocs2::matrix_t R(1, 1);
            R << 0.1;
            
            ocs2::matrix_t Qf = 10.0 * Q;

            // 3.Running cost
            problem_.costPtr->add("tracking", std::make_unique<ocs2::QuadraticStateInputCost>(Q, R));

            // 4. Terminal cost 
            problem_.finalCostPtr->add("terminal", std::make_unique<ocs2::QuadraticStateCost>(Qf));

            // 5. Soft acceleration constraint 
            auto constraint = std::make_unique<AccelerationConstraint>(3.0);
            auto penalty = std::make_unique<ocs2::RelaxedBarrierPenalty>(
                ocs2::RelaxedBarrierPenalty::Config(0.1, 0.01)
            );

            problem_.softConstraintPtr->add(
                "acceleration_limit",
                std::make_unique<ocs2::StateInputSoftConstraint>(
                    std::move(constraint),
                    std::move(penalty)
                )
            );
            
            // 6. Rollout
            rollout_ = std::make_unique<ocs2::TimeTriggeredRollout>(*problem_.dynamicsPtr);

            // 7. Initializer
            initializer_ = std::make_unique<ocs2::DefaultInitializer>(1);

            // 8. Reference manager
            referenceManager_ = std::make_shared<ocs2::ReferenceManager>();
        }

        const ocs2::OptimalControlProblem& getOptimalControlProblem() const
        {
            return problem_;
        }

        const ocs2::RolloutBase & getRollout() const
        {
            return *rollout_;
        }

        const ocs2::Initializer& getInitializer() const
        {
            return *initializer_;
        }
        
        std::shared_ptr<ocs2::ReferenceManager> getReferenceManager() const
        {
            return referenceManager_;
        }
    };
    
}
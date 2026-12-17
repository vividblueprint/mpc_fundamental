#pragma once

#include <ocs2_core/cost/StateInputCost.h>
#include <ocs2_core/reference/TargetTrajectories.h>

namespace mpc_fundamental
{

    class TrackingCost : public ocs2::StateInputCost
    {
    public:
        TrackingCost()
        {
            Q_.resize(2, 2);

            Q_ << 10, 0,
                0, 1;

            R_.resize(1, 1);

            R_ << 0.1;
        }

        TrackingCost *clone() const override
        {
            return new TrackingCost(*this);
        }

        ocs2::scalar_t getValue(
            ocs2::scalar_t time,
            const ocs2::vector_t &state,
            const ocs2::vector_t &input,
            const ocs2::TargetTrajectories &targets,
            const ocs2::PreComputation &preComp) const override
        {
            ocs2::vector_t ex = state - targets.getDesiredState(time);
            ocs2::vector_t eu = input - targets.getDesiredInput(time);

            return 0.5 * ex.dot(Q_ * ex) + 0.5 * eu.dot(R_ * eu);
        }

        ocs2::ScalarFunctionQuadraticApproximation
        getQuadraticApproximation(
            ocs2::scalar_t time,
            const ocs2::vector_t &state,
            const ocs2::vector_t &input,
            const ocs2::TargetTrajectories &targets,
            const ocs2::PreComputation &preComp) const override
        {
            ocs2::vector_t ex = state - targets.getDesiredState(time);
            ocs2::vector_t eu = input - targets.getDesiredInput(time);

            ocs2::ScalarFunctionQuadraticApproximation
                approx(2, 1);

            // Cost value
            approx.f = getValue(time, state, input, targets, preComp);

            // Gradients
            approx.dfdx = Q_ * ex;

            approx.dfdu = R_ * eu;

            // Hessians
            approx.dfdxx = Q_;

            approx.dfduu = R_;

            // Mixed derivative
            approx.dfdux.setZero();

            return approx;
        }

    private:
        ocs2::matrix_t Q_;
        ocs2::matrix_t R_;
    };

}
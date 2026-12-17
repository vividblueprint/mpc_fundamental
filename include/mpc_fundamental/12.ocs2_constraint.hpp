#pragma once

#include <ocs2_core/constraint/StateInputConstraint.h>

namespace mpc_fundamental
{

    class AccelerationConstraint
        : public ocs2::StateInputConstraint
    {
    public:
        explicit AccelerationConstraint(double limit = 3.0)
            : StateInputConstraint(
                  ocs2::ConstraintOrder::Linear),
              limit_(limit)
        {
        }

        AccelerationConstraint *clone() const override
        {
            return new AccelerationConstraint(*this);
        }

        size_t getNumConstraints(
            ocs2::scalar_t time) const override
        {
            return 2;
        }

        ocs2::vector_t getValue(
            ocs2::scalar_t time,
            const ocs2::vector_t &state,
            const ocs2::vector_t &input,
            const ocs2::PreComputation &preComp) const override
        {
            ocs2::vector_t h(2);

            h << limit_ - input(0),
                limit_ + input(0);

            return h;
        }

        ocs2::VectorFunctionLinearApproximation
        getLinearApproximation(
            ocs2::scalar_t time,
            const ocs2::vector_t &state,
            const ocs2::vector_t &input,
            const ocs2::PreComputation &preComp) const override
        {
            ocs2::VectorFunctionLinearApproximation approx(
                2, state.size(), input.size());

            approx.f = getValue(
                time, state, input, preComp);

            approx.dfdx.setZero();

            approx.dfdu.setZero();

            approx.dfdu(0, 0) = -1.0;
            approx.dfdu(1, 0) = 1.0;

            return approx;
        }

    private:
        double limit_;
    };

}
#pragma once

#include <memory>
#include <stdexcept>

#include <ocs2_core/constraint/StateInputConstraint.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>

#include "mpc_fundamental/20.gait_scheduler.hpp"

namespace mpc_fundamental
{

class ContactForceConstraint
    : public ocs2::StateInputConstraint
{
public:

    ContactForceConstraint(
        std::shared_ptr<ocs2::ReferenceManager> manager,
        size_t foot,
        bool swing,
        double mu = 0.6)
        : StateInputConstraint(
              ocs2::ConstraintOrder::Linear),
          manager_(manager),
          foot_(foot),
          swing_(swing),
          mu_(mu)
    {
        if (!manager_ || foot_ >= 4 || mu_ <= 0.0)
        {
            throw std::invalid_argument(
                "Invalid contact constraint");
        }
    }

    ContactForceConstraint* clone() const override
    {
        return new ContactForceConstraint(*this);
    }

    bool isActive(
        ocs2::scalar_t time) const override
    {
        auto mode =
            manager_->getModeSchedule()
                .modeAtTime(time);

        auto contacts = GaitScheduler::decode(mode);

        return swing_
            ? !contacts[foot_]
            : contacts[foot_];
    }

    size_t getNumConstraints(
        ocs2::scalar_t time) const override
    {
        return swing_ ? 3 : 5;
    }

    ocs2::matrix_t forceMatrix() const
    {
        if (swing_)
        {
            return ocs2::matrix_t::Identity(3, 3);
        }

        ocs2::matrix_t C(5, 3);

        C <<  0,  0, 1,
             -1, -1, mu_,
             -1,  1, mu_,
              1, -1, mu_,
              1,  1, mu_;

        return C;
    }

    ocs2::vector_t getValue(
        ocs2::scalar_t time,
        const ocs2::vector_t& state,
        const ocs2::vector_t& input,
        const ocs2::PreComputation& preComp
    ) const override
    {
        return forceMatrix()
            * input.segment<3>(3 * foot_);
    }

    ocs2::VectorFunctionLinearApproximation
    getLinearApproximation(
        ocs2::scalar_t time,
        const ocs2::vector_t& state,
        const ocs2::vector_t& input,
        const ocs2::PreComputation& preComp
    ) const override
    {
        size_t n = getNumConstraints(time);

        ocs2::VectorFunctionLinearApproximation
            approx(n, state.size(), input.size());

        approx.f =
            getValue(time, state, input, preComp);

        approx.dfdx.setZero();
        approx.dfdu.setZero();

        approx.dfdu.block(
            0, 3 * foot_, n, 3) = forceMatrix();

        return approx;
    }

private:

    std::shared_ptr<ocs2::ReferenceManager> manager_;

    size_t foot_;
    bool swing_;
    double mu_;
};

}
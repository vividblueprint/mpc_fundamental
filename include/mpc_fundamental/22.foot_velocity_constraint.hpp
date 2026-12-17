#pragma once

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

#include "mpc_fundamental/19.quadruped_dynamics.hpp"
#include "mpc_fundamental/22.contact_constraints.hpp"

namespace mpc_fundamental
{

class FootVelocityConstraint
    : public ocs2::StateInputConstraint
{
public:

    FootVelocityConstraint(
        std::shared_ptr<ocs2::ReferenceManager> manager,
        const QuadrupedDynamics& dynamics,
        const pinocchio::Model& model,
        const std::string& footName,
        size_t footIndex)
        : StateInputConstraint(
              ocs2::ConstraintOrder::Linear),
          manager_(manager),
          dynamics_(dynamics),
          model_(model),
          footIndex_(footIndex)
    {
        if (!model_.existFrame(footName))
        {
            throw std::runtime_error(
                "Missing frame: " + footName);
        }

        frameId_ = model_.getFrameId(footName);
    }

    FootVelocityConstraint* clone() const override
    {
        return new FootVelocityConstraint(*this);
    }

    bool isActive(
        ocs2::scalar_t time) const override
    {
        auto mode =
            manager_->getModeSchedule()
                .modeAtTime(time);

        return GaitScheduler::decode(mode)[footIndex_];
    }

    size_t getNumConstraints(
        ocs2::scalar_t time) const override
    {
        return 3;
    }

    ocs2::vector_t getValue(
        ocs2::scalar_t time,
        const ocs2::vector_t& x,
        const ocs2::vector_t& u,
        const ocs2::PreComputation& preComp
    ) const override
    {
        ocs2::vector_t q = x.tail(18);

        ocs2::vector_t v =
            dynamics_.computeFlowMap(
                time, x, u).tail(18);

        pinocchio::Data data(model_);

        Eigen::Matrix<double, 6, Eigen::Dynamic> J;

        J.setZero(6, model_.nv);

        pinocchio::computeFrameJacobian(
            model_,
            data,
            q,
            frameId_,
            pinocchio::LOCAL_WORLD_ALIGNED,
            J
        );

        return J.topRows(3) * v;
    }

    ocs2::VectorFunctionLinearApproximation
    getLinearApproximation(
        ocs2::scalar_t time,
        const ocs2::vector_t& x,
        const ocs2::vector_t& u,
        const ocs2::PreComputation& preComp
    ) const override
    {
        const double eps = 1e-6;

        ocs2::VectorFunctionLinearApproximation
            approx(3, x.size(), u.size());

        approx.f = getValue(time, x, u, preComp);

        // State Jacobian
        for (int i = 0; i < x.size(); ++i)
        {
            ocs2::vector_t xp = x;
            ocs2::vector_t xm = x;

            xp(i) += eps;
            xm(i) -= eps;

            approx.dfdx.col(i) =
                (getValue(time, xp, u, preComp)
                - getValue(time, xm, u, preComp))
                / (2.0 * eps);
        }

        // Input Jacobian
        for (int i = 0; i < u.size(); ++i)
        {
            ocs2::vector_t up = u;
            ocs2::vector_t um = u;

            up(i) += eps;
            um(i) -= eps;

            approx.dfdu.col(i) =
                (getValue(time, x, up, preComp)
                - getValue(time, x, um, preComp))
                / (2.0 * eps);
        }

        return approx;
    }

private:

    std::shared_ptr<ocs2::ReferenceManager> manager_;

    mutable QuadrupedDynamics dynamics_;

    pinocchio::Model model_;

    pinocchio::FrameIndex frameId_;

    size_t footIndex_;
};

}
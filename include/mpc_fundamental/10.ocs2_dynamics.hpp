#pragma once

#include <ocs2_core/dynamics/SystemDynamicsBase.h>

namespace mpc_fundamental
{

class Ocs2DoubleIntegrator : public ocs2::SystemDynamicsBase
{
public:

    using ocs2::SystemDynamicsBase::computeFlowMap;
    using ocs2::SystemDynamicsBase::linearApproximation;

    Ocs2DoubleIntegrator() = default;

    Ocs2DoubleIntegrator* clone() const override
    {
        return new Ocs2DoubleIntegrator(*this);
    }

    ocs2::vector_t computeFlowMap(
        ocs2::scalar_t time,
        const ocs2::vector_t& state,
        const ocs2::vector_t& input,
        const ocs2::PreComputation& preComp) override
    {
        ocs2::vector_t dx(2);

        dx << state(1), input(0);
        // dx << state(1), -9.81 * std::sin(state(0)) + input(0);

        return dx;
    }

    ocs2::VectorFunctionLinearApproximation linearApproximation(
        ocs2::scalar_t time,
        const ocs2::vector_t& state,
        const ocs2::vector_t& input,
        const ocs2::PreComputation& preComp) override
    {
        ocs2::VectorFunctionLinearApproximation approx(2, 2, 1);

        // Dynamics
        approx.f = computeFlowMap(time, state, input, preComp);

        // State Jacobian
        approx.dfdx << 0, 1,
                       0, 0;

        // approx.dfdx << 0, 1,
        //                -9.81 * std::cos(state(0)), 0;

        // Input Jacobian
        approx.dfdu << 0,
                       1;
                       
        return approx;
    }
};

}
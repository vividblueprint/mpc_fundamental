#pragma once

#include <ocs2_core/dynamics/SystemDynamicsBase.h>

#include <ocs2_centroidal_model/PinocchioCentroidalDynamicsAD.h>

namespace mpc_fundamental
{

class QuadrupedDynamics : public ocs2::SystemDynamicsBase
{
public:

    using SystemDynamicsBase::computeFlowMap;
    using SystemDynamicsBase::linearApproximation;

    QuadrupedDynamics(
        const ocs2::PinocchioInterface& interface,
        const ocs2::CentroidalModelInfo& info,
        const std::string& modelName)
        : dynamics_(
            interface,
            info,
            modelName,
            "/tmp/ocs2_tutorials",
            true,
            true)
    {
    }

    QuadrupedDynamics* clone() const override
    {
        return new QuadrupedDynamics(*this);
    }

    ocs2::vector_t computeFlowMap(
        ocs2::scalar_t time,
        const ocs2::vector_t& state,
        const ocs2::vector_t& input,
        // const ocs2::PreComputation& preComp) override
        const ocs2::PreComputation& /*preComp*/) override
    {
        return dynamics_.getValue(time, state, input);
    }

    ocs2::VectorFunctionLinearApproximation
    linearApproximation(
        ocs2::scalar_t time,
        const ocs2::vector_t& state,
        const ocs2::vector_t& input,
        // const ocs2::PreComputation& preComp) override
        const ocs2::PreComputation& /*preComp*/) override
    {
        return dynamics_.getLinearApproximation(
            time, state, input);
    }

private:

    ocs2::PinocchioCentroidalDynamicsAD dynamics_;
};

}
#pragma once

#include <ocs2_core/dynamics/SystemDynamicsBaseAD.h>

namespace mpc_fundamental
{

    class PendulumDynamicsAD
        : public ocs2::SystemDynamicsBaseAD
    {
    public:
        PendulumDynamicsAD(bool recompile = true)
        {
            initialize(
                2,                     // State dimension
                1,                     // Input dimension
                "tutorial_pendulum",   // Model name
                "/tmp/ocs2_tutorials", // Model folder
                recompile,             // Recompile library
                true                   // Verbose
            );
        }

        PendulumDynamicsAD *clone() const override
        {
            return new PendulumDynamicsAD(*this);
        }

    protected:
        ocs2::ad_vector_t systemFlowMap(
            ocs2::ad_scalar_t time,
            const ocs2::ad_vector_t &state,
            const ocs2::ad_vector_t &input,
            const ocs2::ad_vector_t &parameters) const override
        {
            ocs2::ad_vector_t dx(2);

            dx(0) = state(1);

            dx(1) =
                -9.81 * CppAD::sin(state(0)) + input(0);

            return dx;
        }
    };

}
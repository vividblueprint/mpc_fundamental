#pragma once

#include <ocs2_core/reference/TargetTrajectories.h>

namespace mpc_fundamental
{

class ReferenceGenerator
{
public:

    static ocs2::TargetTrajectories positionTarget(
        double time,
        double position,
        double horizon = 2.0)
    {
        ocs2::vector_t x_ref(2);
        x_ref << position, 0.0;

        ocs2::vector_t u_ref = ocs2::vector_t::Zero(1);

        return ocs2::TargetTrajectories(
            {time, time + horizon},
            {x_ref, x_ref},
            {u_ref, u_ref}
        );
    }

    static ocs2::TargetTrajectories velocityTarget(
        double time,
        double position,
        double velocity,
        double horizon = 2.0)
    {
        ocs2::vector_t x_start(2);
        x_start << position, velocity;

        ocs2::vector_t x_end(2);
        x_end << position + velocity * horizon, velocity;

        ocs2::vector_t u_ref = ocs2::vector_t::Zero(1);

        return ocs2::TargetTrajectories(
            {time, time + horizon},
            {x_start, x_end},
            {u_ref, u_ref}
        );
    }
};

}
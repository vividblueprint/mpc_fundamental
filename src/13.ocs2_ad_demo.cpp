#include <iostream>

#include <ocs2_core/PreComputation.h>

#include "mpc_fundamental/13.pendulum_dynamics_ad.hpp"

int main()
{
    mpc_fundamental::PendulumDynamicsAD dynamics(true);

    ocs2::PreComputation preComp;

    ocs2::vector_t x(2);
    x << 0.5, 0.2;

    ocs2::vector_t u(1);
    u << 1.0;

    auto approx = dynamics.linearApproximation(0.0, x, u, preComp);

    std::cout << "Dynamics:\n"  << approx.f << "\n";
    std::cout << "State Jacobian A:\n" << approx.dfdx << "\n";
    std::cout << "Input Jacobian B:\n" << approx.dfdu << "\n";

    return 0;
}
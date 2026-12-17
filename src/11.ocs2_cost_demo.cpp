#include <iostream>

#include <ocs2_core/PreComputation.h>
#include <ocs2_core/cost/QuadraticStateCost.h>

#include "mpc_fundamental/11.ocs2_cost.hpp"

int main()
{
    mpc_fundamental::TrackingCost cost;

    ocs2::PreComputation preComp;

    // Current state
    ocs2::vector_t x(2);
    x << 2.0, 1.0;

    // Current input
    ocs2::vector_t u(1);
    u << 2.0;

    // Desired state
    ocs2::vector_t x_ref(2);
    x_ref << 5.0, 0.0;

    // Desired input
    ocs2::vector_t u_ref(1);
    u_ref << 0.0;

    // Constant reference trajectory
    ocs2::TargetTrajectories targets(
        {0.0, 10.0},
        {x_ref, x_ref},
        {u_ref, u_ref}
    );

    auto approx = cost.getQuadraticApproximation(0.0, x, u, targets, preComp);

    std::cout << "Cost:\n" << approx.f << "\n";
    std::cout << "State gradient:\n" << approx.dfdx << "\n";
    std::cout << "Input gradient:\n" << approx.dfdu << "\n";
    std::cout << "State Hessian:\n" << approx.dfdxx << "\n";
    std::cout << "Input Hessian:\n" << approx.dfduu << "\n";
    std::cout << "Mixed Hessian:\n" << approx.dfdux << "\n";

    // Terminal cost
    ocs2::matrix_t Qf(2, 2);

    Qf << 100, 0,
          0, 10;

    ocs2::QuadraticStateCost finalCost(Qf);
    
    std::cout << "Terminal cost:\n" << finalCost.getValue(0.0, x, targets, preComp) << "\n";

    return 0;
}
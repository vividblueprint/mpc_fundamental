#include <iostream>

#include "mpc_fundamental/12.ocs2_constraint.hpp"

int main()
{
    mpc_fundamental::AccelerationConstraint constraint(3.0);

    ocs2::PreComputation preComp;

    ocs2::vector_t x(2);
    x << 0.0, 0.0;

    ocs2::vector_t u(1);

    for (double value : {-4.0, -2.0, 0.0, 2.0, 4.0})
    {
        u(0) = value;

        auto h = constraint.getValue(
            0.0, x, u, preComp);

        bool feasible = (h.array() >= 0).all();

        std::cout
            << "Input: " << value
            << " | Constraint: " << h.transpose()
            << " | Feasible: " << std::boolalpha
            << feasible << "\n";
    }

    auto approx = constraint.getLinearApproximation(0.0, x, u, preComp);

    std::cout << "\ndhdx:\n"
              << approx.dfdx << "\n";
    std::cout << "\ndhdu:\n"
              << approx.dfdu << "\n";

    return 0;
}
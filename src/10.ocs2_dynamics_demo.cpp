#include <iostream>
#include <mpc_fundamental/10.ocs2_dynamics.hpp>

int main()
{
    mpc_fundamental::Ocs2DoubleIntegrator dynamics;

    ocs2::vector_t x(2);
    x << 1.0, 2.0;

    ocs2::vector_t u(1);
    u << 3.0;

    double time = 0.0;

    auto dx = dynamics.computeFlowMap(time, x, u);
    auto approx = dynamics.linearApproximation(time, x, u);

    std::cout << "State:\n"
              << x << "\n";
    std::cout << "Input:\n"
              << u << "\n";
    std::cout << "Dynamics:\n"
              << dx << "\n";
    std::cout << "A:\n"
              << approx.dfdx << "\n";
    std::cout << "B:\n"
              << approx.dfdu << "\n";

    return 0;
}
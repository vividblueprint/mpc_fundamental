#include <iostream>

#include <mpc_fundamental/15.reference_generator.hpp>

int main()
{
    auto targets = mpc_fundamental::ReferenceGenerator::velocityTarget(
            0.0,  // Current time
            0.0,  // Initial reference position
            1.5,  // Desired velocity
            2.0   // Horizon
        );

    for (double t = 0.0; t <= 2.0; t += 0.5)
    {
        auto x_ref = targets.getDesiredState(t);
        auto u_ref = targets.getDesiredInput(t);

        std::cout
            << "Time: " << t
            << " | State: " << x_ref.transpose()
            << " | Input: " << u_ref.transpose()
            << "\n";
    }

    return 0;
}
#include <iostream>
#include <Eigen/Dense>
#include <mpc_fundamental/04.dynamics.hpp>

int main()
{
    mpc_fundamental::DoubleIntegrator model;

    double dt = 0.1;
    double u = 1.0;

    Eigen::Vector2d x_euler(0.0, 0.0);
    Eigen::Vector2d x_exact(0.0, 0.0);

    Eigen::Matrix2d Ad;
    Ad << 1, dt,
        0, 1;

    Eigen::Vector2d Bd;
    Bd << 0.5 * dt * dt,
        dt;

    for (int i = 0; i < 20; ++i)
    {
        // Euler integration
        x_euler = model.step(x_euler, u, dt);

        // Exact discrete dynamics
        x_exact = Ad * x_exact + Bd * u;

        std::cout
            << "Time: " << (i + 1) * dt
            << " | Euler: " << x_euler.transpose()
            << " | Exact: " << x_exact.transpose()
            << std::endl;
    }

    return 0;
}
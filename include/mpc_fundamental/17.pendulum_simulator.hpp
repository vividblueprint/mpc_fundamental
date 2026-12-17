#pragma once

#include <cmath>
#include <Eigen/Dense>

namespace mpc_fundamental
{

    class PendulumSimulator
    {
    public:
        Eigen::Vector2d dynamics(
            const Eigen::Vector2d &x,
            double u) const
        {
            Eigen::Vector2d dx;

            dx << x(1),
                -9.81 * std::sin(x(0)) - 0.2 * x(1) + u;

            return dx;
        }

        Eigen::Vector2d step(
            const Eigen::Vector2d &x,
            double u,
            double dt) const
        {
            // RK4 integration
            Eigen::Vector2d k1 = dynamics(x, u);
            Eigen::Vector2d k2 = dynamics(x + 0.5 * dt * k1, u);
            Eigen::Vector2d k3 = dynamics(x + 0.5 * dt * k2, u);
            Eigen::Vector2d k4 = dynamics(x + dt * k3, u);

            return x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
        }
    };

}
#pragma once

#include <Eigen/Dense>

namespace mpc_fundamental
{

class DoubleIntegrator
{
public:
    Eigen::Vector2d computeFlowMap(
        const Eigen::Vector2d& x,
        double u) const;

    Eigen::Vector2d step(
        const Eigen::Vector2d& x,
        double u,
        double dt) const;
};

}
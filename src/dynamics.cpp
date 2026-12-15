#include "mpc_tutorials/dynamics.hpp"

namespace mpc_tutorials
{

Eigen::Vector2d DoubleIntegrator::computeFlowMap(
    const Eigen::Vector2d& x,
    double u) const
{
    Eigen::Vector2d dx;

    dx << x(1), u;

    return dx;
}

Eigen::Vector2d DoubleIntegrator::step(
    const Eigen::Vector2d& x,
    double u,
    double dt) const
{
    return x + dt * computeFlowMap(x, u);
}

}
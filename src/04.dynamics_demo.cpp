#include <iostream>
#include "mpc_fundamental/04.dynamics.hpp"

int main()
{
    mpc_fundamental::DoubleIntegrator model;

    Eigen::Vector2d x(0.0, 0.0);

    x = model.step(x, 2.0, 0.1);

    std::cout << x.transpose() << std::endl;

    return 0;
}
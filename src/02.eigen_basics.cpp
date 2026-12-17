#include <iostream>
#include <Eigen/Dense>

using Eigen::Vector2d;
using Eigen::Matrix2d;

Vector2d dynamics(const Vector2d& x, double u)
{
    Matrix2d A;
    A << 0, 1,
         0, 0;

    Vector2d B;
    B << 0, 1;

    return A * x + B * u;
}

double computeCost(
    const Vector2d& x,
    const Vector2d& x_ref,
    double u)
{
    Matrix2d Q;
    Q << 10, 0,
          0, 1;

    double R = 0.1;

    Vector2d error = x - x_ref;

    return error.dot(Q * error) + R * u * u;
}

int main()
{
    Vector2d x(0.0, 0.0);
    Vector2d x_ref(5.0, 0.0);

    double u = 1.0;
    double dt = 0.1;

    for (int i = 0; i < 20; ++i)
    {
        x += dt * dynamics(x, u);

        double cost = computeCost(x, x_ref, u);

        std::cout
            << "Time: " << (i + 1) * dt
            << " | Position: " << x(0)
            << " | Velocity: " << x(1)
            << " | Cost: " << cost
            << std::endl;
    }

    Eigen::Matrix3d R = Eigen::AngleAxisd(.3, Eigen::Vector3d::UnitY()).toRotationMatrix();
    std::cout
        << "Projected gravity: "
        << (R.transpose() * Eigen::Vector3d(0, 0, -1)).transpose()
        << std::endl;

    return 0;
}
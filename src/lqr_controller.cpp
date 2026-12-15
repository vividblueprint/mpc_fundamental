#include <iostream>
#include <Eigen/Dense>

int main()
{
    double dt = 0.1;

    // Discrete system dynamics
    Eigen::Matrix2d A;
    A << 1, dt,
         0, 1;

    Eigen::Vector2d B;
    B << 0.5 * dt * dt, dt;

    // Cost weights
    Eigen::Matrix2d Q;
    Q << 10, 0,
          0, 1;

    double R = 0.1;

    // Initialize Riccati matrix
    Eigen::Matrix2d P = Q;

    bool converged = false;

    // Solve the Riccati equation iteratively
    for (int i = 0; i < 10000; ++i)
    {
        double S = R + B.dot(P * B);

        Eigen::RowVector2d K = (B.transpose() * P * A) / S;

        Eigen::Matrix2d P_new =
            Q + A.transpose() * P * A
              - A.transpose() * P * B * K;

        double error = (P_new - P).norm();

        P = P_new;

        if (error < 1e-9)
        {
            converged = true;
            break;
        }
    }

    if (!converged)
    {
        std::cerr << "Riccati iteration failed\n";
        return 1;
    }

    // Calculate optimal feedback gain
    Eigen::RowVector2d K =
        (B.transpose() * P * A)
        / (R + B.dot(P * B));

    std::cout << "Optimal P:\n" << P << "\n";
    std::cout << "Optimal K:\n" << K << "\n";

    // Initial and desired states
    Eigen::Vector2d x(0.0, 0.0);
    Eigen::Vector2d x_ref(5.0, 0.0);

    // Closed-loop simulation
    for (int i = 0; i < 100; ++i)
    {
        double u = -(K * (x - x_ref))(0);

        x = A * x + B * u;

        std::cout
            << "Time: " << (i + 1) * dt
            << " | State: " << x.transpose()
            << " | Input: " << u
            << "\n";
    }

    return 0;
}
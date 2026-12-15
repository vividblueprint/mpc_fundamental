#include <iostream>
#include <vector>
#include <Eigen/Dense>

int main()
{
    double dt = 0.1;
    int N = 20;

    // Discrete system dynamics
    Eigen::Matrix2d A;
    A << 1, dt,
         0, 1;

    Eigen::Vector2d B;
    B << 0.5 * dt * dt, dt;

    // Running cost
    Eigen::Matrix2d Q;
    Q << 10, 0,
          0, 1;

    double R = 0.1;

    // Terminal cost
    Eigen::Matrix2d Qf = 10.0 * Q;

    // Store Riccati matrices and feedback gains
    std::vector<Eigen::Matrix2d> P(N + 1);
    std::vector<Eigen::RowVector2d> K(N);

    P[N] = Qf;

    // Backward pass
    for (int k = N - 1; k >= 0; --k)
    {
        double S = R + B.dot(P[k + 1] * B);

        K[k] = (B.transpose() * P[k + 1] * A) / S;
        P[k] = Q + A.transpose() * P[k + 1] * A - A.transpose() * P[k + 1] * B * K[k];
    }

    // Initial and target states
    Eigen::Vector2d x(0.0, 0.0);
    Eigen::Vector2d x_ref(5.0, 0.0);

    double total_cost = 0.0;

    // Forward pass
    for (int k = 0; k < N; ++k)
    {
        Eigen::Vector2d error = x - x_ref;

        // Optimal control
        double u = -(K[k] * error)(0);

        // Running cost
        total_cost += error.dot(Q * error) + R * u * u;

        std::cout
            << "Time: " << k * dt
            << " | State: " << x.transpose()
            << " | Input: " << u
            << "\n";

        // Predict next state
        x = A * x + B * u;
    }

    // Terminal cost
    Eigen::Vector2d error = x - x_ref;

    total_cost += error.dot(Qf * error);

    std::cout << "\nFinal state: " << x.transpose() << "\n";
    std::cout << "Total cost: " << total_cost << "\n";

    return 0;
}
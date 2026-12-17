#include <iostream>
#include <Eigen/Dense>

int main()
{
    const double dt = 0.1;
    const int N = 20;

    // System dynamics
    Eigen::Matrix2d A;
    A << 1, dt,
         0, 1;

    Eigen::Vector2d B;
    B << 0.5 * dt * dt, dt;

    // Cost weights
    Eigen::Matrix2d Q;
    Q << 10, 0,
          0, 1;

    Eigen::Matrix2d Qf = 10.0 * Q;

    double R = 0.1;

    // Input constraints
    double u_min = -3.0;
    double u_max = 3.0;

    // Prediction matrices
    Eigen::MatrixXd Sx = Eigen::MatrixXd::Zero(2 * N, 2);
    Eigen::MatrixXd Su = Eigen::MatrixXd::Zero(2 * N, N);

    Eigen::Matrix2d A_power = Eigen::Matrix2d::Identity();

    for (int k = 0; k < N; ++k)
    {
        A_power = A * A_power;

        Sx.block<2, 2>(2 * k, 0) = A_power;

        Eigen::Vector2d AB = B;

        for (int j = k; j >= 0; --j)
        {
            Su.block<2, 1>(2 * k, j) = AB;

            AB = A * AB;
        }
    }

    // Horizon cost matrix
    Eigen::MatrixXd Q_bar = Eigen::MatrixXd::Zero(2 * N, 2 * N);

    for (int k = 0; k < N; ++k)
    {
        Q_bar.block<2, 2>(2 * k, 2 * k) = (k == N - 1) ? Qf : Q;
    }

    // Hessian of the optimization problem
    Eigen::MatrixXd H = 2.0 * (Su.transpose() * Q_bar * Su + R * Eigen::MatrixXd::Identity(N, N));

    // Gradient descent step size
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(H);

    double alpha = 1.0 / solver.eigenvalues().maxCoeff();

    // Initial and target states
    Eigen::Vector2d x(0.0, 0.0);
    Eigen::Vector2d x_ref(5.0, 0.0);

    Eigen::VectorXd X_ref = x_ref.replicate(N, 1);

    // Initial control trajectory
    Eigen::VectorXd U = Eigen::VectorXd::Zero(N);

    // Receding-horizon MPC loop
    for (int step = 0; step < 100; ++step)
    {
        // Update cost using current measured state
        Eigen::VectorXd b = 2.0 * Su.transpose() * Q_bar * (Sx * x - X_ref);

        // Solve constrained optimization problem
        for (int iter = 0; iter < 1000; ++iter)
        {
            Eigen::VectorXd gradient = H * U + b;

            Eigen::VectorXd U_new = (U - alpha * gradient).cwiseMax(u_min).cwiseMin(u_max);

            double error = (U_new - U).norm();

            U = U_new;

            if (error < 1e-7)
                break;
        }

        // Apply only the first optimized input
        double u = U(0);

        // Simulate the robot
        x = A * x + B * u;

        std::cout
            << "Time: " << (step + 1) * dt
            << " | Position: " << x(0)
            << " | Velocity: " << x(1)
            << " | Input: " << u
            << "\n";

        // Warm-start the next optimization
        U.head(N - 1) = U.tail(N - 1).eval();
    }

    return 0;
}
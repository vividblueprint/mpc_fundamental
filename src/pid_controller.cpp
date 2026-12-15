#include <iostream>
#include <fstream>
#include <Eigen/Dense>

int main()
{
    double dt = 0.01;

    // Continuous dynamics
    Eigen::Matrix2d A;
    A << 0, 1,
         0, 0;

    Eigen::Vector2d B;
    B << 0, 1;

    // Exact discrete dynamics
    Eigen::Matrix2d Ad;
    Ad << 1, dt,
          0, 1;

    Eigen::Vector2d Bd;
    Bd << 0.5 * dt * dt,
          dt;

    // Feedback gains
    Eigen::RowVector2d K;
    K << 2.0, 3.0;

    // Continuous closed-loop matrix
    Eigen::Matrix2d A_cl = A - B * K;

    Eigen::EigenSolver<Eigen::Matrix2d> solver(A_cl);

    std::cout << "Closed-loop eigenvalues:\n"
              << solver.eigenvalues()
              << std::endl;

    // Initial and target states
    Eigen::Vector2d x(0.0, 0.0);
    Eigen::Vector2d x_ref(5.0, 0.0);

    std::ofstream file("/tmp/pid_result.csv");

    file << "time,position,velocity,input\n";

    for (int i = 0; i < 1000; ++i)
    {
        double t = i * dt;

        // State feedback controller
        double u = -(K * (x - x_ref))(0);

        file << t << ","
             << x(0) << ","
             << x(1) << ","
             << u << "\n";

        // Update system
        x = Ad * x + Bd * u;

        if (i % 100 == 0)
        {
            std::cout
                << "Time: " << (i + 1) * dt
                << " | State: " << x.transpose()
                << std::endl;
        }
    }

    file.close();

    std::cout << "Final state: "
              << x.transpose()
              << std::endl;

    return 0;
}
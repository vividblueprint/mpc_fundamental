#include <iostream>
#include <fstream>

#include "mpc_fundamental/21.swing_trajectory.hpp"

int main()
{
    Eigen::Vector3d start(0.0, 0.0, 0.0);
    Eigen::Vector3d end(0.20, 0.0, 0.0);

    double duration = 0.25;
    double height = 0.05;

    std::ofstream file("/tmp/swing.csv");

    file << "time,x,y,z,vx,vy,vz,ax,ay,az\n";

    for (int i = 0; i <= 100; ++i)
    {
        double t = duration * i / 100.0;

        auto swing =
            mpc_fundamental::SwingTrajectory::evaluate(
                start, end, height, duration, t);

        std::cout
            << t << " | "
            << swing.position.transpose()
            << "\n";

        file << t << ","
             << swing.position.x() << ","
             << swing.position.y() << ","
             << swing.position.z() << ","
             << swing.velocity.x() << ","
             << swing.velocity.y() << ","
             << swing.velocity.z() << ","
             << swing.acceleration.x() << ","
             << swing.acceleration.y() << ","
             << swing.acceleration.z() << "\n";
    }

    return 0;
}
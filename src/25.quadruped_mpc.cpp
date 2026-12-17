#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include "mpc_fundamental/mvrgo_stance.hpp"
#include "mpc_fundamental/standing_mpc.hpp"

namespace
{
using namespace mpc_fundamental;

StandingModel loadStandingModel(const std::string& urdf)
{
    pinocchio::Model model;
    pinocchio::urdf::buildModel(urdf, pinocchio::JointModelFreeFlyer(), model);
    const Eigen::VectorXd q = mpc_fundamental::mvrgoStance(model);
    pinocchio::Data data(model);
    const Eigen::VectorXd v = Eigen::VectorXd::Zero(model.nv);
    pinocchio::ccrba(model, data, q, v);
    pinocchio::framesForwardKinematics(model, data, q);

    StandingModel robot{data.Ig.mass(), data.com[0], data.Ig.inertia().matrix(), {}};
    for (std::size_t i = 0; i < robot.feet.size(); ++i)
        robot.feet[i] = data.oMf[model.getBodyId(mpc_fundamental::mvrgoFeet[i])].translation();

    if (!(robot.mass > 0.0) || !robot.inertia.allFinite() ||
        robot.inertia.llt().info() != Eigen::Success || !robot.com.allFinite())
        throw std::runtime_error("Invalid mass, CoM or inertia in URDF");
    return robot;
}

State simulateStep(const StandingModel& robot, const State& state, const Forces& forces)
{
    Eigen::Vector3d force(0.0, 0.0, -robot.mass * gravity);
    Eigen::Vector3d moment = Eigen::Vector3d::Zero();
    const Eigen::Vector3d com = robot.com + state.head<3>();
    for (int i = 0; i < 4; ++i)
    {
        force += forces.segment<3>(3 * i);
        moment += (robot.feet[i] - com).cross(forces.segment<3>(3 * i));
    }

    State next = state;
    Eigen::Matrix<double, 6, 1> acceleration;
    acceleration << force / robot.mass, robot.inertia.llt().solve(moment);
    next.head<6>() += dt * state.tail<6>() + (0.5 * dt * dt) * acceleration;
    next.tail<6>() += dt * acceleration;
    return next;
}
}  // namespace

int main(int argc, char** argv)
try
{
    if (argc > 3 || (argc > 1 && std::string(argv[1]) == "--help"))
    {
        std::cout << "Usage: mvrgo_standing_mpc [mvrgo_rl.urdf] [output.csv]\n";
        return argc > 3 ? 1 : 0;
    }
    const std::string urdf = argc > 1 ? argv[1]
        : ament_index_cpp::get_package_share_directory("mvrgo_description") + "/urdf/mvrgo_rl.urdf";
    const StandingModel robot = loadStandingModel(urdf);
    StandingMpc mpc(robot);

    std::ofstream csv;
    if (argc == 3)
    {
        csv.open(argv[2]);
        if (!csv)
            throw std::runtime_error("Cannot open CSV output");
        csv << "time,com_dx,com_dy,com_dz,roll,pitch,yaw,vx,vy,vz,wx,wy,wz";
        for (const auto& foot : mpc_fundamental::mvrgoFeet)
            csv << ',' << foot << "_fx," << foot << "_fy," << foot << "_fz";
        csv << '\n';
    }

    std::cout << std::fixed << std::setprecision(5)
              << "Mass [kg] " << robot.mass << " | Nominal CoM [m] " << robot.com.transpose() << '\n'
              << "Nominal vertical load [N] (FL, FR, RL, RR)";
    for (int i = 0; i < 4; ++i)
        std::cout << ' ' << mpc.equilibrium(3 * i + 2);
    std::cout << "\nHorizon [s] " << horizon * dt << " | Sample period [s] " << dt << '\n';

    State state = State::Zero();
    state(2) = -0.035;
    state(4) = 0.08;
    double minFrictionMargin = mpc.forceLimit;
    for (int step = 0; step < 100; ++step)
    {
        if (step == 25)
            state(6) += 0.35;  // A forward shove, expressed as a velocity jump.

        const Forces forces = mpc.solve(state);
        for (int i = 0; i < 4; ++i)
        {
            const auto force = forces.segment<3>(3 * i);
            minFrictionMargin = std::min(minFrictionMargin, friction * force.z() - force.head<2>().norm());
            if (force.z() < 0.0 || force.z() > mpc.forceLimit)
                throw std::runtime_error("Vertical contact force exceeded its bound");
        }

        if (csv.is_open())
        {
            csv << step * dt;
            for (double value : state)
                csv << ',' << value;
            for (double value : forces)
                csv << ',' << value;
            csv << '\n';
        }

        if (step % 25 == 0)
            std::cout << "t [s] " << step * dt << " | CoM error [m] "
                      << state.head<3>().norm() << " | Pitch [rad] " << state(4)
                      << " | vx [m/s] " << state(6) << '\n';
        state = simulateStep(robot, state, forces);
    }
    if (csv.is_open())
    {
        csv.close();
        if (!csv)
            throw std::runtime_error("Could not write CSV output");
    }

    std::cout << "Final CoM error [m] " << state.head<3>().norm()
              << " | Final attitude error [rad] " << state.segment<3>(3).norm()
              << " | Minimum friction margin [N] " << minFrictionMargin << '\n';
    if (!state.allFinite() || state.head<3>().norm() > 0.01 ||
        state.segment<3>(3).norm() > 0.02 || state.tail<6>().norm() > 0.05 ||
        minFrictionMargin < -1e-9)
        throw std::runtime_error("Standing recovery check failed");

    return 0;
}
catch (const std::exception& error)
{
    std::cerr << "mvrgo_standing_mpc: " << error.what() << '\n';
    return 1;
}

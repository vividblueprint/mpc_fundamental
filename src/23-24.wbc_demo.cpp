#include <pinocchio/fwd.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <ocs2_centroidal_model/FactoryFunctions.h>

#include <iostream>

#include "mpc_fundamental/23.whole_body_controller.hpp"
#include "mpc_fundamental/24.state_estimator.hpp"
#include "mpc_fundamental/25.state_conversion.hpp"
#include "mpc_fundamental/mvrgo_stance.hpp"

int main(int argc, char** argv)
try
{
    if (argc < 2)
    {
        std::cerr << "Usage: wbc_demo robot.urdf\n";
        return 1;
    }

    pinocchio::Model model;

    pinocchio::urdf::buildModel(
        argv[1],
        pinocchio::JointModelFreeFlyer(),
        model);

    const Eigen::VectorXd q = mpc_fundamental::mvrgoStance(model);

    Eigen::VectorXd v =
        Eigen::VectorXd::Zero(18);

    double mass = pinocchio::computeTotalMass(model);

    Eigen::VectorXd forceRef =
        Eigen::VectorXd::Zero(12);

    for (int i = 0; i < 4; ++i)
    {
        forceRef(3*i + 2) = mass * 9.81 / 4.0;
    }

    Eigen::VectorXd jointAccRef =
        Eigen::VectorXd::Zero(12);

    const auto& feet = mpc_fundamental::mvrgoFeet;

    std::array<bool, 4> contacts = {
        true, true, true, true
    };

    mpc_fundamental::WholeBodyController wbc;

    auto result = wbc.solve(
        model, q, v,
        forceRef, jointAccRef,
        feet, contacts);

    std::cout << "Robot mass: " << mass << "\n";

    std::cout << "\nOptimized acceleration:\n"
              << result.acceleration.transpose()
              << "\n";

    std::cout << "\nOptimized contact forces:\n"
              << result.forces.transpose()
              << "\n";

    std::cout << "\nJoint torques:\n"
              << result.torques.transpose()
              << "\n";

    std::cout << "\nDynamics residual: "
              << result.residual
              << "\n";
    
    mpc_fundamental::StateEstimator estimator;
    estimator.position = q.head<3>();

    Eigen::Quaterniond orientation =
        Eigen::Quaterniond::Identity();

    Eigen::Vector3d gyro =
        Eigen::Vector3d::Zero();

    Eigen::Vector3d accelerometer(0, 0, 9.81);

    Eigen::VectorXd jointVel =
        Eigen::VectorXd::Zero(12);

    double dt = 0.002;

    for (int i = 0; i < 500; ++i)
    {
        estimator.update(
            model,
            q,
            jointVel,
            orientation,
            gyro,
            accelerometer,
            feet,
            contacts,
            dt
        );
    }

    std::cout << "Estimated position: "
            << estimator.position.transpose()
            << "\n";

    std::cout << "Estimated velocity: "
            << estimator.velocity.transpose()
            << "\n";

    auto interface = ocs2::centroidal_model::createPinocchioInterface(argv[1]);
    const Eigen::VectorXd jointPos = q.tail(12);
    const auto info = ocs2::centroidal_model::createCentroidalModelInfo(
        interface, ocs2::CentroidalModelType::FullCentroidalDynamics,
        jointPos, std::vector<std::string>(feet.begin(), feet.end()), {});
    ocs2::CentroidalModelRbdConversions converter(interface, info);
    const auto mpcState = mpc_fundamental::toCentroidalState(
        estimator.getConfiguration(jointPos), estimator.getVelocity(gyro, jointVel),
        converter);
    if (!mpcState.allFinite())
        throw std::runtime_error("State conversion produced non-finite values");
    std::cout << "OCS2 centroidal state: " << mpcState.transpose() << "\n";

    return 0;
}
catch (const std::exception& error)
{
    std::cerr << "wbc_demo: " << error.what() << '\n';
    return 1;
}

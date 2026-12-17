#include <iostream>
#include <string>
#include <vector>

#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <pinocchio/multibody/model.hpp>

#include "mpc_fundamental/19.quadruped_dynamics.hpp"
#include "mpc_fundamental/mvrgo_stance.hpp"

int main(int argc, char** argv)
{
    using namespace ocs2;

    if (argc < 2)
    {
        std::cerr << "Usage: centroidal_demo robot.urdf\n";
        return 1;
    }

    // 1. Load OCS2-compatible floating-base model
    auto interface =
        centroidal_model::createPinocchioInterface(
            argv[1]);

    const auto& model = interface.getModel();

    if (model.nq != 18 || model.nv != 18)
    {
        std::cerr << "Use mvrgo_rl.urdf for the 12-joint control model\n";
        return 1;
    }

    const auto q = mpc_fundamental::mvrgoStance(model);
    const vector_t jointAngles = q.tail(12);
    const auto& names = mpc_fundamental::mvrgoFeet;
    const std::vector<std::string> feet(names.begin(), names.end());

    // 4. Centroidal model information
    auto info =
        centroidal_model::createCentroidalModelInfo(
            interface,
            CentroidalModelType::SingleRigidBodyDynamics,
            jointAngles,
            feet,
            {}
        );

    std::cout << "Robot mass: "
              << info.robotMass << "\n";

    std::cout << "State dimension: "
              << info.stateDim << "\n";

    std::cout << "Input dimension: "
              << info.inputDim << "\n";

    // 5. Create dynamics
    mpc_fundamental::QuadrupedDynamics dynamics(
        interface, info, "tutorial_mvrgo_srbd");

    // 6. Initial state
    vector_t x = vector_t::Zero(info.stateDim);

    x.tail(18) = q;

    // 7. Initial contact forces
    vector_t u = vector_t::Zero(info.inputDim);

    double fz = info.robotMass * 9.81 / 4.0;

    for (int i = 0; i < 4; ++i)
    {
        u(3 * i + 2) = fz;
    }

    // 8. Dynamics evaluation
    auto dx = dynamics.computeFlowMap(0.0, x, u);

    std::cout << "\nState:\n"
              << x.transpose() << "\n";

    std::cout << "\nInput:\n"
              << u.transpose() << "\n";

    std::cout << "\nState derivative:\n"
              << dx.transpose() << "\n";

    // 9. Automatic differentiation
    auto approx =
        dynamics.linearApproximation(0.0, x, u);

    std::cout << "\nA dimensions: "
              << approx.dfdx.rows() << " x "
              << approx.dfdx.cols() << "\n";

    std::cout << "B dimensions: "
              << approx.dfdu.rows() << " x "
              << approx.dfdu.cols() << "\n";

    return 0;
}
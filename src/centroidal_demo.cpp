#include <iostream>
#include <string>
#include <vector>

#include <ocs2_centroidal_model/FactoryFunctions.h>

#include "mpc_tutorials/quadruped_dynamics.hpp"
#include <pinocchio/multibody/model.hpp>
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
        std::cerr << "Expected a 12-DOF quadruped\n";
        return 1;
    }

    // 2. Nominal joint configuration
    vector_t jointAngles = vector_t::Zero(12);

    auto setJoint = [&](const std::string& name,
                        double angle)
    {
        if (!model.existJointName(name))
        {
            throw std::runtime_error(
                "Missing joint: " + name);
        }

        auto id = model.getJointId(name);
        auto index = model.joints[id].idx_q() - 6;

        jointAngles(index) = angle;
    };

    for (const std::string leg :
         {"FL", "FR", "RL", "RR"})
    {
        setJoint(leg + "_hip_joint", 0.0);

        setJoint(
            leg + "_thigh_joint",
            (leg == "FL" || leg == "FR") ? 0.8 : 1.0
        );

        setJoint(leg + "_calf_joint", -1.5);
    }

    // 3. Contact foot names
    std::vector<std::string> feet = {
        "FL_foot",
        "FR_foot",
        "RL_foot",
        "RR_foot"
    };

    for (const auto& foot : feet)
    {
        if (model.getBodyId(foot) >= model.nframes)
        {
            std::cerr << "Missing foot: "
                      << foot << "\n";
            return 1;
        }
    }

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
    mpc_tutorials::QuadrupedDynamics dynamics(
        interface, info, "tutorial_go2_srbd");

    // 6. Initial state
    vector_t x = vector_t::Zero(info.stateDim);

    x(8) = 0.32;
    x.tail(12) = jointAngles;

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
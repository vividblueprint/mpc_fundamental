#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <urdf_parser/urdf_parser.h>

#include <iostream>
#include <stdexcept>

int main(int argc, char** argv)
try
{
    if (argc != 2)
    {
        std::cerr << "Usage: pinocchio_demo robot.urdf\n";
        return 1;
    }

    const auto tree = urdf::parseURDFFile(argv[1]);
    if (!tree)
        throw std::runtime_error("Could not parse URDF");

    pinocchio::Model model;
    // The CAD model has cross-branch mimics. Build the tree first and impose
    // their position relation explicitly for this kinematic snapshot.
    pinocchio::urdf::buildModel(tree, pinocchio::JointModelFreeFlyer(), model, false, false);
    Eigen::VectorXd q = pinocchio::neutral(model);
    q(2) = 0.32;

    std::size_t mimics = 0;
    for (const auto& [name, joint] : tree->joints_)
    {
        if (!joint->mimic)
            continue;

        const auto source = tree->getJoint(joint->mimic->joint_name);
        if (!source || source->mimic || !model.existJointName(name) ||
            !model.existJointName(source->name))
            throw std::runtime_error("Expected a direct mimic of a movable joint for " + name);

        const auto& targetJoint = model.joints[model.getJointId(name)];
        const auto& sourceJoint = model.joints[model.getJointId(source->name)];
        if (targetJoint.nq() != 1 || sourceJoint.nq() != 1)
            throw std::runtime_error("Expected scalar mimic joints for " + name);

        q(targetJoint.idx_q()) =
            joint->mimic->multiplier * q(sourceJoint.idx_q()) + joint->mimic->offset;
        ++mimics;
    }

    std::cout << "Robot: " << model.name << '\n'
              << "nq: " << model.nq << " | nv: " << model.nv
              << " | Frames: " << model.nframes << '\n'
              << "Mimic relations applied to the pose: " << mimics << '\n'
              << "Configuration: " << q.transpose() << '\n';
    return 0;
}
catch (const std::exception& error)
{
    std::cerr << "pinocchio_demo: " << error.what() << '\n';
    return 1;
}

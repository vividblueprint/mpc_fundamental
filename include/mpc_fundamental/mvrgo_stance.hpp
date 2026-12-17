#pragma once

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>

#include <array>
#include <stdexcept>
#include <string>

#include "mpc_fundamental/mvrgo_names.hpp"

namespace mpc_fundamental
{

inline Eigen::VectorXd mvrgoStance(const pinocchio::Model& model)
{
    if ((model.nq != 18 && model.nq != 19) || model.nv != 18)
        throw std::invalid_argument("Use mvrgo_rl.urdf for the 12-joint control model");

    Eigen::VectorXd q = pinocchio::neutral(model);
    const std::array<std::string, 3> joints{"hip", "thigh", "calf"};
    for (const auto& foot : mvrgoFeet)
    {
        const auto leg = foot.substr(0, 2);
        for (std::size_t i = 0; i < joints.size(); ++i)
        {
            const auto name = leg + "_" + joints[i] + "_joint";
            if (!model.existJointName(name))
                throw std::invalid_argument("Missing joint " + name);

            const auto& joint = model.joints[model.getJointId(name)];
            const auto index = joint.idx_q();
            if (joint.nq() != 1 || mvrgoStanceAngles[i] < model.lowerPositionLimit(index) ||
                mvrgoStanceAngles[i] > model.upperPositionLimit(index))
                throw std::invalid_argument("Invalid nominal angle for " + name);
            q(index) = mvrgoStanceAngles[i];
        }
    }

    pinocchio::Data data(model);
    pinocchio::framesForwardKinematics(model, data, q);
    for (const auto& foot : mvrgoFeet)
    {
        if (!model.existFrame(foot, pinocchio::BODY))
            throw std::invalid_argument("Missing foot frame " + foot);
    }
    // Lift the base so the nominal foot-frame origins lie on the support plane.
    q(2) = -data.oMf[model.getBodyId(mvrgoFeet.front())].translation().z();
    return q;
}

}  // namespace mpc_fundamental

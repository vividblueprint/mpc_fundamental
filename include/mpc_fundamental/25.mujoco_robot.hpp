#pragma once

#include <pinocchio/fwd.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>

#include <mujoco/mujoco.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <memory>
#include <array>
#include <algorithm>
#include <stdexcept>
#include <string>

namespace mpc_tutorials
{

class MujocoRobot
{
public:

    MujocoRobot(
        const std::string& xmlPath,
        const pinocchio::Model& model)
        : model_(model)
    {
        char error[1024] = {};

        m_.reset(
            mj_loadXML(
                xmlPath.c_str(),
                nullptr,
                error,
                sizeof(error))
        );

        if (!m_)
            throw std::runtime_error(error);

        d_.reset(mj_makeData(m_.get()));

        if (!d_)
            throw std::runtime_error(
                "Cannot allocate MuJoCo data");

        if (m_->nq != 19 || m_->nv != 18 ||
            model_.nq != 19 || model_.nv != 18 ||
            m_->jnt_type[0] != mjJNT_FREE)
        {
            throw std::runtime_error(
                "Unexpected robot dimensions");
        }

        // Map actuated joints by name
        for (pinocchio::JointIndex i = 2;
             i < model_.njoints; ++i)
        {
            int j = mj_name2id(
                m_.get(),
                mjOBJ_JOINT,
                model_.names[i].c_str());

            int index = model_.joints[i].idx_v() - 6;

            if (j < 0 ||
                index < 0 || index >= 12 ||
                model_.joints[i].nv() != 1 ||
                m_->jnt_type[j] != mjJNT_HINGE)
            {
                throw std::runtime_error(
                    "Joint mapping failed");
            }

            qIndex_[index] = m_->jnt_qposadr[j];

            vIndex_[index] = m_->jnt_dofadr[j];
        }

        m_->opt.timestep = 0.002;

        // Educational direct joint-torque simulation.
        // Disable existing MJCF actuators.
        m_->opt.disableflags |= mjDSBL_ACTUATION;
    }

    double time() const
    {
        return d_->time;
    }

    void reset(
        double height,
        const Eigen::VectorXd& jointPos)
    {
        if (jointPos.size() != 12)
            throw std::runtime_error(
                "Expected 12 joints");

        mj_resetData(m_.get(), d_.get());

        d_->qpos[0] = 0.0;
        d_->qpos[1] = 0.0;
        d_->qpos[2] = height;

        // MuJoCo quaternion: wxyz
        d_->qpos[3] = 1.0;
        d_->qpos[4] = 0.0;
        d_->qpos[5] = 0.0;
        d_->qpos[6] = 0.0;

        for (int i = 0; i < 12; ++i)
        {
            d_->qpos[qIndex_[i]] = jointPos(i);
        }

        mj_forward(m_.get(), d_.get());
    }

    Eigen::Quaterniond orientation() const
    {
        return Eigen::Quaterniond(
            d_->qpos[3],
            d_->qpos[4],
            d_->qpos[5],
            d_->qpos[6]
        ).normalized();
    }

    Eigen::VectorXd configuration() const
    {
        Eigen::VectorXd q(19);

        q.head<3>() <<
            d_->qpos[0],
            d_->qpos[1],
            d_->qpos[2];

        q.segment<4>(3) =
            orientation().coeffs();

        for (int i = 0; i < 12; ++i)
        {
            q(7+i) = d_->qpos[qIndex_[i]];
        }

        return q;
    }

    Eigen::VectorXd velocity() const
    {
        Eigen::VectorXd v(18);

        Eigen::Matrix3d R =
            orientation().toRotationMatrix();

        Eigen::Vector3d linearWorld(
            d_->qvel[0],
            d_->qvel[1],
            d_->qvel[2]);

        v.head<3>() =
            R.transpose() * linearWorld;

        v.segment<3>(3) <<
            d_->qvel[3],
            d_->qvel[4],
            d_->qvel[5];

        for (int i = 0; i < 12; ++i)
        {
            v(6+i) = d_->qvel[vIndex_[i]];
        }

        return v;
    }

    void step(
        const Eigen::VectorXd& torques,
        double torqueLimit)
    {
        if (torques.size() != 12 ||
            !torques.allFinite() ||
            torqueLimit <= 0.0)
        {
            throw std::runtime_error(
                "Invalid torque command");
        }

        mju_zero(d_->qfrc_applied, m_->nv);

        for (int i = 0; i < 12; ++i)
        {
            d_->qfrc_applied[vIndex_[i]] =
                std::clamp(
                    torques(i),
                    -torqueLimit,
                     torqueLimit);
        }

        mj_step(m_.get(), d_.get());
    }

private:

    struct ModelDeleter
    {
        void operator()(mjModel* p) const
        {
            mj_deleteModel(p);
        }
    };

    struct DataDeleter
    {
        void operator()(mjData* p) const
        {
            mj_deleteData(p);
        }
    };

    pinocchio::Model model_;

    std::unique_ptr<mjModel, ModelDeleter> m_;
    std::unique_ptr<mjData, DataDeleter> d_;

    std::array<int, 12> qIndex_{};
    std::array<int, 12> vIndex_{};
};

}
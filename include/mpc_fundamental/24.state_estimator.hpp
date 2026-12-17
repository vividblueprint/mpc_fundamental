#pragma once

#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <array>
#include <string>
#include <cmath>
#include <stdexcept>

namespace mpc_fundamental
{

class StateEstimator
{
public:

    Eigen::Vector3d position =
        Eigen::Vector3d(0, 0, 0.32);

    Eigen::Vector3d velocity =
        Eigen::Vector3d::Zero();

    Eigen::Quaterniond orientation =
        Eigen::Quaterniond::Identity();

    void update(
        const pinocchio::Model& model,
        Eigen::VectorXd q,
        const Eigen::VectorXd& jointVel,
        const Eigen::Quaterniond& imuOrientation,
        const Eigen::Vector3d& gyro,
        const Eigen::Vector3d& accelerometer,
        const std::array<std::string, 4>& feet,
        const std::array<bool, 4>& contacts,
        double dt)
    {
        if (model.nq != 19 || model.nv != 18 ||
            q.size() != 19 || jointVel.size() != 12 ||
            dt <= 0.0 || imuOrientation.norm() < 1e-9)
        {
            throw std::runtime_error(
                "Invalid estimator input");
        }

        // 1. Orientation from IMU
        orientation = imuOrientation.normalized();

        Eigen::Matrix3d R =
            orientation.toRotationMatrix();

        // 2. IMU acceleration prediction
        Eigen::Vector3d accelerationWorld =
            R * accelerometer
            + Eigen::Vector3d(0, 0, -9.81);

        Eigen::Vector3d velocityPred =
            velocity + accelerationWorld * dt;

        // 3. Construct Pinocchio configuration
        q.head<3>() = position;

        q.segment<4>(3) = orientation.coeffs();

        // 4. Generalized velocity with unknown
        // base linear velocity initially set to zero
        Eigen::VectorXd v =
            Eigen::VectorXd::Zero(18);

        v.segment<3>(3) = gyro;
        v.tail(12) = jointVel;

        // 5. Kinematics
        pinocchio::Data data(model);

        pinocchio::computeJointJacobians(
            model, data, q);

        pinocchio::updateFramePlacements(
            model, data);

        Eigen::Vector3d velocityKin =
            Eigen::Vector3d::Zero();

        int numContacts = 0;

        for (int i = 0; i < 4; ++i)
        {
            if (!contacts[i])
                continue;

            if (!model.existFrame(feet[i]))
                throw std::runtime_error(
                    "Missing foot frame");

            auto id = model.getFrameId(feet[i]);

            Eigen::Matrix<double, 6, Eigen::Dynamic>
                J = Eigen::MatrixXd::Zero(6, 18);

            pinocchio::getFrameJacobian(
                model, data, id,
                pinocchio::LOCAL_WORLD_ALIGNED,
                J);

            // Foot velocity caused by rotation
            // and joint motion with zero base translation
            Eigen::Vector3d footVelocity =
                J.topRows(3) * v;

            // Assume stance foot is stationary
            velocityKin -= footVelocity;

            ++numContacts;
        }

        // 6. Fuse IMU and stance-foot measurements
        if (numContacts > 0)
        {
            velocityKin /= numContacts;

            const double timeConstant = 0.05;

            double alpha =
                1.0 - std::exp(
                    -dt / timeConstant);

            velocity =
                (1.0 - alpha) * velocityPred
                + alpha * velocityKin;
        }
        else
        {
            // Flight phase
            velocity = velocityPred;
        }

        // 7. Integrate position
        position += velocity * dt;
    }

    Eigen::VectorXd getConfiguration(
        const Eigen::VectorXd& jointPos) const
    {
        Eigen::VectorXd q(19);

        q.head<3>() = position;
        q.segment<4>(3) = orientation.coeffs();
        q.tail(12) = jointPos;

        return q;
    }

    Eigen::VectorXd getVelocity(
        const Eigen::Vector3d& gyro,
        const Eigen::VectorXd& jointVel) const
    {
        Eigen::VectorXd v(18);

        Eigen::Matrix3d R =
            orientation.toRotationMatrix();

        // Pinocchio free-flyer velocity
        // uses local base coordinates
        v.head<3>() = R.transpose() * velocity;

        v.segment<3>(3) = gyro;

        v.tail(12) = jointVel;

        return v;
    }
};

}
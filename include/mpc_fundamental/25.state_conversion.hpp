#pragma once

#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

namespace mpc_fundamental
{

inline ocs2::vector_t toCentroidalState(
    const Eigen::VectorXd& q,
    const Eigen::VectorXd& v,
    ocs2::CentroidalModelRbdConversions& converter)
{
    Eigen::Quaterniond quat(
        q(6), q(3), q(4), q(5));

    Eigen::Matrix3d R =
        quat.normalized().toRotationMatrix();

    ocs2::vector_t rbdState(36);

    // Base orientation: yaw, pitch, roll
    rbdState.segment<3>(0) =
        Eigen::Vector3d(std::atan2(R(1, 0), R(0, 0)),
                        std::atan2(-R(2, 0), std::hypot(R(0, 0), R(1, 0))),
                        std::atan2(R(2, 1), R(2, 2)));

    // Base position
    rbdState.segment<3>(3) =
        q.head<3>();

    // Joint positions
    rbdState.segment(6, 12) =
        q.tail(12);

    // World angular velocity
    rbdState.segment<3>(18) =
        R * v.segment<3>(3);

    // World linear velocity
    rbdState.segment<3>(21) =
        R * v.head<3>();

    // Joint velocities
    rbdState.tail(12) =
        v.tail(12);

    return converter
        .computeCentroidalStateFromRbdModel(
            rbdState);
}

}
#pragma once

#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <Eigen/Dense>
#include <array>
#include <string>
#include <stdexcept>

namespace mpc_fundamental
{

struct WbcResult
{
    Eigen::VectorXd acceleration;
    Eigen::VectorXd forces;
    Eigen::VectorXd torques;
    double residual;
};

class WholeBodyController
{
public:

    WbcResult solve(
        const pinocchio::Model& model,
        const Eigen::VectorXd& q,
        const Eigen::VectorXd& v,
        const Eigen::VectorXd& forceRef,
        const Eigen::VectorXd& jointAccRef,
        const std::array<std::string, 4>& feet,
        const std::array<bool, 4>& contacts)
    {
        if (model.nq != 19 || model.nv != 18 ||
            q.size() != 19 || v.size() != 18 ||
            forceRef.size() != 12 ||
            jointAccRef.size() != 12)
        {
            throw std::runtime_error("Invalid dimensions");
        }

        pinocchio::Data data(model);

        // 1. Mass matrix
        pinocchio::crba(model, data, q);

        Eigen::MatrixXd M = data.M;

        M.triangularView<Eigen::StrictlyLower>() =
            M.transpose()
             .triangularView<Eigen::StrictlyLower>();

        // 2. Nonlinear dynamics
        Eigen::VectorXd h =
            pinocchio::nonLinearEffects(
                model, data, q, v);

        // 3. Foot Jacobians
        Eigen::MatrixXd J =
            Eigen::MatrixXd::Zero(12, 18);

        Eigen::VectorXd dJv =
            Eigen::VectorXd::Zero(12);

        Eigen::VectorXd zeroAcc =
            Eigen::VectorXd::Zero(18);

        pinocchio::computeJointJacobians(
            model, data, q);

        pinocchio::forwardKinematics(
            model, data, q, v, zeroAcc);

        pinocchio::updateFramePlacements(
            model, data);

        for (int i = 0; i < 4; ++i)
        {
            if (!model.existFrame(feet[i]))
                throw std::runtime_error(
                    "Missing foot frame");

            auto id = model.getFrameId(feet[i]);

            Eigen::Matrix<double, 6, Eigen::Dynamic>
                Ji = Eigen::MatrixXd::Zero(6, 18);

            pinocchio::getFrameJacobian(
                model, data, id,
                pinocchio::LOCAL_WORLD_ALIGNED,
                Ji);

            J.block<3, 18>(3*i, 0) =
                Ji.topRows(3);

            dJv.segment<3>(3*i) =
                pinocchio::getFrameClassicalAcceleration(
                    model, data, id,
                    pinocchio::LOCAL_WORLD_ALIGNED
                ).linear();
        }

        // 4. Actuated joint selection
        Eigen::MatrixXd S =
            Eigen::MatrixXd::Zero(12, 18);

        S.rightCols(12).setIdentity();

        // Decision variable:
        // z = [a(18), f(12), tau(12)]

        const int nz = 42;
        const int ne = 30;

        Eigen::MatrixXd E =
            Eigen::MatrixXd::Zero(ne, nz);

        Eigen::VectorXd b =
            Eigen::VectorXd::Zero(ne);

        // 5. Full rigid-body dynamics
        E.block(0, 0, 18, 18) = M;
        E.block(0, 18, 18, 12) = -J.transpose();
        E.block(0, 30, 18, 12) = -S.transpose();

        b.head(18) = -h;

        // 6. Contact-dependent equality constraints
        for (int i = 0; i < 4; ++i)
        {
            int row = 18 + 3*i;

            if (contacts[i])
            {
                // Stance: J*a + dJ*v = 0
                E.block(row, 0, 3, 18) =
                    J.block(3*i, 0, 3, 18);

                b.segment<3>(row) =
                    -dJv.segment<3>(3*i);
            }
            else
            {
                // Swing: contact force = 0
                E.block<3, 3>(
                    row, 18 + 3*i).setIdentity();
            }
        }

        // 7. Desired motion and contact forces
        Eigen::VectorXd zRef =
            Eigen::VectorXd::Zero(nz);

        zRef.segment(6, 12) = jointAccRef;
        zRef.segment(18, 12) = forceRef;

        // 8. Quadratic cost weights
        Eigen::MatrixXd H =
            Eigen::MatrixXd::Zero(nz, nz);

        H.diagonal().head(6).setConstant(1.0);
        H.diagonal().segment(6, 12).setConstant(10.0);
        H.diagonal().segment(18, 12).setConstant(1.0);
        H.diagonal().tail(12).setConstant(0.001);

        // 9. KKT system
        Eigen::MatrixXd KKT =
            Eigen::MatrixXd::Zero(nz + ne, nz + ne);

        KKT.topLeftCorner(nz, nz) = H;

        KKT.topRightCorner(nz, ne) =
            E.transpose();

        KKT.bottomLeftCorner(ne, nz) = E;

        Eigen::VectorXd rhs(nz + ne);

        rhs.head(nz) = H * zRef;
        rhs.tail(ne) = b;

        // 10. Solve optimization problem
        Eigen::VectorXd solution =
            KKT.completeOrthogonalDecomposition()
               .solve(rhs);

        Eigen::VectorXd z = solution.head(nz);

        double residual = (E * z - b).norm();

        if (!z.allFinite() || residual > 1e-5)
        {
            throw std::runtime_error(
                "WBC optimization failed");
        }

        return {
            z.head(18),
            z.segment(18, 12),
            z.tail(12),
            residual
        };
    }
};

}
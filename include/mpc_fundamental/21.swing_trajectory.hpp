#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mpc_fundamental
{

struct SwingState
{
    Eigen::Vector3d position;
    Eigen::Vector3d velocity;
    Eigen::Vector3d acceleration;
};

class SwingTrajectory
{
public:

    static SwingState evaluate(
        const Eigen::Vector3d& start,
        const Eigen::Vector3d& end,
        double height,
        double duration,
        double elapsed)
    {
        if (duration <= 0.0 || height < 0.0)
        {
            throw std::invalid_argument(
                "Invalid swing parameters");
        }

        double s = std::clamp(
            elapsed / duration, 0.0, 1.0);

        // Quintic interpolation
        double b =
            10 * std::pow(s, 3)
            - 15 * std::pow(s, 4)
            + 6 * std::pow(s, 5);

        double db =
            30 * s * s
            - 60 * std::pow(s, 3)
            + 30 * std::pow(s, 4);

        double ddb =
            60 * s
            - 180 * s * s
            + 120 * std::pow(s, 3);

        // Smooth vertical clearance
        double c =
            64 * std::pow(s, 3)
               * std::pow(1 - s, 3);

        double dc =
            64 * (
                3 * s * s
                - 12 * std::pow(s, 3)
                + 15 * std::pow(s, 4)
                - 6 * std::pow(s, 5)
            );

        double ddc =
            64 * (
                6 * s
                - 36 * s * s
                + 60 * std::pow(s, 3)
                - 30 * std::pow(s, 4)
            );

        SwingState result;

        result.position =
            start + b * (end - start);

        result.velocity =
            db * (end - start) / duration;

        result.acceleration =
            ddb * (end - start)
            / (duration * duration);

        result.position.z() += height * c;

        result.velocity.z() +=
            height * dc / duration;

        result.acceleration.z() +=
            height * ddc
            / (duration * duration);

        return result;
    }
};

}
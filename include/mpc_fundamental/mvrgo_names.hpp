#pragma once

#include <array>
#include <string>

namespace mpc_fundamental
{
inline const std::array<std::string, 4> mvrgoFeet{
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"
};
inline constexpr std::array<double, 3> mvrgoStanceAngles{0.0, -0.15, 0.52};

}  // namespace mpc_fundamental

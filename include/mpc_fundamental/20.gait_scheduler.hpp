#pragma once

#include <array>
#include <vector>
#include <stdexcept>

#include <ocs2_core/reference/ModeSchedule.h>

namespace mpc_fundamental
{

class GaitScheduler
{
public:

    using Contacts = std::array<bool, 4>;

    static size_t encode(const Contacts& contacts)
    {
        return
            8 * contacts[0] +
            4 * contacts[1] +
            2 * contacts[2] +
                contacts[3];
    }

    static Contacts decode(size_t mode)
    {
        if (mode > 15)
        {
            throw std::invalid_argument("Invalid mode");
        }

        return {
            bool(mode & 8),
            bool(mode & 4),
            bool(mode & 2),
            bool(mode & 1)
        };
    }

    static ocs2::ModeSchedule periodic(
        double startTime,
        double period,
        int cycles,
        const std::vector<size_t>& pattern)
    {
        if (pattern.empty() ||
            period <= 0.0 ||
            cycles <= 0)
        {
            throw std::invalid_argument("Invalid gait");
        }

        for (auto mode : pattern)
        {
            if (mode > 15)
            {
                throw std::invalid_argument("Invalid mode");
            }
        }

        std::vector<double> events;
        std::vector<size_t> modes;

        double phaseDuration =
            period / pattern.size();

        // Begin in standing mode
        modes.push_back(15);

        int totalPhases = cycles * pattern.size();

        for (int i = 0; i < totalPhases; ++i)
        {
            events.push_back(
                startTime + i * phaseDuration);

            modes.push_back(
                pattern[i % pattern.size()]);
        }

        // Return to standing
        events.push_back(startTime + cycles * period);
        modes.push_back(15);

        return ocs2::ModeSchedule(
            events, modes);
    }

    static ocs2::ModeSchedule trot(
        double startTime,
        double period,
        int cycles)
    {
        return periodic(
            startTime, period, cycles, {9, 6});
    }

    static ocs2::ModeSchedule pace(
        double startTime,
        double period,
        int cycles)
    {
        return periodic(
            startTime, period, cycles, {10, 5});
    }

    static ocs2::ModeSchedule bound(
        double startTime,
        double period,
        int cycles)
    {
        return periodic(
            startTime, period, cycles, {12, 3});
    }
};

}
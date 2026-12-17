#include <iostream>
#include <iomanip>

#include "mpc_fundamental/20.gait_scheduler.hpp"

int main()
{
    using namespace mpc_fundamental;

    auto schedule = GaitScheduler::trot(
        0.5,  // Start time
        0.5,  // Gait period
        4     // Number of cycles
    );

    std::cout << "Event times:\n";

    for (auto time : schedule.eventTimes)
    {
        std::cout << time << " ";
    }

    std::cout << "\n\nMode sequence:\n";

    for (auto mode : schedule.modeSequence)
    {
        std::cout << mode << " ";
    }

    std::cout << "\n\nTime  Mode  FL FR RL RR\n";

    for (int i = 0; i < 30; ++i)
    {
        double t = i * 0.1;

        auto mode = schedule.modeAtTime(t);

        auto contacts = GaitScheduler::decode(mode);

        std::cout
            << std::fixed << std::setprecision(2)
            << t << "   "
            << std::setw(2) << mode << "    ";

        for (bool contact : contacts)
        {
            std::cout << contact << "  ";
        }

        std::cout << "\n";
    }

    return 0;
}
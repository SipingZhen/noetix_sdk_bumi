#include "aolion_driver.h"
#include "policy_controller.h"

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <thread>

namespace
{
std::atomic<bool> running{true};

void stop(int)
{
    running.store(false, std::memory_order_release);
}

class RobotMotors : public bumi_policy::MotorInterface
{
public:
    explicit RobotMotors(noetix::LowController &controller) : controller_(controller) {}

    int jointIndex(const std::string &name) const override
    {
        return controller_.getJointsIndex(name);
    }

    void send(const bumi_policy::MotorCommands &commands) override
    {
        controller_.set_joint(commands);
    }

private:
    noetix::LowController &controller_;
};
}

int main()
{
    using bumi_policy::Clock;
    try
    {
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);

        const std::string root = std::filesystem::current_path().string();
        const std::string ddsConfig = "file://" + root + "/config/dds.xml";
        setenv("CYCLONEDDS_URI", ddsConfig.c_str(), 1);
        std::cout << "cur path is " << root << '\n';

        auto *controller = noetix::LowController::Instance();
        controller->init();
        RobotMotors motors(*controller);
        noetix::AoLionDriver remote{};
        remote.init("/dev/input/js0", 115200);
        controller->subscribe_robot_hardware_status([](const noetix::RobotHardwareStatus &status)
        {
            bumi_policy::receiveHardwareStatus(status, Clock::now());
        });
        if (!bumi_policy::initialize(motors, root))
            return 1;

        while (running.load(std::memory_order_acquire))
        {
            const auto start = Clock::now();
            try
            {
                bumi_policy::step(remote.getremotedata(), start);
            }
            catch (const std::exception &e)
            {
                std::cerr << "[process] exception: " << e.what() << '\n';
            }
            const auto deadline = start + bumi_policy::kControlPeriod;
            if (Clock::now() < deadline)
                std::this_thread::sleep_until(deadline);
            else
                std::this_thread::yield();
        }

        std::cout << "[main] Shutdown requested. Damping motors...\n";
        for (int i = 0; i < 10; ++i)
        {
            bumi_policy::dampMotors();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        std::cout << "[main] Motors damped. Exit.\n";
    }
    catch (const std::exception &e)
    {
        std::cerr << "[main] fatal: " << e.what() << '\n';
        return 1;
    }
    return 0;
}

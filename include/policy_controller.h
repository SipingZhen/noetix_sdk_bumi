#pragma once

#include "lowcontroller.h"

#include <array>
#include <chrono>
#include <string>

namespace bumi_policy
{
using Clock = std::chrono::steady_clock;
inline constexpr auto kControlPeriod = std::chrono::microseconds(2000);
inline constexpr int kJointCount = 21;
using MotorCommands = std::array<noetix::MotorCmd, kJointCount>;

class MotorInterface
{
public:
    virtual ~MotorInterface() = default;
    virtual int jointIndex(const std::string &name) const = 0;
    virtual void send(const MotorCommands &commands) = 0;
};

struct Status
{
    noetix::WorkMode mode;
    bool motionReady;
    bool motionActive;
    bool motionPending;
    bool returningToWalk;
    std::size_t motionFrame;
    std::size_t motionFrameCount;
    const char *motionName;
};

// One controller per process. The motor interface must outlive the control loop.
bool initialize(MotorInterface &motors, const std::string &root);
void receiveHardwareStatus(const noetix::RobotHardwareStatus &status, Clock::time_point timestamp);
void step(const noetix::joydata &remote, Clock::time_point now);
void dampMotors();
Status status();

const std::array<std::string, kJointCount> &sdkJointNames();
const std::array<std::string, kJointCount> &modelJointNames();
}

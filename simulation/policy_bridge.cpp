#include "policy_controller.h"

#include <algorithm>
#include <cstdint>
#include <exception>

namespace
{
class SimMotors : public bumi_policy::MotorInterface
{
public:
    int jointIndex(const std::string &name) const override
    {
        const auto &names = bumi_policy::sdkJointNames();
        const auto joint = std::find(names.begin(), names.end(), name);
        return joint == names.end() ? -1 : static_cast<int>(joint - names.begin());
    }

    void send(const bumi_policy::MotorCommands &next) override { commands = next; }

    bumi_policy::MotorCommands commands{};
};

SimMotors motors;
std::string error;
bool initialized = false;
}

// The small C ABI is independent of the Python version used by MuJoCo.
extern "C"
{
__attribute__((visibility("default"))) const char *bumi_sim_joint_name(int index)
{
    if (index < 0 || index >= bumi_policy::kJointCount)
        return nullptr;
    return bumi_policy::modelJointNames()[index].c_str();
}

__attribute__((visibility("default"))) double bumi_sim_period()
{
    return std::chrono::duration<double>(bumi_policy::kControlPeriod).count();
}

__attribute__((visibility("default"))) const char *bumi_sim_motion_name()
{
    return bumi_policy::status().motionName;
}

__attribute__((visibility("default"))) const char *bumi_sim_initialize(const char *root, int *motionReady)
{
    try
    {
        if (initialized)
            return "The simulation controller is already initialized";
        if (!bumi_policy::initialize(motors, root))
            return "Could not initialize the WALK policy. Check the controller log.";
        initialized = true;
        *motionReady = bumi_policy::status().motionReady;
        return nullptr;
    }
    catch (const std::exception &e)
    {
        error = e.what();
        return error.c_str();
    }
}

__attribute__((visibility("default"))) const char *bumi_sim_step(
    int64_t tick, const double *jointPosition, const double *jointVelocity, const double *baseQuaternion,
    const double *baseAngularVelocity, const double *axes, const int *buttons, double *commands, int *status)
{
    try
    {
        if (!initialized)
            return "Initialize the simulation controller before stepping";

        noetix::RobotHardwareStatus feedback{};
        for (int i = 0; i < bumi_policy::kJointCount; ++i)
        {
            feedback.motor_data[i].pos = jointPosition[i];
            feedback.motor_data[i].vel = jointVelocity[i];
            feedback.motor_data[i].motor_id = i;
        }
        // MuJoCo uses wxyz, while the SDK IMU stores xyzw.
        std::copy_n(baseQuaternion + 1, 3, feedback.imu_data.ori);
        feedback.imu_data.ori[3] = baseQuaternion[0];
        std::copy_n(baseAngularVelocity, 3, feedback.imu_data.angular_vel);

        noetix::joydata remote{};
        std::copy_n(axes, 2, remote.axes);
        std::copy_n(buttons, 14, remote.button);
        const auto now = bumi_policy::Clock::time_point{} + tick * bumi_policy::kControlPeriod;
        bumi_policy::receiveHardwareStatus(feedback, now);
        bumi_policy::step(remote, now);

        for (int i = 0; i < bumi_policy::kJointCount; ++i)
        {
            const auto &cmd = motors.commands[i];
            commands[5 * i] = cmd.pos;
            commands[5 * i + 1] = cmd.vel;
            commands[5 * i + 2] = cmd.tau;
            commands[5 * i + 3] = cmd.kp;
            commands[5 * i + 4] = cmd.kd;
        }
        const auto current = bumi_policy::status();
        status[0] = static_cast<int>(current.mode);
        status[1] = current.motionPending;
        status[2] = current.motionActive;
        status[3] = static_cast<int>(current.motionFrame);
        status[4] = current.returningToWalk;
        status[5] = static_cast<int>(current.motionFrameCount);
        return nullptr;
    }
    catch (const std::exception &e)
    {
        error = e.what();
        return error.c_str();
    }
}
}

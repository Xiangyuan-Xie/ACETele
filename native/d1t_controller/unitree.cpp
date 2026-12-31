// SPDX-License-Identifier: Apache-2.0
// This translation unit alone depends on Unitree SDK2 and the D1 DDS types.
#include "controller.hpp"
#include "msg/ArmString_.hpp"
#include "msg/PubServoInfo_.hpp"
#include <fcntl.h>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <sys/file.h>
#include <unistd.h>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

namespace d1 {
namespace {
using Command = unitree_arm::msg::dds_::ArmString_;
using Feedback = unitree_arm::msg::dds_::PubServoInfo_;

class Unitree final : public Hardware {
    std::mutex mutex;
    Sample sample;
    unitree::robot::ChannelPublisher<Command> commands{"rt/arm_Command"};
    unitree::robot::ChannelSubscriber<Feedback> feedback{"current_servo_angle"};

    void receive(const void *ptr) {
        const auto &msg = *static_cast<const Feedback *>(ptr);
        std::lock_guard<std::mutex> lock(mutex);
        sample = {{msg.servo0_data_(), msg.servo1_data_(), msg.servo2_data_(), msg.servo3_data_(),
                   msg.servo4_data_(), msg.servo5_data_(), msg.servo6_data_()},
                  now_ns()};
    }

    void send(int function, Json::Value data) {
        Json::Value packet;
        packet["seq"] = 4;
        packet["address"] = 1;
        packet["funcode"] = function;
        packet["data"] = std::move(data);
        Command msg;
        msg.data_() = encode(packet);
        if (!commands.Write(msg))
            throw std::runtime_error("Unitree DDS write failed");
    }

  public:
    Unitree() {
        commands.InitChannel();
        feedback.InitChannel([this](const void *msg) { receive(msg); });
    }
    Sample read() override {
        std::lock_guard<std::mutex> lock(mutex);
        return sample;
    }
    void power(bool enabled) override {
        Json::Value data;
        data["mode"] = enabled ? 1 : 0;
        send(5, data);
    }
    void write(const Json::Value &degrees) override {
        Json::Value data = degrees;
        data["mode"] = 1;
        send(2, data);
    }
};
} // namespace

std::unique_ptr<Hardware> make_hardware(const Profile &profile) {
    // Keep the exclusive descriptor until process exit, across both transports.
    static const int lock =
        open("/tmp/acetele-d1t.lock", O_CLOEXEC | O_NOFOLLOW | O_CREAT | O_RDWR, 0600);
    if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB))
        throw std::runtime_error("another D1-T controller is running or lock is unavailable");
    unitree::robot::ChannelFactory::Instance()->Init(0, profile.network_interface);
    return std::make_unique<Unitree>();
}
} // namespace d1

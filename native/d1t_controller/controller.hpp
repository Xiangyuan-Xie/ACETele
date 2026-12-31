// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <json/json.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace d1 {
using Angles = std::array<double, 7>;
struct Sample {
    Angles degrees{};
    int64_t sampled_ns = 0;
};

struct Hardware {
    virtual ~Hardware() = default;
    virtual Sample read() = 0;
    virtual void power(bool enabled) = 0;
    // Only the selected servo IDs may appear in the vendor position packet.
    virtual void write(const Json::Value &degrees) = 0;
};

Json::Value parse(const std::string &text);
std::string encode(const Json::Value &object);
int64_t now_ns();

// All calibration is validated before initializing DDS or acquiring hardware.
struct Profile {
    struct Axis {
        std::string name;
        int channel;
        double sign, offset, lower, upper;
    };

    std::string model, network_interface;
    std::vector<Axis> axes;
    int finger;
    double opened, closed;

    explicit Profile(const Json::Value &config);
};

class Controller {
  public:
    Controller(Hardware &hardware, const Profile &calibration)
        : hw(hardware), profile(calibration) {}
    // One event loop serializes all messages and polls the watchdog while idle.
    std::string handle(const std::string &text, int64_t now);
    void tick(int64_t now);
    void shutdown();

  private:
    Hardware &hw;
    const Profile profile;
    std::string owner;
    uint64_t generation = 1, sequence = 0;
    bool powered = false, tracking = false, stopped = false;
    int64_t expires = 0;

    Json::Value measure(int64_t now);
    void hold(int64_t now);
    void stop();
    void execute(const Json::Value &request, Json::Value &reply, int64_t now);
};
} // namespace d1

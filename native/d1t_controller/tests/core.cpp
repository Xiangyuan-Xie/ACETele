// SPDX-License-Identifier: Apache-2.0
#include "controller.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

class Backend final : public d1::Hardware {
  public:
    d1::Sample sample{{}, 1'000'000'000};
    Json::Value target;
    bool enabled = false;
    d1::Sample read() override { return sample; }
    void power(bool on) override { enabled = on; }
    void write(const Json::Value &item) override { target = item; }
};
} // namespace

int main(int, char **argv) {
    std::ifstream file(argv[1]);
    auto config = d1::parse({std::istreambuf_iterator<char>(file), {}});
    Backend hw;
    bool rejected = false;
    try {
        d1::Profile invalid(config);
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    check(rejected, "shipped configuration must be unconfirmed");
    config["confirmed"] = true;
    config["partial_updates_verified"] = true;
    rejected = false;
    try {
        d1::Profile invalid(config);
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    check(rejected, "the gripper must have measured endpoints");
    config["gripper"]["open_deg"] = 0;
    config["gripper"]["closed_deg"] = 30;
    auto wrong = config;
    wrong["joints"][0]["channel"] = 0;
    rejected = false;
    try {
        d1::Profile invalid(wrong);
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    check(rejected, "J0 must be absent");

    d1::Controller controller(hw, d1::Profile(config));
    int64_t now = hw.sample.sampled_ns;
    Json::Value request;
    request["client"] = "one";
    request["version"] = 1;
    request["generation"] = 0;
    request["model"] = "d1t_nano";
    for (const auto &j : config["joints"]) {
        request["joints"].append(j["name"]);
        request["limits"].append(j["limits"]);
    }
    int sequence = 0;
    auto send = [&](const std::string &op, bool ok = true) {
        request["op"] = op;
        request["seq"] = ++sequence;
        request["deadline_ns"] = Json::Int64(now + 50'000'000);
        auto reply = d1::parse(controller.handle(d1::encode(request), now));
        if (reply["ok"].asBool() != ok)
            std::cerr << d1::encode(reply) << '\n';
        check(reply["ok"].asBool() == ok, op.c_str());
        request["generation"] = reply["generation"];
        return reply;
    };
    send("open");
    request["client"] = "two";
    send("open", false);
    request["client"] = "one";
    --sequence;
    send("read");
    --sequence;
    send("read", false);
    send("enable");
    check(hw.enabled && !hw.target.isMember("angle0"), "no J0 at startup");
    request["positions"] = d1::parse(R"({"q":[0.1,0.2,0,0,0]})")["q"];
    request["gripper"] = 0.5;
    send("write");
    check(std::abs(hw.target["angle1"].asDouble() - 5.72958) < 1e-5, "rad to deg");
    check(hw.target["angle6"].asDouble() == 15, "normalized stroke");
    check(!hw.target.isMember("angle0"), "no J0 target");
    request["positions"][0] = 2.0;
    send("write", false);
    request["positions"][0] = 0.1;
    send("write", false);
    send("enable");
    send("write");
    const auto active = request["generation"];
    now += 90'000'000;
    hw.sample.sampled_ns = now;
    request["positions"] = Json::nullValue;
    send("write");
    check(hw.target.size() == 1 && hw.target.isMember("angle6"), "independent gripper");
    now += 10'000'000;
    controller.tick(now);
    check(hw.target["angle1"].asDouble() == 0.0, "watchdog measured hold");
    request["generation"] = active;
    send("read", false);
    send("enable");
    now += 100'000'000;
    rejected = false;
    try {
        controller.tick(now);
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    check(rejected && !hw.enabled, "stale sample stops");
    hw.sample.sampled_ns = now;
    send("enable", false);
    send("stop");
    send("close");
    send("open", false);
    check(!hw.enabled, "STOP latched after close");
}

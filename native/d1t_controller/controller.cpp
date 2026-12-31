// SPDX-License-Identifier: Apache-2.0
#include "controller.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <set>
#include <stdexcept>

namespace d1 {
namespace {
constexpr double radians = 3.14159265358979323846 / 180.0;
constexpr int64_t timeout = 100'000'000;
void require(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}
double number(const Json::Value &item) {
    require(item.isNumeric() && std::isfinite(item.asDouble()), "expected finite number");
    return item.asDouble();
}
int channel(const Json::Value &item) {
    require(item.isInt() && item.asInt() >= 0 && item.asInt() <= 6, "invalid servo channel");
    return item.asInt();
}
std::string key(int id) { return "angle" + std::to_string(id); }
} // namespace

int64_t now_ns() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

Json::Value parse(const std::string &text) {
    Json::CharReaderBuilder builder;
    builder["rejectDupKeys"] = true;
    builder["failIfExtra"] = true;
    builder["stackLimit"] = 12;
    std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
    Json::Value value;
    std::string errors;
    require(reader->parse(text.data(), text.data() + text.size(), &value, &errors) &&
                value.isObject(),
            "invalid JSON object");
    return value;
}

std::string encode(const Json::Value &object) {
    Json::StreamWriterBuilder writer;
    writer["indentation"] = "";
    return Json::writeString(writer, object);
}

Profile::Profile(const Json::Value &config) {
    require(config["confirmed"] == true, "verify servo mapping, limits and stroke before startup");
    require(config["partial_updates_verified"] == true,
            "verify firmware supports omitted servo fields before use");
    require(!config.isMember("network_interface") || config["network_interface"].isString(),
            "network_interface must be a string");
    network_interface = config.get("network_interface", "").asString();
    model = config["model"].asString();
    const bool nano = model == "d1t_nano";
    const auto &joints = config["joints"];
    require((nano || model == "d1t") && joints.isArray() && joints.size() == (nano ? 5u : 6u),
            "wrong D1-T joint count");
    const auto &gripper = config["gripper"];
    finger = channel(gripper["channel"]);
    require(gripper["open_deg"].isNumeric() && gripper["closed_deg"].isNumeric(),
            "provide measured open_deg and closed_deg for the gripper");
    opened = number(gripper["open_deg"]);
    closed = number(gripper["closed_deg"]);
    require(opened != closed, "invalid gripper travel");
    std::set<int> used{finger};
    std::set<std::string> names;
    for (const auto &j : joints) {
        Axis a{j["name"].asString(),  channel(j["channel"]),  number(j["sign"]),
               number(j["zero_deg"]), number(j["limits"][0]), number(j["limits"][1])};
        require(!a.name.empty() && names.insert(a.name).second && used.insert(a.channel).second,
                "duplicate channel or joint name");
        require(std::abs(a.sign) == 1 && a.lower < a.upper, "invalid joint calibration");
        axes.push_back(a);
    }
    require(!nano || !used.count(0), "D1-T Nano cannot address the absent J0 channel");
}

Json::Value Controller::measure(int64_t now) {
    const Sample sample = hw.read();
    require(sample.sampled_ns > 0 && sample.sampled_ns <= now + 1'000'000 &&
                now - sample.sampled_ns < timeout,
            "missing or stale servo state");
    Json::Value result;
    result["sampled_ns"] = Json::Int64(sample.sampled_ns);
    for (const auto &a : profile.axes) {
        double q = (sample.degrees[a.channel] - a.offset) * radians * a.sign;
        require(q >= a.lower && q <= a.upper, "measured joint outside limits");
        result["positions"].append(q);
    }
    double grip =
        (sample.degrees[profile.finger] - profile.opened) / (profile.closed - profile.opened);
    require(grip >= -0.02 && grip <= 1.02, "gripper state outside calibrated stroke");
    result["gripper"] = std::clamp(grip, 0.0, 1.0);
    return result;
}

void Controller::stop() {
    stopped = true;
    tracking = false;
    ++generation;
    hw.power(false);
    powered = false;
}

void Controller::hold(int64_t now) {
    tracking = false;
    ++generation;
    if (!powered)
        return;
    try {
        const auto state = measure(now);
        Json::Value targets;
        for (unsigned i = 0; i < profile.axes.size(); ++i) {
            const auto &a = profile.axes[i];
            targets[key(a.channel)] =
                a.offset + a.sign * state["positions"][i].asDouble() / radians;
        }
        targets[key(profile.finger)] =
            profile.opened + state["gripper"].asDouble() * (profile.closed - profile.opened);
        hw.write(targets);
    } catch (...) {
        stop();
        throw;
    }
}

void Controller::tick(int64_t now) {
    if (!powered || stopped)
        return;
    if (tracking && now >= expires) {
        hold(now);
        return;
    }
    try {
        measure(now);
    } catch (...) {
        stop();
        throw;
    }
}

void Controller::shutdown() {
    if (powered)
        stop();
}

void Controller::execute(const Json::Value &req, Json::Value &reply, int64_t now) {
    require(req["version"] == 1 && req["op"].isString() && req["client"].isString() &&
                req["seq"].isUInt64() && req["generation"].isUInt64(),
            "invalid request header");
    const auto op = req["op"].asString();
    const auto client = req["client"].asString();
    const auto seq = req["seq"].asUInt64();
    require(!client.empty() && client.size() <= 64, "invalid owner");
    if (op == "stop") {
        stop();
        return;
    }
    require(req["deadline_ns"].isInt64() && req["deadline_ns"].asInt64() > now &&
                req["deadline_ns"].asInt64() - now <= timeout,
            "command expired");
    if (op == "open") {
        require(!stopped && owner.empty() && req["model"] == profile.model,
                "busy, stopped or wrong D1-T model");
        require(req["joints"].size() == profile.axes.size() &&
                    req["limits"].size() == profile.axes.size(),
                "wrong joint count");
        for (unsigned i = 0; i < profile.axes.size(); ++i) {
            const auto &a = profile.axes[i];
            const auto &limits = req["limits"][i];
            require(req["joints"][i] == a.name && number(limits[0]) == a.lower &&
                        number(limits[1]) == a.upper,
                    "URDF disagrees with controller calibration");
        }
        measure(now);
        owner = client;
        sequence = seq;
        ++generation;
        return;
    }
    require(client == owner && seq > sequence, "wrong owner or repeated sequence");
    sequence = seq;
    if (op == "close" || op == "detach") {
        if (op == "detach" && !stopped)
            hold(now);
        else
            shutdown();
        owner.clear();
        return;
    }
    require(!stopped, "STOP latched");
    if (op == "hold") {
        hold(now);
        return;
    }
    require(req["generation"].asUInt64() == generation, "control generation expired");
    const auto state = measure(now);
    if (op == "read") {
        for (const auto &field : state.getMemberNames())
            reply[field] = state[field];
    } else if (op == "enable") {
        require(!tracking, "cannot enable during tracking");
        if (!powered) {
            powered = true;
            // Stage the measured pose before the enable transition.
            hold(now);
            try {
                hw.power(true);
            } catch (...) {
                stop();
                throw;
            }
        }
        tracking = true;
        expires = now + timeout;
    } else if (op == "write") {
        const auto &positions = req["positions"];
        const auto &gripper = req["gripper"];
        require(powered && (!positions.isNull() || !gripper.isNull()), "inactive or empty target");
        Json::Value targets;
        if (!positions.isNull()) {
            require(tracking && positions.isArray() && positions.size() == profile.axes.size(),
                    "inactive or incomplete arm target");
            for (unsigned i = 0; i < profile.axes.size(); ++i) {
                const auto &a = profile.axes[i];
                const double q = number(positions[i]);
                require(q >= a.lower && q <= a.upper, "target outside joint limits");
                targets[key(a.channel)] = a.offset + a.sign * q / radians;
            }
        }
        if (!gripper.isNull()) {
            const double g = number(gripper);
            require(g >= 0 && g <= 1, "gripper outside [0,1]");
            targets[key(profile.finger)] = profile.opened + g * (profile.closed - profile.opened);
        }
        hw.write(targets);
        if (!positions.isNull())
            expires = now + timeout;
    } else {
        throw std::runtime_error("unknown operation");
    }
}

std::string Controller::handle(const std::string &text, int64_t now) {
    Json::Value reply;
    reply["version"] = 1;
    try {
        require(text.size() <= 4096, "request too large");
        auto request = parse(text);
        if (request["client"].isString() && request["client"].asString().size() <= 64)
            reply["client"] = request["client"];
        if (request["seq"].isUInt64())
            reply["seq"] = request["seq"];
        if (request["op"] != "stop")
            tick(now);
        execute(request, reply, now);
        reply["ok"] = true;
    } catch (const std::exception &error) {
        reply["error"] = error.what();
        reply["ok"] = false;
        if (tracking)
            hold(now);
    }
    reply["generation"] = Json::UInt64(generation);
    return encode(reply);
}
} // namespace d1

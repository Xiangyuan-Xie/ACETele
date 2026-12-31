// SPDX-License-Identifier: Apache-2.0
// Linked only into the IPC integration test executable. No SDK or physical outputs.
#include "controller.hpp"
#include <memory>
namespace d1 {
class Fixture final : public Hardware {
    Angles measured{};

  public:
    Sample read() override { return {measured, now_ns() - 1'000'000}; }
    void power(bool) override {}
    void write(const Json::Value &joints) override {
        for (const auto &key : joints.getMemberNames())
            measured.at(std::stoi(key.substr(5))) = joints[key].asDouble();
    }
};
std::unique_ptr<Hardware> make_hardware(const Profile &) { return std::make_unique<Fixture>(); }
} // namespace d1

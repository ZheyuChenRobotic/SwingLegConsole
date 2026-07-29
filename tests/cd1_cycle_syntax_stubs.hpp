#pragma once

// Windows-only syntax-check stand-ins for the Linux raw-socket layer.
// The robot build never defines CD1_CYCLE_TEST_STUBS and never includes this.

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr std::size_t kJointCount = 16;
std::atomic<bool> g_stop_requested{false};

void request_stop(int) {
    g_stop_requested.store(true);
}

struct JointUnit {
    std::uint8_t marker{0x79};
    std::uint8_t channel{0};
    std::uint8_t motor_id{0};
    std::uint8_t flags{0};
    float position{0.0F};
    float velocity{0.0F};
    float torque{0.0F};
    std::int16_t kp{0};
    std::int16_t kd{0};
    std::uint16_t control{1};
    std::uint16_t extra{0};
};

class RawEcanSocket {
public:
    explicit RawEcanSocket(const std::string&) {}

    const std::array<std::uint8_t, 6>& source_mac() const {
        return source_mac_;
    }

    void send_payload(const std::vector<std::uint8_t>&) const {}

    bool receive_frame(std::vector<std::uint8_t>&, int) const {
        return false;
    }

private:
    std::array<std::uint8_t, 6> source_mac_{};
};

std::vector<std::uint8_t> make_init_payload() {
    return {};
}

std::array<JointUnit, kJointCount> make_units(std::uint16_t control) {
    std::array<JointUnit, kJointCount> units{};
    for (auto& unit : units) {
        unit.control = control;
    }
    return units;
}

std::vector<std::uint8_t> make_joint_payload(
    const std::array<JointUnit, kJointCount>&,
    std::uint8_t) {
    return {};
}

bool parse_feedback(
    const std::vector<std::uint8_t>&,
    std::array<JointUnit, kJointCount>&) {
    return false;
}

std::set<int> parse_number_set(
    const std::string& value,
    int minimum,
    int maximum) {
    std::set<int> result;
    std::istringstream stream(value);
    std::string item;
    while (std::getline(stream, item, ',')) {
        const int number = std::stoi(item);
        if (number < minimum || number > maximum) {
            throw std::runtime_error("selection out of range");
        }
        result.insert(number);
    }
    if (result.empty()) {
        throw std::runtime_error("empty selection");
    }
    return result;
}

std::string mac_text(const std::array<std::uint8_t, 6>&) {
    return "00:00:00:00:00:00";
}

int read_only_main() {
    return 0;
}

}  // namespace

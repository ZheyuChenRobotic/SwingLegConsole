// CD1 single-joint controller using the robot's official libecanmaster.so.
// The system motion services must be stopped while this process owns eth1.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>

class BaseActor {
public:
    static void StartAllActors(void* argument);
};

namespace ecan {

#pragma pack(push, 1)
struct JointUnit {
    std::uint8_t meta[4]{};
    float position{0.0F};
    float velocity{0.0F};
    float torque{0.0F};
    std::int16_t kp_x10{0};
    std::int16_t kd_x10{0};
    std::uint16_t control_word{1};
    std::uint16_t reserved{0};
};
#pragma pack(pop)

static_assert(sizeof(JointUnit) == 24, "CD1 JointUnit ABI mismatch");

class Motor {
private:
    alignas(8) std::uint8_t storage_[160];

public:
    Motor(const std::string& interface_name,
          int queue_size,
          int priority,
          int cpu_index,
          unsigned long interval);
    ~Motor();

    void MotorEnable(const std::string& model);
    void OperationModeChange(unsigned int mode);
    void GetJointsRawData(JointUnit (&joints)[32]);
    void SetJointsCMD(JointUnit (&joints)[32]);
};

static_assert(sizeof(Motor) == 160, "CD1 Motor ABI mismatch");

}  // namespace ecan

namespace {

using Clock = std::chrono::steady_clock;
constexpr std::size_t kJointCount = 16;
constexpr std::size_t kWireJointCount = 32;
constexpr double kPi = 3.14159265358979323846;
std::atomic<bool> g_stop{false};

struct Options {
    int joint{2};
    double amplitude{0.10};
    double duration{8.0};
    double frequency{0.20};
    double kp{80.0};
    double kd{4.0};
    double wheel_speed{1.0};
    double wheel_kd{1.0};
};

void request_stop(int) {
    g_stop.store(true);
}

double number(const std::string& name, const std::string& text) {
    std::size_t used = 0;
    const double value = std::stod(text, &used);
    if (used != text.size() || !std::isfinite(value)) {
        throw std::runtime_error("invalid value for " + name);
    }
    return value;
}

int integer(const std::string& name, const std::string& text) {
    std::size_t used = 0;
    const int value = std::stoi(text, &used);
    if (used != text.size()) {
        throw std::runtime_error("invalid value for " + name);
    }
    return value;
}

Options parse_options(int argc, char** argv) {
    Options options;
    for (int index = 1; index < argc; index += 2) {
        if (index + 1 >= argc) {
            throw std::runtime_error("missing option value");
        }
        const std::string name = argv[index];
        const std::string value = argv[index + 1];
        if (name == "--joint") {
            options.joint = integer(name, value);
        } else if (name == "--amplitude") {
            options.amplitude = number(name, value);
        } else if (name == "--duration") {
            options.duration = number(name, value);
        } else if (name == "--frequency") {
            options.frequency = number(name, value);
        } else if (name == "--kp") {
            options.kp = number(name, value);
        } else if (name == "--kd") {
            options.kd = number(name, value);
        } else if (name == "--wheel-speed") {
            options.wheel_speed = number(name, value);
        } else if (name == "--wheel-kd") {
            options.wheel_kd = number(name, value);
        } else {
            throw std::runtime_error("unknown option " + name);
        }
    }
    if (options.joint < 1 || options.joint > 4) {
        throw std::runtime_error("joint must be within 1..4");
    }
    if (options.amplitude < 0.002 || options.amplitude > 0.10 ||
        options.duration < 2.0 || options.duration > 120.0 ||
        options.frequency < 0.05 || options.frequency > 0.50 ||
        options.kp < 0 || options.kp > 120 ||
        options.kd < 0 || options.kd > 12 ||
        options.wheel_speed < 0.05 || options.wheel_speed > 3.0 ||
        options.wheel_kd < 0 || options.wheel_kd > 3.0) {
        throw std::runtime_error("motion option outside bounded test range");
    }
    return options;
}

bool valid_feedback(const ecan::JointUnit (&feedback)[kWireJointCount]) {
    for (std::size_t index = 0; index < kJointCount; ++index) {
        if (feedback[index].meta[0] != 0x79 ||
            !std::isfinite(feedback[index].position) ||
            !std::isfinite(feedback[index].velocity)) {
            return false;
        }
    }
    return true;
}

void read_feedback(
    ecan::Motor& motor,
    ecan::JointUnit (&feedback)[kWireJointCount]) {
    const auto deadline = Clock::now() + std::chrono::seconds(12);
    while (Clock::now() < deadline && !g_stop.load()) {
        std::memset(feedback, 0, sizeof(feedback));
        motor.GetJointsRawData(feedback);
        if (valid_feedback(feedback)) {
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    throw std::runtime_error("official ECAN feedback timeout");
}

std::array<float, kWireJointCount> centers_from(
    const ecan::JointUnit (&feedback)[kWireJointCount]) {
    std::array<float, kWireJointCount> centers{};
    for (std::size_t index = 0; index < kWireJointCount; ++index) {
        centers[index] = feedback[index].position;
    }
    return centers;
}

void make_passive(
    ecan::JointUnit (&commands)[kWireJointCount],
    const std::array<float, kWireJointCount>& centers) {
    std::memset(commands, 0, sizeof(commands));
    for (std::size_t index = 0; index < kWireJointCount; ++index) {
        commands[index].position = centers[index];
        commands[index].control_word = 1;
    }
}

void send_passive(
    ecan::Motor& motor,
    ecan::JointUnit (&commands)[kWireJointCount],
    const std::array<float, kWireJointCount>& centers) {
    motor.OperationModeChange(1);
    for (int repeat = 0; repeat < 20; ++repeat) {
        make_passive(commands, centers);
        motor.SetJointsCMD(commands);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

[[noreturn]] void run(const Options& options) {
    std::cout << "LIBECAN_START interface=eth1 leg=1 joint=" << options.joint
              << " amplitude=" << options.amplitude
              << " kp=" << options.kp << " kd=" << options.kd
              << " wheel_speed=" << options.wheel_speed << std::endl;

    auto* motor = new ecan::Motor("eth1", 96, 5, 1, 0UL);
    BaseActor::StartAllActors(nullptr);
    motor->MotorEnable("CD1");

    ecan::JointUnit feedback[kWireJointCount]{};
    read_feedback(*motor, feedback);
    const auto centers = centers_from(feedback);
    const std::size_t selected = static_cast<std::size_t>(options.joint - 1);
    std::cout << std::fixed << std::setprecision(6)
              << "LIBECAN_READY selected_index=" << selected
              << " center=" << centers[selected] << std::endl;

    ecan::JointUnit commands[kWireJointCount]{};
    send_passive(*motor, commands, centers);

    const bool wheel = options.joint == 4;
    const std::uint16_t active_mode = 60U;
    motor->OperationModeChange(active_mode);
    std::cout << "LIBECAN_MODE mode=" << active_mode
              << " selected_only=1 other_axes=passive" << std::endl;

    float minimum = feedback[selected].position;
    float maximum = feedback[selected].position;
    float maximum_abs_velocity = std::abs(feedback[selected].velocity);
    const auto ramp_started = Clock::now();
    const double ramp_seconds = 2.0;
    while (!g_stop.load()) {
        const double elapsed =
            std::chrono::duration<double>(Clock::now() - ramp_started).count();
        if (elapsed >= ramp_seconds) {
            break;
        }
        make_passive(commands, centers);
        auto& command = commands[selected];
        command.control_word = 4;
        command.position = centers[selected];
        if (wheel) {
            command.kd_x10 = static_cast<std::int16_t>(
                std::lround(
                    options.wheel_kd * 10.0 * elapsed / ramp_seconds));
        } else {
            command.kp_x10 = static_cast<std::int16_t>(
                std::lround(options.kp * elapsed / ramp_seconds));
            command.kd_x10 = static_cast<std::int16_t>(
                std::lround(options.kd * elapsed / ramp_seconds));
        }
        motor->SetJointsCMD(commands);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    std::cout << "LIBECAN_MOTION_BEGIN" << std::endl;
    const auto motion_started = Clock::now();
    auto next_tick = motion_started;
    auto next_log = motion_started;
    while (!g_stop.load()) {
        const auto now = Clock::now();
        const double elapsed =
            std::chrono::duration<double>(now - motion_started).count();
        if (elapsed >= options.duration) {
            break;
        }
        make_passive(commands, centers);
        auto& command = commands[selected];
        command.control_word = 4;
        command.torque = 0.0F;
        if (wheel) {
            command.position = centers[selected];
            command.velocity = static_cast<float>(
                elapsed < options.duration / 2.0
                    ? options.wheel_speed
                    : -options.wheel_speed);
            command.kp_x10 = 0;
            command.kd_x10 =
                static_cast<std::int16_t>(std::lround(options.wheel_kd));
        } else {
            const double phase =
                2.0 * kPi * options.frequency * elapsed;
            command.position = centers[selected] +
                static_cast<float>(options.amplitude * std::sin(phase));
            command.velocity = static_cast<float>(
                2.0 * kPi * options.frequency * options.amplitude *
                std::cos(phase));
            command.kp_x10 =
                static_cast<std::int16_t>(std::lround(options.kp));
            command.kd_x10 =
                static_cast<std::int16_t>(std::lround(options.kd));
        }
        motor->SetJointsCMD(commands);
        motor->GetJointsRawData(feedback);
        if (valid_feedback(feedback)) {
            minimum = std::min(minimum, feedback[selected].position);
            maximum = std::max(maximum, feedback[selected].position);
            maximum_abs_velocity = std::max(
                maximum_abs_velocity,
                std::abs(feedback[selected].velocity));
        }
        if (now >= next_log) {
            std::cout << "LIBECAN_LIVE elapsed=" << elapsed
                      << " target_pos=" << command.position
                      << " target_vel=" << command.velocity
                      << " actual_pos=" << feedback[selected].position
                      << " actual_vel=" << feedback[selected].velocity
                      << std::endl;
            next_log = now + std::chrono::seconds(1);
        }
        next_tick += std::chrono::milliseconds(5);
        std::this_thread::sleep_until(next_tick);
    }

    send_passive(*motor, commands, centers);
    std::cout << "LIBECAN_RESULT leg=1 joint=" << options.joint
              << " min=" << minimum
              << " max=" << maximum
              << " range=" << maximum - minimum
              << " velocity_abs_max=" << maximum_abs_velocity
              << std::endl;
    std::cout << "LIBECAN_DONE" << std::endl;
    std::cout.flush();
    std::cerr.flush();
    // libecanmaster's actor destructor can wait indefinitely on this CD1
    // image.  All commands are passive before this process-level exit.
    std::_Exit(0);
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);
    try {
        run(parse_options(argc, argv));
    } catch (const std::exception& error) {
        std::cerr << "LIBECAN_ERROR " << error.what() << std::endl;
        std::cerr.flush();
        std::_Exit(1);
    }
}

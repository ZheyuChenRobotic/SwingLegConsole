// CD1 repeated joint test controller.
//
// This file deliberately reuses the packet layout, raw socket implementation
// and feedback decoder from cd1_direct_controller.cpp.  Keep both files in the
// same directory when compiling on the robot:
//
//   g++ -std=c++17 -O2 -Wall -Wextra -pedantic
//       cd1_cycle_controller.cpp -o cd1_cycle_controller -pthread
//
// Joint 1..3: slow position sweep, reverse at the configured travel boundary
//             or after a sustained torque + stall + tracking-error contact.
// Joint 4:    wheel velocity control, counted from encoder travel.

#ifndef CD1_CYCLE_TEST_STUBS
#define main cd1_direct_controller_legacy_main
#include "cd1_direct_controller.cpp"
#undef main
#endif

#include <algorithm>
#include <cerrno>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kLoopSeconds = 0.005;
constexpr int kContactSamples = 10;
constexpr int kContactArmSamples = 60;
constexpr int kSearchReverseSamples = 2400;
constexpr std::array<float, kJointCount> kCd1FactoryTorques{
    -1.2F, -2.5F, -2.5F, 0.0F,
     2.0F,  2.5F,  2.5F, 0.0F,
     1.2F,  2.5F,  2.5F, 0.0F,
    -1.2F, -2.5F, -2.5F, 0.0F,
};

struct CycleOptions {
    std::set<int> legs{1};
    std::set<int> joints{1};
    int count{10};
    double max_travel{0.10};
    double frequency{0.10};
    int kp{80};
    int kd{4};
    double torque_limit{3.0};
    double stall_velocity{0.02};
    double tracking_error{0.01};
    double backoff{0.015};
    double wheel_speed{0.50};
    int wheel_kd{1};
    double wheel_torque_limit{2.0};
    double feedback_timeout{0.50};
    std::string interface_name{"eth1"};
};

enum class AxisKind {
    body,
    wheel,
};

struct AxisState {
    bool selected{false};
    bool skipped{false};
    bool complete{false};
    bool returning{false};
    AxisKind kind{AxisKind::body};
    int direction{1};
    int reversals{0};
    int contact_samples{0};
    int phase_samples{0};
    float center{0.0F};
    float target{0.0F};
    float lower{0.0F};
    float upper{0.0F};
    float previous_position{0.0F};
    bool has_previous_position{false};
    double wheel_travel{0.0};
    float min_position{std::numeric_limits<float>::infinity()};
    float max_position{-std::numeric_limits<float>::infinity()};
    float max_abs_torque{0.0F};
    float max_abs_velocity{0.0F};
};

template <typename T>
T clamp_with_warning(
    const std::string& name,
    T value,
    T minimum,
    T maximum) {
    const T clamped = std::max(minimum, std::min(maximum, value));
    if (clamped != value) {
        std::cout << "WARNING clamped=" << name
                  << " requested=" << value
                  << " using=" << clamped << std::endl;
    }
    return clamped;
}

double forgiving_double(
    const std::string& name,
    const std::string& text,
    double fallback) {
    try {
        const double value = std::stod(text);
        if (std::isfinite(value)) {
            return value;
        }
    } catch (const std::exception&) {
    }
    std::cout << "WARNING invalid=" << name
              << " value=" << text
              << " using=" << fallback << std::endl;
    return fallback;
}

int forgiving_integer(
    const std::string& name,
    const std::string& text,
    int fallback) {
    try {
        std::size_t used = 0;
        const int value = std::stoi(text, &used);
        if (used == text.size()) {
            return value;
        }
    } catch (const std::exception&) {
    }
    std::cout << "WARNING invalid=" << name
              << " value=" << text
              << " using=" << fallback << std::endl;
    return fallback;
}

std::set<int> forgiving_selection(
    const std::string& name,
    const std::string& text,
    int minimum,
    int maximum,
    const std::set<int>& fallback) {
    try {
        return parse_number_set(text, minimum, maximum);
    } catch (const std::exception&) {
        std::cout << "WARNING invalid=" << name
                  << " value=" << text
                  << " using_default=1" << std::endl;
        return fallback;
    }
}

CycleOptions parse_cycle_options(int argc, char** argv) {
    CycleOptions options;
    for (int index = 2; index < argc; ++index) {
        const std::string name = argv[index];
        if (name == "--help") {
            continue;
        }
        if (index + 1 >= argc) {
            std::cout << "WARNING missing_value=" << name << " ignored=1" << std::endl;
            continue;
        }
        const std::string value = argv[++index];
        if (name == "--legs") {
            options.legs = forgiving_selection(name, value, 1, 4, {1});
        } else if (name == "--joints") {
            options.joints = forgiving_selection(name, value, 1, 4, {1});
        } else if (name == "--count") {
            options.count = forgiving_integer(name, value, options.count);
        } else if (name == "--max-travel" || name == "--amplitude") {
            options.max_travel = forgiving_double(name, value, options.max_travel);
        } else if (name == "--frequency") {
            options.frequency = forgiving_double(name, value, options.frequency);
        } else if (name == "--kp") {
            options.kp = forgiving_integer(name, value, options.kp);
        } else if (name == "--kd") {
            options.kd = forgiving_integer(name, value, options.kd);
        } else if (name == "--torque-limit") {
            options.torque_limit = forgiving_double(name, value, options.torque_limit);
        } else if (name == "--stall-velocity") {
            options.stall_velocity = forgiving_double(name, value, options.stall_velocity);
        } else if (name == "--tracking-error") {
            options.tracking_error = forgiving_double(name, value, options.tracking_error);
        } else if (name == "--backoff") {
            options.backoff = forgiving_double(name, value, options.backoff);
        } else if (name == "--wheel-speed") {
            options.wheel_speed = forgiving_double(name, value, options.wheel_speed);
        } else if (name == "--wheel-kd") {
            options.wheel_kd = forgiving_integer(name, value, options.wheel_kd);
        } else if (name == "--wheel-torque-limit") {
            options.wheel_torque_limit =
                forgiving_double(name, value, options.wheel_torque_limit);
        } else if (name == "--feedback-timeout") {
            options.feedback_timeout =
                forgiving_double(name, value, options.feedback_timeout);
        } else if (name == "--interface") {
            options.interface_name = value.empty() ? "eth1" : value;
        } else {
            std::cout << "WARNING ignored_option=" << name
                      << " value=" << value << std::endl;
        }
    }

    options.count = clamp_with_warning("count", options.count, 1, 1000);
    options.max_travel =
        clamp_with_warning("max_travel", options.max_travel, 0.002, 1.50);
    options.frequency =
        clamp_with_warning("frequency", options.frequency, 0.02, 0.50);
    options.kp = clamp_with_warning("kp", options.kp, 0, 200);
    options.kd = clamp_with_warning("kd", options.kd, 0, 20);
    options.torque_limit =
        clamp_with_warning("torque_limit", options.torque_limit, 0.05, 30.0);
    options.stall_velocity =
        clamp_with_warning("stall_velocity", options.stall_velocity, 0.001, 0.20);
    options.tracking_error =
        clamp_with_warning("tracking_error", options.tracking_error, 0.002, 0.20);
    options.backoff =
        clamp_with_warning("backoff", options.backoff, 0.002, 0.10);
    options.wheel_speed =
        clamp_with_warning("wheel_speed", options.wheel_speed, 0.05, 3.0);
    options.wheel_kd =
        clamp_with_warning("wheel_kd", options.wheel_kd, 0, 10);
    options.wheel_torque_limit = clamp_with_warning(
        "wheel_torque_limit", options.wheel_torque_limit, 0.05, 30.0);
    options.feedback_timeout = clamp_with_warning(
        "feedback_timeout", options.feedback_timeout, 0.10, 5.0);
    options.backoff = std::min(options.backoff, options.max_travel * 0.5);
    return options;
}

std::string mode_name(const CycleOptions& options) {
    if (options.legs.size() == 1 && options.joints.size() == 1) {
        return "single_joint";
    }
    if (options.legs.size() == 1) {
        return "multi_joint";
    }
    return "multi_leg";
}

std::array<bool, kJointCount> cycle_selection(const CycleOptions& options) {
    std::array<bool, kJointCount> selected{};
    for (const int leg : options.legs) {
        for (const int joint : options.joints) {
            selected[static_cast<std::size_t>((leg - 1) * 4 + joint - 1)] = true;
        }
    }
    return selected;
}

std::string selection_text(const std::array<bool, kJointCount>& selected) {
    std::ostringstream stream;
    bool first = true;
    for (std::size_t index = 0; index < selected.size(); ++index) {
        if (!selected[index]) {
            continue;
        }
        if (!first) {
            stream << ',';
        }
        first = false;
        stream << (index / 4 + 1) << ':' << (index % 4 + 1);
    }
    return stream.str();
}

std::array<JointUnit, kJointCount> passive_units(
    const std::array<JointUnit, kJointCount>& feedback) {
    auto units = make_units(1);
    for (std::size_t index = 0; index < units.size(); ++index) {
        units[index].position = feedback[index].position;
        units[index].velocity = 0.0F;
        units[index].torque = 0.0F;
        units[index].kp = 0;
        units[index].kd = 0;
        units[index].control = 1;
    }
    return units;
}

void send_passive(
    RawEcanSocket& socket,
    const std::array<JointUnit, kJointCount>& feedback,
    std::uint8_t sequence) {
    socket.send_payload(make_joint_payload(passive_units(feedback), sequence));
}

void send_feedback_handshake(
    RawEcanSocket& socket,
    const std::array<JointUnit, kJointCount>& feedback,
    std::uint8_t sequence) {
    for (const std::uint16_t control : {1U, 17U, 2U}) {
        auto units = passive_units(feedback);
        for (auto& unit : units) {
            unit.control = control;
        }
        socket.send_payload(make_joint_payload(units, sequence));
        std::cout << "HANDSHAKE control=" << control << " zero_gain=1" << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

bool receive_latest_feedback(
    RawEcanSocket& socket,
    std::array<JointUnit, kJointCount>& feedback,
    int first_timeout_ms) {
    std::vector<std::uint8_t> frame;
    bool received = false;
    for (int attempt = 0; attempt < 64; ++attempt) {
        if (!socket.receive_frame(frame, attempt == 0 ? first_timeout_ms : 0)) {
            break;
        }
        std::array<JointUnit, kJointCount> candidate{};
        if (parse_feedback(frame, candidate)) {
            feedback = candidate;
            received = true;
        }
    }
    return received;
}

float move_toward(float value, float destination, float step) {
    if (value < destination) {
        return std::min(destination, value + step);
    }
    return std::max(destination, value - step);
}

void update_observed(AxisState& state, const JointUnit& feedback) {
    state.min_position = std::min(state.min_position, feedback.position);
    state.max_position = std::max(state.max_position, feedback.position);
    state.max_abs_torque =
        std::max(state.max_abs_torque, std::abs(feedback.torque));
    state.max_abs_velocity =
        std::max(state.max_abs_velocity, std::abs(feedback.velocity));
}

void note_body_reversal(
    std::size_t index,
    AxisState& state,
    const JointUnit& feedback,
    const CycleOptions& options,
    bool contact) {
    if (contact) {
        if (state.direction > 0) {
            state.upper = std::max(
                state.center,
                feedback.position - static_cast<float>(options.backoff));
        } else {
            state.lower = std::min(
                state.center,
                feedback.position + static_cast<float>(options.backoff));
        }
        state.target = feedback.position -
            static_cast<float>(state.direction * options.backoff);
        std::cout << "LIMIT_REBOUND leg=" << index / 4 + 1
                  << " joint=" << index % 4 + 1
                  << " direction=" << state.direction
                  << " position=" << feedback.position
                  << " torque=" << feedback.torque
                  << " backoff=" << options.backoff << std::endl;
    } else {
        std::cout << "SOFT_REVERSAL leg=" << index / 4 + 1
                  << " joint=" << index % 4 + 1
                  << " position=" << feedback.position << std::endl;
    }
    state.direction = -state.direction;
    state.contact_samples = 0;
    state.phase_samples = 0;
    ++state.reversals;
    std::cout << "CYCLE_PROGRESS leg=" << index / 4 + 1
              << " joint=" << index % 4 + 1
              << " completed=" << state.reversals / 2
              << " target=" << options.count << std::endl;
    if (state.reversals >= options.count * 2) {
        state.complete = true;
        std::cout << "JOINT_DONE leg=" << index / 4 + 1
                  << " joint=" << index % 4 + 1
                  << " cycles=" << state.reversals / 2 << std::endl;
    }
}

void reset_after_feedback_recovery(
    std::array<AxisState, kJointCount>& axes,
    const std::array<JointUnit, kJointCount>& feedback,
    const CycleOptions& options) {
    for (std::size_t index = 0; index < axes.size(); ++index) {
        auto& state = axes[index];
        if (!state.selected || state.complete || state.skipped) {
            continue;
        }
        state.contact_samples = 0;
        state.target = feedback[index].position;
        if (state.kind == AxisKind::body) {
            state.center = feedback[index].position;
            state.lower = state.center - static_cast<float>(options.max_travel);
            state.upper = state.center + static_cast<float>(options.max_travel);
        } else {
            state.previous_position = feedback[index].position;
            state.has_previous_position = true;
        }
    }
}

bool all_axes_finished(const std::array<AxisState, kJointCount>& axes) {
    for (const auto& state : axes) {
        if (state.selected && !state.complete && !state.skipped) {
            return false;
        }
    }
    return true;
}

int run_cycle_session(const CycleOptions& options) {
    RawEcanSocket socket(options.interface_name);
    constexpr std::uint8_t sequence = 1;
    const auto selected = cycle_selection(options);
    std::array<JointUnit, kJointCount> feedback{};

    std::cout << "READY interface=" << options.interface_name
              << " mac=" << mac_text(socket.source_mac()) << std::endl;
    socket.send_payload(make_init_payload());

    auto next_wait_log = std::chrono::steady_clock::now();
    while (!g_stop_requested.load()) {
        if (receive_latest_feedback(socket, feedback, 200)) {
            break;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_wait_log) {
            std::cout << "WAITING_FOR_FEEDBACK phase=initial action=stay_alive"
                      << std::endl;
            next_wait_log = now + std::chrono::seconds(1);
            socket.send_payload(make_init_payload());
        }
    }
    if (g_stop_requested.load()) {
        return 130;
    }

    // motion_master is needed to bring up the CD1 feedback stream, but it must
    // stop before this process becomes the sole joint-command owner.
    const int service_stop_result =
        std::system("systemctl stop motion_master.service >/dev/null 2>&1");
    std::cout << "EXCLUSIVE_CONTROL motion_master_stop_rc="
              << service_stop_result << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    send_feedback_handshake(socket, feedback, sequence);
    for (int repeat = 0; repeat < 3; ++repeat) {
        send_passive(socket, feedback, sequence);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    std::array<AxisState, kJointCount> axes{};
    for (std::size_t index = 0; index < axes.size(); ++index) {
        auto& state = axes[index];
        state.selected = selected[index];
        if (!state.selected) {
            continue;
        }
        state.kind = index % 4 == 3 ? AxisKind::wheel : AxisKind::body;
        if (state.kind == AxisKind::body) {
            state.direction = kCd1FactoryTorques[index] < 0.0F ? -1 : 1;
        }
        state.center = feedback[index].position;
        state.target = state.center;
        state.lower = state.center - static_cast<float>(options.max_travel);
        state.upper = state.center + static_cast<float>(options.max_travel);
        state.previous_position = state.center;
        state.has_previous_position = true;
        update_observed(state, feedback[index]);

        if (state.kind == AxisKind::body &&
            (!std::isfinite(state.center) || std::abs(state.center) > 100.0F)) {
            state.skipped = true;
            std::cout << "AXIS_SKIPPED_ABNORMAL leg=" << index / 4 + 1
                      << " joint=" << index % 4 + 1
                      << " position=" << state.center
                      << " action=keep_passive" << std::endl;
        } else {
            std::cout << "AXIS_READY leg=" << index / 4 + 1
                      << " joint=" << index % 4 + 1
                      << " kind=" << (state.kind == AxisKind::wheel ? "wheel" : "body")
                      << " center=" << state.center << std::endl;
        }
    }

    std::cout << "MOTION_START mode=" << mode_name(options)
              << " selected=" << selection_text(selected)
              << " count=" << options.count
              << " joint4=wheel" << std::endl;

    auto last_feedback = std::chrono::steady_clock::now();
    const auto motion_started = last_feedback;
    auto next_tick = last_feedback;
    auto next_live_log = last_feedback;
    bool waiting_for_feedback = false;
    // A symmetric triangle wave with peak travel ``max_travel`` has a
    // constant slope of 4 * amplitude * frequency.  Using the configured
    // frequency here keeps the direct-controller probe bounded and avoids the
    // former hard-coded 1 rad/s search ramp.
    const float body_step = static_cast<float>(
        4.0 * options.max_travel * options.frequency * kLoopSeconds);
    while (!g_stop_requested.load() && !all_axes_finished(axes)) {
        const auto now = std::chrono::steady_clock::now();
        const bool got_feedback = receive_latest_feedback(socket, feedback, 2);
        if (got_feedback) {
            last_feedback = now;
            if (waiting_for_feedback) {
                waiting_for_feedback = false;
                reset_after_feedback_recovery(axes, feedback, options);
                std::cout << "FEEDBACK_RECOVERED action=resume_remaining_cycles"
                          << std::endl;
            }
        }

        const double feedback_age =
            std::chrono::duration<double>(now - last_feedback).count();
        if (feedback_age > options.feedback_timeout) {
            if (!waiting_for_feedback) {
                waiting_for_feedback = true;
                std::cout << "WAITING_FOR_FEEDBACK phase=motion action=release_and_wait"
                          << std::endl;
            }
            send_passive(socket, feedback, sequence);
            next_tick += std::chrono::milliseconds(5);
            std::this_thread::sleep_until(next_tick);
            continue;
        }

        auto units = passive_units(feedback);
        for (std::size_t index = 0; index < axes.size(); ++index) {
            auto& state = axes[index];
            const auto& actual = feedback[index];
            if (!state.selected || state.complete || state.skipped) {
                continue;
            }
            update_observed(state, actual);

            if (state.kind == AxisKind::wheel) {
                if (got_feedback && state.has_previous_position) {
                    double delta =
                        static_cast<double>(actual.position - state.previous_position);
                    while (delta > kPi) {
                        delta -= 2.0 * kPi;
                    }
                    while (delta < -kPi) {
                        delta += 2.0 * kPi;
                    }
                    if (std::abs(delta) <= 1.0) {
                        state.wheel_travel += std::abs(delta);
                    } else {
                        std::cout << "WARNING wheel_encoder_jump leg="
                                  << index / 4 + 1
                                  << " delta=" << delta << std::endl;
                    }
                    state.previous_position = actual.position;
                }
                state.has_previous_position = true;

                if (state.wheel_travel >= options.count * 2.0 * kPi) {
                    state.complete = true;
                    std::cout << "WHEEL_DONE leg=" << index / 4 + 1
                              << " turns=" << state.wheel_travel / (2.0 * kPi)
                              << std::endl;
                    continue;
                }

                const bool stalled =
                    std::abs(actual.torque) >= options.wheel_torque_limit &&
                    std::abs(actual.velocity) <= options.stall_velocity;
                state.contact_samples =
                    got_feedback && stalled ? state.contact_samples + 1 : 0;
                if (state.contact_samples >= kContactSamples) {
                    state.direction = -state.direction;
                    state.contact_samples = 0;
                    std::cout << "WHEEL_REBOUND leg=" << index / 4 + 1
                              << " position=" << actual.position
                              << " torque=" << actual.torque << std::endl;
                }

                auto& command = units[index];
                command.position = actual.position;
                command.velocity =
                    static_cast<float>(state.direction * options.wheel_speed);
                command.torque = 0.0F;
                command.kp = 0;
                command.kd = static_cast<std::int16_t>(options.wheel_kd);
                command.control = 60;
                continue;
            }

            const double factory_torque =
                std::abs(static_cast<double>(kCd1FactoryTorques[index]));
            if (got_feedback) {
                ++state.phase_samples;
            }
            const float soft_limit =
                state.direction > 0 ? state.upper : state.lower;
            state.target = move_toward(
                state.target,
                soft_limit,
                body_step);
            const bool reached_soft_limit =
                std::abs(state.target - soft_limit) <=
                std::max(1.0e-6F, body_step * 0.25F);
            const bool contact_armed =
                state.phase_samples >= kContactArmSamples;
            const bool contact =
                contact_armed &&
                std::abs(actual.torque) >=
                    std::min(factory_torque * 0.80, options.torque_limit) &&
                std::abs(actual.velocity) <=
                    std::max(0.06, options.stall_velocity) &&
                std::abs(state.target - actual.position) >=
                    std::max(0.03, options.tracking_error);
            state.contact_samples =
                got_feedback && contact ? state.contact_samples + 1 : 0;
            if (state.contact_samples >= kContactSamples) {
                note_body_reversal(index, state, actual, options, true);
            } else if (reached_soft_limit) {
                note_body_reversal(index, state, actual, options, false);
            } else if (state.phase_samples >= kSearchReverseSamples) {
                state.direction = -state.direction;
                state.phase_samples = 0;
                state.contact_samples = 0;
                state.target = actual.position;
                std::cout << "SEARCH_REVERSE leg=" << index / 4 + 1
                          << " joint=" << index % 4 + 1
                          << " reason=no_limit_feedback"
                          << " next_direction=" << state.direction << std::endl;
            }

            auto& command = units[index];
            const double gain_ramp = std::min(
                1.0,
                std::chrono::duration<double>(now - motion_started).count());
            command.position = state.target;
            command.velocity = 0.0F;
            command.torque = 0.0F;
            command.kp = static_cast<std::int16_t>(
                std::lround(gain_ramp * options.kp));
            command.kd = static_cast<std::int16_t>(options.kd);
            command.control = 4;
        }

        socket.send_payload(make_joint_payload(units, sequence));

        if (now >= next_live_log) {
            for (std::size_t index = 0; index < axes.size(); ++index) {
                const auto& state = axes[index];
                if (!state.selected || state.complete || state.skipped) {
                    continue;
                }
                std::cout << "LIVE leg=" << index / 4 + 1
                          << " joint=" << index % 4 + 1
                          << " target=" << state.target
                          << " actual=" << feedback[index].position
                          << " velocity=" << feedback[index].velocity
                          << " torque=" << feedback[index].torque;
                if (state.kind == AxisKind::wheel) {
                    std::cout << " turns="
                              << state.wheel_travel / (2.0 * kPi);
                } else {
                    std::cout << " cycles=" << state.reversals / 2
                              << " factory_torque="
                              << std::abs(kCd1FactoryTorques[index])
                              << " direction=" << state.direction;
                }
                std::cout << std::endl;
            }
            next_live_log = now + std::chrono::milliseconds(500);
        }

        next_tick += std::chrono::milliseconds(5);
        std::this_thread::sleep_until(next_tick);
    }

    for (int repeat = 0; repeat < 5; ++repeat) {
        send_passive(socket, feedback, sequence);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    for (std::size_t index = 0; index < axes.size(); ++index) {
        const auto& state = axes[index];
        if (!state.selected) {
            continue;
        }
        std::cout << "AXIS_RESULT leg=" << index / 4 + 1
                  << " joint=" << index % 4 + 1
                  << " skipped=" << (state.skipped ? 1 : 0)
                  << " min=" << state.min_position
                  << " max=" << state.max_position
                  << " torque_abs_max=" << state.max_abs_torque
                  << " velocity_abs_max=" << state.max_abs_velocity;
        if (state.kind == AxisKind::wheel) {
            std::cout << " turns=" << state.wheel_travel / (2.0 * kPi);
        } else {
            std::cout << " cycles=" << state.reversals / 2;
        }
        std::cout << std::endl;
    }
    std::cout << (g_stop_requested.load() ? "MOTION_STOPPED" : "MOTION_DONE")
              << std::endl;
    return g_stop_requested.load() ? 130 : 0;
}

int resilient_cycle_main(const CycleOptions& options) {
    std::cout << "START_ACCEPTED mode=" << mode_name(options)
              << " count=" << options.count
              << " policy=warnings_do_not_abort" << std::endl;
    while (!g_stop_requested.load()) {
        try {
            return run_cycle_session(options);
        } catch (const std::exception& error) {
            std::cout << "WAITING_FOR_CONTROLLER error=" << error.what()
                      << " action=retry" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    }
    return 130;
}

void print_cycle_usage() {
    std::cout
        << "usage: cd1_cycle_controller --cycle "
        << "--legs 1[,2] --joints 1[,2,3,4] --count 10 "
        << "[--max-travel 0.10 --frequency 0.10 --kp 80 --kd 4 "
        << "--torque-limit 3 --wheel-speed 0.5 --wheel-kd 1]"
        << std::endl
        << "joint 4 is always treated as a wheel; count means wheel turns."
        << std::endl;
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);
    if (argc >= 2 && std::string(argv[1]) == "--read-only") {
        return read_only_main();
    }
    if (argc >= 2 &&
        (std::string(argv[1]) == "--help" ||
         std::string(argv[1]) == "-h")) {
        print_cycle_usage();
        return 0;
    }
    if (argc >= 2 && std::string(argv[1]) != "--cycle") {
        std::cout << "WARNING unknown_mode=" << argv[1]
                  << " using=--cycle" << std::endl;
    }
    return resilient_cycle_main(parse_cycle_options(argc, argv));
}

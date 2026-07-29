// LD_PRELOAD filter for the vendor swing_leg_run program.
//
// It keeps the vendor program's proven ECAN initialization/ownership path, but
// rewrites each active joint-command packet so only the requested motor slots
// are enabled. Joints 1..3 use the post-homing CD1 position-loop profile from
// /opt/robot/bin/pid_config.ini. Joint 4 is always treated as a wheel and uses
// alternating velocity control.

#include <dlfcn.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <mutex>
#include <thread>

namespace {

constexpr std::size_t kFrameSize = 408;
constexpr std::size_t kUnitOffset = 24;
constexpr std::size_t kUnitSize = 24;
constexpr std::size_t kJointCount = 16;
constexpr std::size_t kLegCount = 4;
constexpr std::size_t kInternalHeaderSize = 10;
constexpr std::size_t kFeedbackPrefixSize = 40;
constexpr std::size_t kFeedbackDataOffset = 14 + kInternalHeaderSize;
constexpr std::size_t kFeedbackDataSize =
    kFeedbackPrefixSize + kUnitSize * kJointCount;
constexpr std::size_t kFeedbackUnitOffset =
    kFeedbackDataOffset + kFeedbackPrefixSize;
constexpr std::size_t kMinimumFeedbackFrameSize =
    kFeedbackDataOffset + kFeedbackDataSize;
constexpr double kPi = 3.14159265358979323846;

#pragma pack(push, 1)
struct JointUnit {
    std::uint8_t marker;
    std::uint8_t channel;
    std::uint8_t motor_id;
    std::uint8_t flags;
    float position;
    float velocity;
    float torque;
    std::int16_t kp;
    std::int16_t kd;
    std::uint16_t control;
    std::uint16_t extra;
};
#pragma pack(pop)

static_assert(sizeof(JointUnit) == kUnitSize, "joint packet layout mismatch");
static_assert(
    kFeedbackUnitOffset + kUnitSize * kJointCount == kMinimumFeedbackFrameSize,
    "feedback joint packet layout mismatch");

using SendTo = ssize_t (*)(
    int, const void*, std::size_t, int, const sockaddr*, socklen_t);
using RecvFrom = ssize_t (*)(
    int, void*, std::size_t, int, sockaddr*, socklen_t*);

std::atomic<std::uint32_t> feedback_valid_mask{0};
std::array<std::atomic<float>, kJointCount> feedback_positions{};
std::array<std::atomic<float>, kJointCount> feedback_velocities{};
std::array<std::atomic<float>, kJointCount> feedback_torques{};
std::array<std::atomic<std::uint64_t>, kJointCount> feedback_generations{};
std::atomic<bool> feedback_listener_ready{false};
std::once_flag feedback_listener_once;
std::mutex feedback_mutex;
std::mutex rewrite_mutex;
std::array<std::uint8_t, kMinimumFeedbackFrameSize> last_feedback_frame{};
bool last_feedback_frame_valid{false};
std::uint64_t duplicate_feedback_frames{0};

struct FactoryJointFeedbackStats {
    bool has_feedback{false};
    float first_position{0.0F};
    float last_position{0.0F};
    float minimum_position{0.0F};
    float maximum_position{0.0F};
    float last_velocity{0.0F};
    float last_torque{0.0F};
    float direction_extreme{0.0F};
    int travel_direction{0};
    int candidate_direction{0};
    int candidate_frames{0};
    int position_reversals{0};
    std::uint64_t packets{0};
    std::uint64_t samples{0};
    std::uint64_t duplicate_samples{0};
    double first_packet_at{-1.0};
    double last_packet_at{-1.0};
    double last_position_change_at{-1.0};
};

struct FactoryFeedbackState {
    bool active{false};
    double started_at{-1.0};
    double position_hysteresis{0.02};
    double position_change_epsilon{0.0001};
    double stale_seconds{0.75};
    int confirmation_frames{3};
    std::uint64_t fresh_frames{0};
    std::uint64_t duplicate_frame_baseline{0};
    std::array<FactoryJointFeedbackStats, kJointCount> joints{};
};

struct FactoryFeedbackSnapshot {
    double position_hysteresis{0.02};
    double position_change_epsilon{0.0001};
    double stale_seconds{0.75};
    int confirmation_frames{3};
    std::uint64_t fresh_frames{0};
    std::uint64_t duplicate_frames{0};
    std::array<FactoryJointFeedbackStats, kJointCount> joints{};
};

FactoryFeedbackState factory_feedback_state{};

enum class LimitPhase {
    approach,
    backoff,
    returning,
    complete,
};

struct LimitState {
    LimitPhase phase{LimitPhase::approach};
    int direction{1};
    int contact_samples{0};
    int limit_hits{0};
    double phase_started{-1.0};
    std::uint64_t last_feedback_generation{0};
    bool resistance_baseline_ready{false};
    double resistance_baseline{0.0};
    bool command_position_ready{false};
    double command_position{0.0};
    double command_updated_at{-1.0};
    std::array<double, 2> contact_targets{};
    double return_target{0.0};
};

void reset_limit_baseline(LimitState& state) {
    state.contact_samples = 0;
    state.resistance_baseline_ready = false;
    state.resistance_baseline = 0.0;
}

// J2/J3 use the vendor's calibrated command coordinates, while the feedback
// stream uses a different coordinate convention.  The recovery guard compares
// only changes inside each convention: if the vendor keeps moving a target but
// the measured joint stays still, the selected leg is returned to its centre.
struct J23JointWatch {
    bool has_command{false};
    bool has_feedback{false};
    float last_command{0.0F};
    float last_feedback{0.0F};
    std::uint64_t last_feedback_generation{0};
    int stalled_samples{0};
};

struct J23LegRecoveryState {
    bool returning_to_center{false};
    int trigger_joint{0};
    double triggered_at{-1.0};
    std::array<J23JointWatch, 2> joints{};
};

constexpr std::array<float, kJointCount> kCd1FactoryTorques{
    -1.2F, -2.5F, -2.5F, 0.0F,
     2.0F,  2.5F,  2.5F, 0.0F,
     1.2F,  2.5F,  2.5F, 0.0F,
    -1.2F, -2.5F, -2.5F, 0.0F,
};

SendTo real_sendto() {
    static SendTo function =
        reinterpret_cast<SendTo>(dlsym(RTLD_NEXT, "sendto"));
    return function;
}

RecvFrom real_recvfrom() {
    static RecvFrom function =
        reinterpret_cast<RecvFrom>(dlsym(RTLD_NEXT, "recvfrom"));
    return function;
}

int env_integer(const char* name, int fallback, int minimum, int maximum) {
    const char* text = std::getenv(name);
    if (text == nullptr || *text == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const long value = std::strtol(text, &end, 10);
    if (end == text || *end != '\0') {
        return fallback;
    }
    return static_cast<int>(std::clamp(value, static_cast<long>(minimum),
                                      static_cast<long>(maximum)));
}

double env_number(
    const char* name, double fallback, double minimum, double maximum) {
    const char* text = std::getenv(name);
    if (text == nullptr || *text == '\0') {
        return fallback;
    }
    char* end = nullptr;
    const double value = std::strtod(text, &end);
    if (end == text || *end != '\0' || !std::isfinite(value)) {
        return fallback;
    }
    return std::clamp(value, minimum, maximum);
}

int selected_legs_mask() {
    static const int value = [] {
        const char* text = std::getenv("CD1_LEGS_MASK");
        if (text != nullptr && *text != '\0') {
            return env_integer("CD1_LEGS_MASK", 1, 1, 15);
        }
        const int leg = env_integer("CD1_ISOLATE_LEG", 1, 1, 4);
        return 1 << (leg - 1);
    }();
    return value;
}

int selected_joints_mask() {
    static const int value = [] {
        const char* text = std::getenv("CD1_JOINTS_MASK");
        if (text != nullptr && *text != '\0') {
            return env_integer("CD1_JOINTS_MASK", 1, 1, 15);
        }
        const int joint = env_integer("CD1_ISOLATE_JOINT", 1, 1, 4);
        return 1 << (joint - 1);
    }();
    return value;
}

bool is_selected(std::size_t index) {
    const int leg = static_cast<int>(index / 4);
    const int joint = static_cast<int>(index % 4);
    return (selected_legs_mask() & (1 << leg)) != 0 &&
           (selected_joints_mask() & (1 << joint)) != 0;
}

int joint1_direction(std::size_t index) {
    // Live CD1 verification: leg 2 is correct; legs 1, 3 and 4 are reversed.
    static constexpr int kDirectionByLeg[kLegCount] = {-1, 1, -1, -1};
    const std::size_t leg = index / 4;
    return kDirectionByLeg[leg];
}

std::size_t primary_selected_index() {
    for (std::size_t index = 0; index < kJointCount; ++index) {
        if (is_selected(index)) {
            return index;
        }
    }
    return 0;
}

double monotonic_seconds() {
    timespec value{};
    clock_gettime(CLOCK_MONOTONIC, &value);
    return static_cast<double>(value.tv_sec) +
           static_cast<double>(value.tv_nsec) / 1.0e9;
}

std::uint16_t byte_sum(const std::uint8_t* bytes, std::size_t size) {
    std::uint32_t total = 0;
    for (std::size_t index = 0; index < size; ++index) {
        total += bytes[index];
    }
    return static_cast<std::uint16_t>(total & 0xFFFFU);
}

void write_u16(std::uint8_t* bytes, std::uint16_t value) {
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFU);
    bytes[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
}

std::uint16_t read_u16(const std::uint8_t* bytes) {
    return static_cast<std::uint16_t>(bytes[0]) |
           (static_cast<std::uint16_t>(bytes[1]) << 8U);
}

double factory_position_hysteresis() {
    static const double value = env_number(
        "CD1_POSITION_REVERSAL_HYSTERESIS", 0.02, 0.001, 0.50);
    return value;
}

double factory_position_change_epsilon() {
    static const double value = env_number(
        "CD1_POSITION_CHANGE_EPSILON", 0.0001, 0.000001, 0.01);
    return value;
}

double factory_feedback_stale_seconds() {
    static const double value =
        env_number("CD1_FEEDBACK_STALE_SECONDS", 0.75, 0.10, 10.0);
    return value;
}

int factory_reversal_confirmation_frames() {
    static const int value =
        env_integer("CD1_POSITION_REVERSAL_FRAMES", 3, 1, 20);
    return value;
}

void clear_direction_candidate(FactoryJointFeedbackStats& stats) {
    stats.candidate_direction = 0;
    stats.candidate_frames = 0;
}

void consider_direction_candidate(
    FactoryJointFeedbackStats& stats,
    int direction,
    float position,
    int confirmation_frames) {
    if (stats.candidate_direction == direction) {
        ++stats.candidate_frames;
    } else {
        stats.candidate_direction = direction;
        stats.candidate_frames = 1;
    }
    if (stats.candidate_frames < confirmation_frames) {
        return;
    }
    const bool initial_direction = stats.travel_direction == 0;
    if (!initial_direction && stats.travel_direction != direction) {
        ++stats.position_reversals;
    }
    stats.travel_direction = direction;
    stats.direction_extreme =
        initial_direction
            ? (direction > 0 ? stats.maximum_position
                             : stats.minimum_position)
            : position;
    clear_direction_candidate(stats);
}

void update_factory_joint_feedback(
    FactoryJointFeedbackStats& stats,
    const JointUnit& unit,
    double now,
    const FactoryFeedbackState& state) {
    ++stats.packets;
    stats.last_packet_at = now;
    if (stats.has_feedback &&
        unit.position == stats.last_position &&
        unit.velocity == stats.last_velocity &&
        unit.torque == stats.last_torque) {
        ++stats.duplicate_samples;
        return;
    }

    ++stats.samples;
    if (!stats.has_feedback) {
        stats.has_feedback = true;
        stats.first_position = unit.position;
        stats.last_position = unit.position;
        stats.minimum_position = unit.position;
        stats.maximum_position = unit.position;
        stats.last_velocity = unit.velocity;
        stats.last_torque = unit.torque;
        stats.direction_extreme = unit.position;
        stats.first_packet_at = now;
        stats.last_position_change_at = now;
        return;
    }

    if (std::abs(
            static_cast<double>(unit.position - stats.last_position)) >=
        state.position_change_epsilon) {
        stats.last_position_change_at = now;
    }
    stats.last_position = unit.position;
    stats.last_velocity = unit.velocity;
    stats.last_torque = unit.torque;
    stats.minimum_position =
        std::min(stats.minimum_position, unit.position);
    stats.maximum_position =
        std::max(stats.maximum_position, unit.position);

    const float hysteresis =
        static_cast<float>(state.position_hysteresis);
    if (stats.travel_direction == 0) {
        const float displacement =
            unit.position - stats.first_position;
        if (displacement >= hysteresis) {
            consider_direction_candidate(
                stats, 1, unit.position, state.confirmation_frames);
        } else if (displacement <= -hysteresis) {
            consider_direction_candidate(
                stats, -1, unit.position, state.confirmation_frames);
        } else {
            clear_direction_candidate(stats);
        }
        return;
    }

    if (stats.travel_direction > 0) {
        stats.direction_extreme =
            std::max(stats.direction_extreme, unit.position);
        if (stats.direction_extreme - unit.position >= hysteresis) {
            consider_direction_candidate(
                stats, -1, unit.position, state.confirmation_frames);
        } else {
            clear_direction_candidate(stats);
        }
        return;
    }

    stats.direction_extreme =
        std::min(stats.direction_extreme, unit.position);
    if (unit.position - stats.direction_extreme >= hysteresis) {
        consider_direction_candidate(
            stats, 1, unit.position, state.confirmation_frames);
    } else {
        clear_direction_candidate(stats);
    }
}

void begin_factory_feedback(double now) {
    std::lock_guard<std::mutex> lock(feedback_mutex);
    factory_feedback_state.active = true;
    factory_feedback_state.started_at = now;
    factory_feedback_state.position_hysteresis =
        factory_position_hysteresis();
    factory_feedback_state.position_change_epsilon =
        factory_position_change_epsilon();
    factory_feedback_state.stale_seconds =
        factory_feedback_stale_seconds();
    factory_feedback_state.confirmation_frames =
        factory_reversal_confirmation_frames();
    factory_feedback_state.fresh_frames = 0;
    factory_feedback_state.duplicate_frame_baseline =
        duplicate_feedback_frames;
    last_feedback_frame_valid = false;
    for (auto& stats : factory_feedback_state.joints) {
        stats = FactoryJointFeedbackStats{};
    }
}

FactoryFeedbackSnapshot snapshot_factory_feedback(bool finish) {
    std::lock_guard<std::mutex> lock(feedback_mutex);
    if (finish) {
        factory_feedback_state.active = false;
    }
    FactoryFeedbackSnapshot snapshot{};
    snapshot.position_hysteresis =
        factory_feedback_state.position_hysteresis;
    snapshot.position_change_epsilon =
        factory_feedback_state.position_change_epsilon;
    snapshot.stale_seconds = factory_feedback_state.stale_seconds;
    snapshot.confirmation_frames =
        factory_feedback_state.confirmation_frames;
    snapshot.fresh_frames = factory_feedback_state.fresh_frames;
    snapshot.duplicate_frames =
        duplicate_feedback_frames -
        factory_feedback_state.duplicate_frame_baseline;
    snapshot.joints = factory_feedback_state.joints;
    return snapshot;
}

double feedback_age(double now, double timestamp) {
    return timestamp < 0.0 ? std::numeric_limits<double>::infinity()
                           : std::max(0.0, now - timestamp);
}

const char* factory_feedback_status(
    const FactoryJointFeedbackStats& stats,
    double now,
    double stale_seconds) {
    if (!stats.has_feedback || stats.samples == 0) {
        return "no_feedback";
    }
    if (feedback_age(now, stats.last_packet_at) > stale_seconds ||
        (std::abs(static_cast<double>(stats.last_velocity)) > 0.03 &&
         feedback_age(now, stats.last_position_change_at) >
             stale_seconds)) {
        return "stale";
    }
    return "fresh";
}

bool is_joint_command(const std::uint8_t* frame, std::size_t size) {
    return size == kFrameSize &&
           frame[12] == 0x44 && frame[13] == 0x52 &&
           frame[14] == 0x44 && frame[15] == 0x52 &&
           frame[18] == 0x12 && frame[19] == 0x89 &&
           frame[20] == 0x80 && frame[21] == 0x01;
}

void inspect_feedback(const std::uint8_t* frame, std::size_t size) {
    constexpr std::uint16_t kFeedbackCommand = 0x8921;
    if (size < kMinimumFeedbackFrameSize ||
        frame[12] != 0x44 || frame[13] != 0x52 ||
        frame[14] != 0x44 || frame[15] != 0x52 ||
        read_u16(frame + 18) != kFeedbackCommand ||
        read_u16(frame + 20) < kFeedbackDataSize) {
        return;
    }
    const std::size_t data_size = read_u16(frame + 20);
    if (size < kFeedbackDataOffset + data_size ||
        read_u16(frame + 22) !=
            byte_sum(frame + kFeedbackDataOffset, data_size)) {
        return;
    }

    std::array<JointUnit, kJointCount> units{};
    std::memcpy(
        units.data(),
        frame + kFeedbackUnitOffset,
        sizeof(units));
    const double now = monotonic_seconds();
    std::lock_guard<std::mutex> lock(feedback_mutex);
    if (last_feedback_frame_valid &&
        std::equal(
            frame,
            frame + kMinimumFeedbackFrameSize,
            last_feedback_frame.begin())) {
        ++duplicate_feedback_frames;
        return;
    }
    std::copy(
        frame,
        frame + kMinimumFeedbackFrameSize,
        last_feedback_frame.begin());
    last_feedback_frame_valid = true;
    if (factory_feedback_state.active) {
        ++factory_feedback_state.fresh_frames;
    }

    std::uint32_t valid_bits = 0;
    for (std::size_t index = 0; index < kJointCount; ++index) {
        const JointUnit& unit = units[index];
        if (unit.marker != 0x79 || !std::isfinite(unit.position) ||
            !std::isfinite(unit.velocity) || !std::isfinite(unit.torque)) {
            continue;
        }
        feedback_positions[index].store(
            unit.position, std::memory_order_relaxed);
        feedback_velocities[index].store(
            unit.velocity, std::memory_order_relaxed);
        feedback_torques[index].store(
            unit.torque, std::memory_order_relaxed);
        feedback_generations[index].fetch_add(1, std::memory_order_release);
        valid_bits |= 1U << index;
        if (factory_feedback_state.active && is_selected(index)) {
            update_factory_joint_feedback(
                factory_feedback_state.joints[index],
                unit,
                now,
                factory_feedback_state);
        }
    }
    feedback_valid_mask.fetch_or(valid_bits, std::memory_order_release);
}

void feedback_listener() {
    const int descriptor = ::socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    if (descriptor < 0) {
        std::fprintf(
            stderr, "ISOLATOR_FEEDBACK_LISTENER_ERROR stage=socket errno=%d\n",
            errno);
        return;
    }
    ifreq request{};
    std::strncpy(request.ifr_name, "eth1", IFNAMSIZ - 1);
    if (::ioctl(descriptor, SIOCGIFINDEX, &request) < 0) {
        std::fprintf(
            stderr, "ISOLATOR_FEEDBACK_LISTENER_ERROR stage=ifindex errno=%d\n",
            errno);
        ::close(descriptor);
        return;
    }
    const int interface_index = request.ifr_ifindex;
    std::memset(&request, 0, sizeof(request));
    std::strncpy(request.ifr_name, "eth1", IFNAMSIZ - 1);
    if (::ioctl(descriptor, SIOCGIFHWADDR, &request) < 0) {
        std::fprintf(
            stderr, "ISOLATOR_FEEDBACK_LISTENER_ERROR stage=hwaddr errno=%d\n",
            errno);
        ::close(descriptor);
        return;
    }
    sockaddr_ll binding{};
    binding.sll_family = AF_PACKET;
    binding.sll_protocol = htons(ETH_P_ALL);
    binding.sll_ifindex = interface_index;
    std::memcpy(binding.sll_addr, request.ifr_hwaddr.sa_data, ETH_ALEN);
    if (::bind(
            descriptor,
            reinterpret_cast<const sockaddr*>(&binding),
            sizeof(binding)) < 0) {
        std::fprintf(
            stderr, "ISOLATOR_FEEDBACK_LISTENER_ERROR stage=bind errno=%d\n",
            errno);
        ::close(descriptor);
        return;
    }
    const int descriptor_flags = ::fcntl(descriptor, F_GETFL, 0);
    if (descriptor_flags < 0 ||
        ::fcntl(descriptor, F_SETFL, descriptor_flags | O_NONBLOCK) < 0) {
        std::fprintf(
            stderr, "ISOLATOR_FEEDBACK_LISTENER_ERROR stage=nonblock errno=%d\n",
            errno);
        ::close(descriptor);
        return;
    }
    feedback_listener_ready.store(true, std::memory_order_release);

    std::array<std::uint8_t, 2048> buffer{};
    while (true) {
        pollfd event{descriptor, POLLIN, 0};
        const int ready = ::poll(&event, 1, 50);
        if (ready <= 0 || (event.revents & POLLIN) == 0) {
            continue;
        }
        sockaddr_ll address{};
        socklen_t address_size = sizeof(address);
        const ssize_t received = real_recvfrom()(
            descriptor,
            buffer.data(),
            buffer.size(),
            static_cast<int>(0x80000000U),
            reinterpret_cast<sockaddr*>(&address),
            &address_size);
        if (received <= 0 ||
            static_cast<std::size_t>(received) > buffer.size()) {
            continue;
        }
        inspect_feedback(buffer.data(), static_cast<std::size_t>(received));
    }
}

void start_feedback_listener() {
    std::call_once(feedback_listener_once, [] {
        std::thread(feedback_listener).detach();
    });
}

void make_passive(JointUnit& unit) {
    unit.velocity = 0.0F;
    unit.torque = 0.0F;
    unit.kp = 0;
    unit.kd = 0;
    unit.control = 1;
}

void rewrite_active_frame(std::uint8_t* frame) {
    static const std::size_t primary_index = primary_selected_index();
    static const int primary_leg = static_cast<int>(primary_index / 4) + 1;
    static const int primary_joint = static_cast<int>(primary_index % 4) + 1;
    static const double test_seconds =
        env_number("CD1_TEST_SECONDS", 60.0, 2.0, 21600.0);
    static const double wheel_speed =
        env_number("CD1_WHEEL_SPEED", 1.0, 0.05, 3.0);
    static const bool wheel_alternate =
        env_integer("CD1_WHEEL_ALTERNATE", 1, 0, 1) != 0;
    static const bool limit_bounce =
        env_integer("CD1_LIMIT_BOUNCE", 0, 0, 1) != 0;
    static const bool start_reverse =
        env_integer("CD1_START_REVERSE", 0, 0, 1) != 0;
    static const bool j1_one_sided =
        env_integer("CD1_J1_ONE_SIDED", 0, 0, 1) != 0;
    static const bool observe_only =
        env_integer("CD1_OBSERVE_ONLY", 0, 0, 1) != 0;
    static const bool use_factory_trajectory =
        env_integer("CD1_USE_FACTORY_TRAJECTORY", 0, 0, 1) != 0;
    static const bool use_vendor_home_sequence =
        env_integer("CD1_USE_VENDOR_HOME_SEQUENCE", 0, 0, 1) != 0;
    static const bool vendor_home_reverse =
        env_integer("CD1_VENDOR_HOME_REVERSE", 0, 0, 1) != 0;
    static const int companion_hold_joint =
        env_integer("CD1_HOLD_COMPANION_JOINT", 0, 0, 4);
    static const bool use_factory_j23 =
        env_integer("CD1_USE_FACTORY_J23", 0, 0, 1) != 0;
    static const bool factory_j23_reverse =
        env_integer("CD1_FACTORY_J23_REVERSE", 0, 0, 1) != 0;
    static const double limit_speed =
        env_number("CD1_LIMIT_SPEED", 0.55, 0.10, 1.0);
    static const double joint1_limit_speed =
        env_number("CD1_J1_LIMIT_SPEED", 0.30, 0.10, 0.70);
    static const double joint1_limit_max_travel =
        env_number("CD1_J1_LIMIT_MAX_TRAVEL", 0.70, 0.10, 1.50);
    static const double joint23_limit_max_travel =
        env_number("CD1_J23_LIMIT_MAX_TRAVEL", 1.20, 0.10, 2.50);
    static const double limit_stall_velocity =
        env_number("CD1_LIMIT_STALL_VELOCITY", 0.06, 0.01, 0.20);
    static const double limit_backoff_seconds =
        env_number("CD1_LIMIT_BACKOFF_SECONDS", 0.80, 0.20, 2.0);
    static const double limit_approach_seconds =
        env_number("CD1_LIMIT_APPROACH_SECONDS", 12.0, 2.0, 30.0);
    static const int limit_contact_frames =
        env_integer("CD1_LIMIT_CONTACT_FRAMES", 3, 2, 60);
    static const int limit_max_hits =
        env_integer("CD1_LIMIT_MAX_HITS", 2, 2, 2);
    static const double limit_arm_delay =
        env_number("CD1_LIMIT_ARM_DELAY", 15.0, 0.0, 30.0);
    static const double limit_return_seconds =
        env_number("CD1_LIMIT_RETURN_SECONDS", 1.20, 0.20, 2.00);
    static const double limit_return_abort_torque_ratio =
        env_number("CD1_LIMIT_RETURN_ABORT_TORQUE_RATIO", 1.00, 0.50, 2.00);
    static const double limit_baseline_alpha =
        env_number("CD1_LIMIT_BASELINE_ALPHA", 0.08, 0.01, 0.50);
    static const double limit_torque_jump_ratio =
        env_number("CD1_LIMIT_TORQUE_JUMP_RATIO", 0.25, 0.05, 1.00);
    static const double limit_torque_jump_floor =
        env_number("CD1_LIMIT_TORQUE_JUMP_FLOOR", 0.30, 0.05, 5.00);
    static const double limit_torque_jump_baseline_ratio =
        env_number("CD1_LIMIT_TORQUE_JUMP_BASELINE_RATIO", 0.35, 0.05, 2.00);
    static const double limit_speed_drop_ratio =
        env_number("CD1_LIMIT_SPEED_DROP_RATIO", 0.45, 0.05, 0.95);
    static const double amplitude =
        env_number("CD1_POSITION_AMPLITUDE", 0.20, 0.002, 2.00);
    static const double center_shift =
        env_number("CD1_POSITION_CENTER_SHIFT", 0.0, -3.0, 3.0);
    static const double frequency =
        env_number("CD1_POSITION_FREQUENCY", 0.15, 0.05, 0.50);
    static const int body_kp =
        env_integer("CD1_BODY_KP", 180, 0, 1000);
    static const int body_kd =
        env_integer("CD1_BODY_KD", 2, 0, 100);
    static const int joint23_kp =
        env_integer("CD1_J23_KP", 140, 0, 1000);
    static const int joint23_kd =
        env_integer("CD1_J23_KD", 6, 0, 100);
    static const int wheel_kd =
        env_integer("CD1_WHEEL_KD", 100, 0, 1000);
    static const bool j23_return_on_stall =
        env_integer("CD1_J23_RETURN_ON_STALL", 1, 0, 1) != 0;
    static const double j23_command_delta =
        env_number("CD1_J23_RECOVERY_COMMAND_DELTA", 0.010, 0.001, 0.30);
    static const double j23_feedback_delta =
        env_number("CD1_J23_RECOVERY_FEEDBACK_DELTA", 0.0015, 0.0001, 0.10);
    static const double j23_stall_velocity =
        env_number("CD1_J23_RECOVERY_STALL_VELOCITY", 0.040, 0.005, 0.50);
    static const int j23_stall_samples =
        env_integer("CD1_J23_RECOVERY_SAMPLES", 5, 2, 60);

    auto* units = reinterpret_cast<JointUnit*>(frame + kUnitOffset);
    bool has_active_control = false;
    int reference_kp = 0;
    for (std::size_t index = 0; index < kJointCount; ++index) {
        has_active_control = has_active_control || units[index].control == 4;
        if (index % 4 < 3) {
            reference_kp =
                std::max(reference_kp, std::abs(static_cast<int>(units[index].kp)));
        }
    }
    // Start before the vendor's initialization frames are sent.  Those frames
    // enable the ECAN feedback stream used for limit contact sensing.
    if (limit_bounce || use_factory_trajectory || use_factory_j23 ||
        use_vendor_home_sequence || observe_only) {
        start_feedback_listener();
    }
    // Leave the vendor's three initialization frames (1, 17, 2) untouched.
    if (!has_active_control) {
        return;
    }

    if (observe_only) {
        static double next_observation = 0.0;
        const double now = monotonic_seconds();
        if (now >= next_observation) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                if (!is_selected(index)) {
                    continue;
                }
                const JointUnit& original = units[index];
                const bool feedback_valid =
                    (feedback_valid_mask.load(std::memory_order_acquire) &
                     (1U << index)) != 0;
                std::fprintf(
                    stderr,
                    "FACTORY_OBSERVE leg=%zu joint=%zu "
                    "actual_position=%+.6f actual_velocity=%+.6f "
                    "actual_torque=%+.6f feedback=%s "
                    "command_position=%+.6f kp=%d kd=%d control=%u\n",
                    index / 4 + 1,
                    index % 4 + 1,
                    feedback_valid ? static_cast<double>(
                        feedback_positions[index].load(std::memory_order_relaxed))
                                   : 0.0,
                    feedback_valid ? static_cast<double>(
                        feedback_velocities[index].load(std::memory_order_relaxed))
                                   : 0.0,
                    feedback_valid ? static_cast<double>(
                        feedback_torques[index].load(std::memory_order_relaxed))
                                   : 0.0,
                    feedback_valid ? "valid" : "unavailable",
                    static_cast<double>(original.position),
                    static_cast<int>(original.kp),
                    static_cast<int>(original.kd),
                    static_cast<unsigned int>(original.control));
            }
            std::fflush(stderr);
            next_observation = now + 0.25;
        }
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        return;
    }

    // AutoSetHome2 already carries a calibrated, multi-stage CD1 homing
    // sequence: approach/load, position travel, limit seating, and return.
    // Preserve that sequence byte-for-byte for the selected joint only;
    // passive-rewrite every other joint so a whole-robot homing request cannot
    // move an unselected leg.
    if (use_vendor_home_sequence) {
        static bool home_sequence_announced = false;
        static std::array<float, kJointCount> companion_hold_positions{};
        static std::array<bool, kJointCount> companion_hold_initialized{};
        static double next_home_feedback_log = 0.0;
        std::array<JointUnit, kJointCount> vendor_units{};
        std::copy(units, units + kJointCount, vendor_units.begin());
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
            if (is_selected(index)) {
                units[index] = vendor_units[index];
                const int joint = static_cast<int>(index % 4) + 1;
                if (joint == companion_hold_joint) {
                    if (!companion_hold_initialized[index]) {
                        companion_hold_positions[index] = units[index].position;
                        companion_hold_initialized[index] = true;
                    }
                    units[index].position = companion_hold_positions[index];
                    units[index].velocity = 0.0F;
                    units[index].torque = 0.0F;
                    units[index].control = 4;
                } else if (vendor_home_reverse) {
                    units[index].position = -units[index].position;
                    units[index].velocity = -units[index].velocity;
                    units[index].torque = -units[index].torque;
                }
            }
        }
        if (!home_sequence_announced) {
            std::fprintf(
                stderr,
                "VENDOR_HOME_SEQUENCE_BEGIN legs_mask=%d joints_mask=%d "
                "direction=%s selected_slots=vendor_exact "
                "other_joints=passive\\n",
                selected_legs_mask(),
                selected_joints_mask(),
                vendor_home_reverse ? "mirrored" : "vendor");
            if (companion_hold_joint != 0) {
                std::fprintf(
                    stderr,
                    "VENDOR_HOME_COMPANION_HOLD leg=%d target_joint=%d "
                    "companion_joint=%d action=hold_position\n",
                    primary_leg,
                    primary_joint,
                    companion_hold_joint);
            }
            std::fflush(stderr);
            home_sequence_announced = true;
        }
        const double now = monotonic_seconds();
        if (now >= next_home_feedback_log) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                if (!is_selected(index)) {
                    continue;
                }
                const bool feedback_valid =
                    (feedback_valid_mask.load(std::memory_order_acquire) &
                     (1U << index)) != 0;
                std::fprintf(
                    stderr,
                    "VENDOR_HOME_FEEDBACK leg=%zu joint=%zu actual_position=%+.6f "
                    "actual_velocity=%+.6f actual_torque=%+.6f feedback=%s\n",
                    index / 4 + 1,
                    index % 4 + 1,
                    feedback_valid ? static_cast<double>(
                        feedback_positions[index].load(std::memory_order_relaxed)) : 0.0,
                    feedback_valid ? static_cast<double>(
                        feedback_velocities[index].load(std::memory_order_relaxed)) : 0.0,
                    feedback_valid ? static_cast<double>(
                        feedback_torques[index].load(std::memory_order_relaxed)) : 0.0,
                    feedback_valid ? "valid" : "unavailable");
            }
            std::fflush(stderr);
            next_home_feedback_log = now + 0.25;
        }
        return;
    }

    // For joints 1..3, the vendor trajectory already contains the calibrated
    // CD1 command coordinates, direction reversals, and gain ramp.  Keeping the
    // selected vendor slots byte-for-byte avoids replacing those coordinates
    // with a synthetic center.  Unselected slots remain passive.
    if (use_factory_trajectory && (selected_joints_mask() & (1 << 3)) == 0) {
        static double factory_trajectory_started = -1.0;
        static bool factory_trajectory_announced = false;
        static bool factory_trajectory_finished = false;
        static double next_factory_feedback_log = 0.0;
        const double now = monotonic_seconds();
        if (factory_trajectory_started < 0.0) {
            factory_trajectory_started = now;
            begin_factory_feedback(now);
        }
        const double elapsed = now - factory_trajectory_started;
        std::array<JointUnit, kJointCount> vendor_units{};
        std::copy(units, units + kJointCount, vendor_units.begin());
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
            if (is_selected(index) && elapsed < test_seconds) {
                units[index] = vendor_units[index];
            }
        }
        if (!factory_trajectory_announced) {
            std::fprintf(
                stderr,
                "FACTORY_TRAJECTORY_BEGIN legs_mask=%d joints_mask=%d "
                "seconds=%.1f selected_slots=vendor_exact "
                "position_hysteresis=%.6f confirmation_frames=%d "
                "stale_seconds=%.3f\n",
                selected_legs_mask(),
                selected_joints_mask(),
                test_seconds,
                factory_position_hysteresis(),
                factory_reversal_confirmation_frames(),
                factory_feedback_stale_seconds());
            std::fflush(stderr);
            factory_trajectory_announced = true;
        }
        if (now >= next_factory_feedback_log) {
            const FactoryFeedbackSnapshot snapshot =
                snapshot_factory_feedback(false);
            for (std::size_t index = 0; index < kJointCount; ++index) {
                if (!is_selected(index)) {
                    continue;
                }
                const FactoryJointFeedbackStats& stats =
                    snapshot.joints[index];
                const char* status = factory_feedback_status(
                    stats, now, snapshot.stale_seconds);
                if (!stats.has_feedback) {
                    std::fprintf(
                        stderr,
                        "FACTORY_TRAJECTORY_FEEDBACK leg=%zu joint=%zu "
                        "elapsed=%.3f status=no_feedback packets=0 "
                        "samples=0 fresh_frames=%llu "
                        "duplicate_frames=%llu\n",
                        index / 4 + 1,
                        index % 4 + 1,
                        elapsed,
                        static_cast<unsigned long long>(
                            snapshot.fresh_frames),
                        static_cast<unsigned long long>(
                            snapshot.duplicate_frames));
                    continue;
                }
                std::fprintf(
                    stderr,
                    "FACTORY_TRAJECTORY_FEEDBACK leg=%zu joint=%zu "
                    "elapsed=%.3f status=%s first=%+.6f actual=%+.6f "
                    "velocity=%+.6f torque=%+.6f minimum=%+.6f "
                    "maximum=%+.6f span=%.6f position_reversals=%d "
                    "packets=%llu samples=%llu duplicate_samples=%llu "
                    "feedback_age=%.3f position_age=%.3f "
                    "duplicate_frames=%llu\n",
                    index / 4 + 1,
                    index % 4 + 1,
                    elapsed,
                    status,
                    static_cast<double>(stats.first_position),
                    static_cast<double>(stats.last_position),
                    static_cast<double>(stats.last_velocity),
                    static_cast<double>(stats.last_torque),
                    static_cast<double>(stats.minimum_position),
                    static_cast<double>(stats.maximum_position),
                    static_cast<double>(
                        stats.maximum_position - stats.minimum_position),
                    stats.position_reversals,
                    static_cast<unsigned long long>(stats.packets),
                    static_cast<unsigned long long>(stats.samples),
                    static_cast<unsigned long long>(
                        stats.duplicate_samples),
                    feedback_age(now, stats.last_packet_at),
                    feedback_age(
                        now, stats.last_position_change_at),
                    static_cast<unsigned long long>(
                        snapshot.duplicate_frames));
            }
            std::fflush(stderr);
            next_factory_feedback_log = now + 0.5;
        }
        if (elapsed >= test_seconds && !factory_trajectory_finished) {
            const FactoryFeedbackSnapshot snapshot =
                snapshot_factory_feedback(true);
            std::fprintf(
                stderr,
                "FACTORY_TRAJECTORY_END legs_mask=%d joints_mask=%d "
                "elapsed=%.1f fresh_frames=%llu "
                "duplicate_frames=%llu\n",
                selected_legs_mask(),
                selected_joints_mask(),
                elapsed,
                static_cast<unsigned long long>(snapshot.fresh_frames),
                static_cast<unsigned long long>(
                    snapshot.duplicate_frames));
            for (std::size_t index = 0; index < kJointCount; ++index) {
                if (!is_selected(index)) {
                    continue;
                }
                const FactoryJointFeedbackStats& stats =
                    snapshot.joints[index];
                const char* status = factory_feedback_status(
                    stats, now, snapshot.stale_seconds);
                if (!stats.has_feedback) {
                    std::fprintf(
                        stderr,
                        "FACTORY_TRAJECTORY_RESULT leg=%zu joint=%zu "
                        "status=no_feedback packets=0 samples=0 "
                        "fresh_frames=%llu duplicate_frames=%llu\n",
                        index / 4 + 1,
                        index % 4 + 1,
                        static_cast<unsigned long long>(
                            snapshot.fresh_frames),
                        static_cast<unsigned long long>(
                            snapshot.duplicate_frames));
                    continue;
                }
                std::fprintf(
                    stderr,
                    "FACTORY_TRAJECTORY_RESULT leg=%zu joint=%zu "
                    "status=%s first=%+.6f last=%+.6f minimum=%+.6f "
                    "maximum=%+.6f span=%.6f position_reversals=%d "
                    "packets=%llu samples=%llu duplicate_samples=%llu "
                    "feedback_age=%.3f position_age=%.3f\n",
                    index / 4 + 1,
                    index % 4 + 1,
                    status,
                    static_cast<double>(stats.first_position),
                    static_cast<double>(stats.last_position),
                    static_cast<double>(stats.minimum_position),
                    static_cast<double>(stats.maximum_position),
                    static_cast<double>(
                        stats.maximum_position - stats.minimum_position),
                    stats.position_reversals,
                    static_cast<unsigned long long>(stats.packets),
                    static_cast<unsigned long long>(stats.samples),
                    static_cast<unsigned long long>(
                        stats.duplicate_samples),
                    feedback_age(now, stats.last_packet_at),
                    feedback_age(
                        now, stats.last_position_change_at));
            }
            std::fflush(stderr);
            factory_trajectory_finished = true;
        }
        return;
    }

    static bool centers_captured = false;
    static std::array<float, kJointCount> centers{};
    static double center_wait_started = -1.0;
    static double next_feedback_wait_log = 0.0;
    static double motion_started = -1.0;
    static bool announced = false;
    static bool finished_announced = false;
    if (!centers_captured) {
        const double now = monotonic_seconds();
        if (center_wait_started < 0.0) {
            center_wait_started = now;
        }
        std::uint32_t selected_bits = 0;
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (is_selected(index)) {
                selected_bits |= 1U << index;
            }
        }
        const std::uint32_t valid_bits =
            feedback_valid_mask.load(std::memory_order_acquire);
        const bool all_selected_feedback_ready =
            (valid_bits & selected_bits) == selected_bits;
        if (!all_selected_feedback_ready &&
            (limit_bounce || now - center_wait_started < 0.5)) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                make_passive(units[index]);
            }
            if (limit_bounce && now >= next_feedback_wait_log) {
                std::fprintf(
                    stderr,
                    "ISOLATOR_WAITING_FEEDBACK selected=0x%04x valid=0x%04x\n",
                    static_cast<unsigned int>(selected_bits),
                    static_cast<unsigned int>(valid_bits));
                std::fflush(stderr);
                next_feedback_wait_log = now + 1.0;
            }
            return;
        }
        for (std::size_t index = 0; index < kJointCount; ++index) {
            // Commands and feedback use different calibrated coordinate
            // conventions on CD1. Keep the proven vendor command center; the
            // independent feedback listener is used only for contact sensing.
            centers[index] = units[index].position;
        }
        centers_captured = true;
        std::fprintf(
            stderr,
            "ISOLATOR_ARMED legs_mask=%d joints_mask=%d "
            "primary=%d:%d center=%.6f feedback_mask=0x%04x "
            "other_joints=passive\n",
            selected_legs_mask(),
            selected_joints_mask(),
            primary_leg,
            primary_joint,
            static_cast<double>(centers[primary_index]),
            static_cast<unsigned int>(valid_bits));
        std::fflush(stderr);
    }

    std::array<JointUnit, kJointCount> vendor_units{};
    std::copy(units, units + kJointCount, vendor_units.begin());
    for (std::size_t index = 0; index < kJointCount; ++index) {
        make_passive(units[index]);
    }

    for (std::size_t index = 0; index < kJointCount; ++index) {
        if (!is_selected(index)) {
            continue;
        }
        units[index] = vendor_units[index];
        units[index].position = centers[index];
        units[index].velocity = 0.0F;
        units[index].torque = 0.0F;
        units[index].control = 4;
    }

    // Use the vendor's body-joint gain ramp as the readiness gate.  This lets
    // the original program complete its countdown and safe takeover first.
    if (reference_kp < 80) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (is_selected(index) && index % 4 == 3) {
                units[index].kp = 0;
                units[index].kd = 0;
            }
        }
        return;
    }

    const double now = monotonic_seconds();
    if (motion_started < 0.0) {
        motion_started = now;
    }
    const double ready_elapsed = now - motion_started;
    static double limit_scan_started = -1.0;
    static double next_limit_arm_log = 0.0;
    if (limit_bounce && ready_elapsed < limit_arm_delay) {
        if (now >= next_limit_arm_log) {
            std::fprintf(
                stderr,
                "LIMIT_SCAN_ARMING legs_mask=%d joints_mask=%d remaining=%.1f "
                "action=hold_vendor_center\n",
                selected_legs_mask(),
                selected_joints_mask(),
                limit_arm_delay - ready_elapsed);
            std::fflush(stderr);
            next_limit_arm_log = now + 1.0;
        }
        return;
    }
    if (limit_bounce && limit_scan_started < 0.0) {
        limit_scan_started = now;
    }
    const double elapsed = limit_bounce
        ? now - limit_scan_started
        : ready_elapsed;
    static std::array<LimitState, kJointCount> limit_states{};
    static bool limit_states_initialized = false;
    static std::array<J23LegRecoveryState, kLegCount> j23_recovery{};
    if (limit_bounce && !limit_states_initialized) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            const float factory_torque = kCd1FactoryTorques[index];
            limit_states[index].direction =
                factory_torque < 0.0F ? -1 : 1;
            limit_states[index].phase_started = now;
            limit_states[index].command_position = centers[index];
            limit_states[index].command_position_ready = true;
            limit_states[index].command_updated_at = now;
        }
        limit_states_initialized = true;
    }
    if (!announced) {
        std::fprintf(
            stderr,
            "ISOLATED_MOTION_BEGIN legs_mask=%d joints_mask=%d seconds=%.1f "
            "wheel_speed=%.3f position_amplitude=%.3f\n",
            selected_legs_mask(),
            selected_joints_mask(),
            test_seconds,
            wheel_speed,
            amplitude);
        std::fflush(stderr);
        announced = true;
    }

    // A default body-joint run is complete as soon as every selected J1~J3
    // has found both ends and returned to the midpoint.  Do not leave a
    // concurrently selected wheel spinning until an arbitrary wall-clock
    // timeout after the limit work is already finished.
    if (finished_announced) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        return;
    }

    if (elapsed >= test_seconds) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        if (!finished_announced) {
            std::fprintf(
                stderr,
                "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d elapsed=%.1f\n",
                selected_legs_mask(),
                selected_joints_mask(),
                elapsed);
            std::fflush(stderr);
            finished_announced = true;
        }
        return;
    }

    for (std::size_t index = 0; index < kJointCount; ++index) {
        if (!is_selected(index)) {
            continue;
        }
        const int joint = static_cast<int>(index % 4) + 1;
        JointUnit& selected = units[index];
        const JointUnit& vendor_selected = vendor_units[index];
        const std::size_t leg = index / 4;
        if (use_factory_j23 && j23_return_on_stall && joint != 4 &&
            joint != companion_hold_joint &&
            j23_recovery[leg].returning_to_center) {
            selected.position = centers[index];
            selected.velocity = 0.0F;
            selected.torque = 0.0F;
            const int recovery_kp = joint == 1 ? body_kp : joint23_kp;
            const int recovery_kd = joint == 1 ? body_kd : joint23_kd;
            selected.kp = std::max<std::int16_t>(
                vendor_selected.kp, static_cast<std::int16_t>(recovery_kp));
            selected.kd = std::max<std::int16_t>(
                vendor_selected.kd, static_cast<std::int16_t>(recovery_kd));
            selected.control = 4;
            continue;
        }
        if (joint == 4) {
            const double cycle = std::fmod(elapsed * frequency, 1.0);
            selected.position = centers[index];
            selected.velocity = static_cast<float>(
                !wheel_alternate || cycle < 0.5
                    ? wheel_speed
                    : -wheel_speed);
            selected.torque = 0.0F;
            selected.kp = 0;
            selected.kd = static_cast<std::int16_t>(wheel_kd);
            selected.control = 60;
        } else if (limit_bounce) {
            LimitState& state = limit_states[index];
            const double actual_velocity = static_cast<double>(
                feedback_velocities[index].load(std::memory_order_relaxed));
            const double actual_torque = static_cast<double>(
                feedback_torques[index].load(std::memory_order_relaxed));
            const double factory_torque =
                std::abs(static_cast<double>(kCd1FactoryTorques[index]));
            const double phase_elapsed = now - state.phase_started;
            const double commanded_speed = joint == 1
                ? std::min(limit_speed, joint1_limit_speed)
                : limit_speed;
            const double max_travel = joint == 1
                ? joint1_limit_max_travel
                : joint23_limit_max_travel;
            bool at_travel_cap = false;

            if (state.phase == LimitPhase::complete) {
                make_passive(selected);
            } else {
                if (!state.command_position_ready) {
                    state.command_position = centers[index];
                    state.command_position_ready = true;
                    state.command_updated_at = now;
                }
                const double command_step = commanded_speed *
                    std::clamp(now - state.command_updated_at, 0.0, 0.050);
                bool return_reached = false;
                double target_velocity = commanded_speed * state.direction;
                if (state.phase == LimitPhase::returning) {
                    const double remaining =
                        state.return_target - state.command_position;
                    if (std::abs(remaining) <= command_step) {
                        state.command_position = state.return_target;
                        return_reached = true;
                        target_velocity = 0.0;
                    } else {
                        state.command_position +=
                            std::copysign(command_step, remaining);
                        target_velocity =
                            std::copysign(commanded_speed, remaining);
                    }
                } else {
                    const double requested_position =
                        state.command_position + command_step * state.direction;
                    const double lower_limit = centers[index] - max_travel;
                    const double upper_limit = centers[index] + max_travel;
                    state.command_position = std::clamp(
                        requested_position, lower_limit, upper_limit);
                    at_travel_cap = state.command_position != requested_position;
                }
                state.command_updated_at = now;
                selected.position = static_cast<float>(state.command_position);
                selected.velocity = static_cast<float>(target_velocity);
                selected.torque = 0.0F;
                const int scan_kp = joint == 1 ? body_kp : joint23_kp;
                const int scan_kd = joint == 1 ? body_kd : joint23_kd;
                selected.kp = std::max<std::int16_t>(
                    vendor_selected.kp, static_cast<std::int16_t>(scan_kp));
                selected.kd = std::max<std::int16_t>(
                    vendor_selected.kd, static_cast<std::int16_t>(scan_kd));
                selected.control = 4;

                if (state.phase == LimitPhase::returning) {
                    const bool return_resistance =
                        std::abs(actual_torque) >=
                            factory_torque * limit_return_abort_torque_ratio &&
                        std::abs(actual_velocity) <=
                            std::max(limit_stall_velocity, commanded_speed * 0.50);
                    if (return_reached || return_resistance ||
                        phase_elapsed >= limit_return_seconds) {
                        make_passive(selected);
                        state.phase = LimitPhase::complete;
                        std::fprintf(
                            stderr,
                            "LIMIT_SCAN_COMPLETE leg=%zu joint=%d hits=%d "
                            "return_target=%.5f reason=%s action=passive\n",
                            index / 4 + 1,
                            joint,
                            state.limit_hits,
                            state.return_target,
                            return_reached ? "midpoint_reached"
                                : return_resistance ? "return_resistance"
                                : "return_timeout");
                        std::fflush(stderr);
                    }
                } else if (state.phase == LimitPhase::backoff) {
                    if (phase_elapsed >= limit_backoff_seconds) {
                        state.phase = LimitPhase::approach;
                        state.phase_started = now;
                        reset_limit_baseline(state);
                    }
                } else {
                    const double actual_position = static_cast<double>(
                        feedback_positions[index].load(std::memory_order_relaxed));
                    const double resistance = std::abs(actual_torque);
                    const double allowed_velocity = std::max(
                        limit_stall_velocity,
                        commanded_speed * limit_speed_drop_ratio);
                    double torque_jump = 0.0;
                    double torque_jump_threshold = std::max(
                        limit_torque_jump_floor,
                        factory_torque * limit_torque_jump_ratio);
                    const std::uint64_t feedback_generation =
                        feedback_generations[index].load(
                            std::memory_order_acquire);
                    if (feedback_generation !=
                        state.last_feedback_generation) {
                        state.last_feedback_generation = feedback_generation;
                        if (!state.resistance_baseline_ready) {
                            state.resistance_baseline = resistance;
                            state.resistance_baseline_ready = true;
                        }
                        torque_jump = resistance - state.resistance_baseline;
                        torque_jump_threshold = std::max(
                            torque_jump_threshold,
                            state.resistance_baseline *
                                limit_torque_jump_baseline_ratio);
                        const bool contact = torque_jump >= torque_jump_threshold &&
                            std::abs(actual_velocity) <= allowed_velocity;
                        state.contact_samples =
                            contact ? state.contact_samples + 1 : 0;
                        if (!contact) {
                            state.resistance_baseline += limit_baseline_alpha *
                                (resistance - state.resistance_baseline);
                        }
                    }
                    if (state.contact_samples >= limit_contact_frames) {
                        const int contact_index = state.limit_hits;
                        state.contact_targets[static_cast<std::size_t>(contact_index)] =
                            state.command_position;
                        ++state.limit_hits;
                        state.phase_started = now;
                        std::fprintf(
                            stderr,
                            "LIMIT_CONTACT leg=%zu joint=%d hit=%d "
                            "position=%.5f command_target=%.5f velocity=%.4f "
                            "command_speed=%.4f "
                            "resistance=%.4f baseline=%.4f jump=%.4f "
                            "jump_threshold=%.4f factory_torque=%.2f direction=%d "
                            "action=immediate_backoff\n",
                            index / 4 + 1,
                            joint,
                            state.limit_hits,
                            actual_position,
                            state.command_position,
                            actual_velocity,
                            commanded_speed,
                            resistance,
                            state.resistance_baseline,
                            torque_jump,
                            torque_jump_threshold,
                            factory_torque,
                            state.direction);
                        std::fflush(stderr);
                        if (state.limit_hits >= limit_max_hits) {
                            state.return_target = 0.5 * (
                                state.contact_targets[0] +
                                state.contact_targets[1]);
                            state.phase = LimitPhase::returning;
                            reset_limit_baseline(state);
                            std::fprintf(
                                stderr,
                                "LIMIT_SCAN_RETURN leg=%zu joint=%d hits=%d "
                                "contact_targets=(%.5f,%.5f) "
                                "return_target=%.5f action=midpoint\n",
                                index / 4 + 1,
                                joint,
                                state.limit_hits,
                                state.contact_targets[0],
                                state.contact_targets[1],
                                state.return_target);
                            std::fflush(stderr);
                        } else {
                            state.direction = -state.direction;
                            state.phase = LimitPhase::backoff;
                            reset_limit_baseline(state);
                            std::fprintf(
                                stderr,
                                "LIMIT_REBOUND leg=%zu joint=%d hits=%d "
                                "next_direction=%d\n",
                                index / 4 + 1,
                                joint,
                                state.limit_hits,
                                state.direction);
                            std::fflush(stderr);
                        }
                    } else if (at_travel_cap) {
                        state.direction = -state.direction;
                        state.phase = LimitPhase::backoff;
                        state.phase_started = now;
                        reset_limit_baseline(state);
                        std::fprintf(
                            stderr,
                            "LIMIT_SEARCH_REVERSE leg=%zu joint=%d "
                            "reason=software_travel_cap target=%.5f "
                            "next_direction=%d\n",
                            index / 4 + 1,
                            joint,
                            state.command_position,
                            state.direction);
                        std::fflush(stderr);
                    } else if (phase_elapsed >= limit_approach_seconds) {
                        state.direction = -state.direction;
                        state.phase = LimitPhase::backoff;
                        state.phase_started = now;
                        reset_limit_baseline(state);
                        std::fprintf(
                            stderr,
                            "LIMIT_SEARCH_REVERSE leg=%zu joint=%d "
                            "reason=no_contact next_direction=%d\n",
                            index / 4 + 1,
                            joint,
                            state.direction);
                        std::fflush(stderr);
                    }
                }
            }
        } else if (joint == 1) {
            const double phase =
                2.0 * kPi * frequency * elapsed +
                (start_reverse ? kPi : 0.0);
            const double shift_ramp = std::min(1.0, elapsed);
            const double direction = static_cast<double>(joint1_direction(index));
            if (j1_one_sided) {
                selected.position =
                    centers[index] +
                    static_cast<float>(center_shift * shift_ramp) +
                    static_cast<float>(
                        direction * 0.5 * amplitude *
                        (1.0 - std::cos(phase)));
                selected.velocity = static_cast<float>(
                    direction * kPi * frequency * amplitude * std::sin(phase));
            } else {
                selected.position =
                    centers[index] +
                    static_cast<float>(center_shift * shift_ramp) +
                    static_cast<float>(
                        direction * amplitude * std::sin(phase));
                selected.velocity = static_cast<float>(
                    direction * 2.0 * kPi * frequency * amplitude *
                    std::cos(phase));
            }
            selected.torque = 0.0F;
            selected.kp = std::max<std::int16_t>(
                vendor_selected.kp, static_cast<std::int16_t>(body_kp));
            selected.kd = std::max<std::int16_t>(
                vendor_selected.kd, static_cast<std::int16_t>(body_kd));
            selected.control = 4;
        } else {
            if (use_factory_j23) {
                static std::array<float, kJointCount> j23_companion_positions{};
                static std::array<bool, kJointCount> j23_companion_initialized{};
                if (joint == companion_hold_joint) {
                    if (!j23_companion_initialized[index]) {
                        j23_companion_positions[index] = vendor_selected.position;
                        j23_companion_initialized[index] = true;
                    }
                    selected.position = j23_companion_positions[index];
                    selected.velocity = 0.0F;
                    selected.torque = 0.0F;
                    selected.kp = std::max<std::int16_t>(
                        vendor_selected.kp, static_cast<std::int16_t>(joint23_kp));
                    selected.kd = std::max<std::int16_t>(
                        vendor_selected.kd, static_cast<std::int16_t>(joint23_kd));
                    selected.control = 4;
                    continue;
                }
                selected.position = vendor_selected.position;
                selected.velocity = vendor_selected.velocity;
                selected.torque = vendor_selected.torque;
                if (factory_j23_reverse) {
                    selected.position = -selected.position;
                    selected.velocity = -selected.velocity;
                    selected.torque = -selected.torque;
                }
                if (j23_return_on_stall && (joint == 2 || joint == 3)) {
                    J23JointWatch& watch = j23_recovery[leg].joints[
                        static_cast<std::size_t>(joint - 2)];
                    const std::uint64_t feedback_generation =
                        feedback_generations[index].load(std::memory_order_acquire);
                    if (feedback_generation != watch.last_feedback_generation) {
                        const float actual_position = feedback_positions[index].load(
                            std::memory_order_relaxed);
                        const double actual_velocity = std::abs(static_cast<double>(
                            feedback_velocities[index].load(std::memory_order_relaxed)));
                        const double command_change = watch.has_command
                            ? std::abs(static_cast<double>(
                                  vendor_selected.position - watch.last_command))
                            : 0.0;
                        const double feedback_change = watch.has_feedback
                            ? std::abs(static_cast<double>(
                                  actual_position - watch.last_feedback))
                            : std::numeric_limits<double>::infinity();
                        const bool command_is_moving =
                            command_change >= j23_command_delta ||
                            std::abs(static_cast<double>(vendor_selected.velocity)) >=
                                j23_stall_velocity;
                        const bool stalled = command_is_moving &&
                            feedback_change <= j23_feedback_delta &&
                            actual_velocity <= j23_stall_velocity;
                        watch.stalled_samples = stalled
                            ? watch.stalled_samples + 1
                            : 0;
                        watch.last_command = vendor_selected.position;
                        watch.last_feedback = actual_position;
                        watch.has_command = true;
                        watch.has_feedback = true;
                        watch.last_feedback_generation = feedback_generation;
                        if (!j23_recovery[leg].returning_to_center &&
                            watch.stalled_samples >= j23_stall_samples) {
                            j23_recovery[leg].returning_to_center = true;
                            j23_recovery[leg].trigger_joint = joint;
                            j23_recovery[leg].triggered_at = now;
                            std::fprintf(
                                stderr,
                                "J23_RECOVERY leg=%zu trigger_joint=%d "
                                "reason=stalled command_delta=%.5f "
                                "feedback_delta=%.5f velocity=%.5f "
                                "samples=%d action=return_center_hold\n",
                                leg + 1,
                                joint,
                                command_change,
                                feedback_change,
                                actual_velocity,
                                watch.stalled_samples);
                            std::fflush(stderr);
                        }
                    }
                }
            } else {
                const double phase =
                    2.0 * kPi * frequency * elapsed +
                    (start_reverse ? kPi : 0.0);
                const double shift_ramp = std::min(1.0, elapsed);
                selected.position =
                    centers[index] +
                    static_cast<float>(center_shift * shift_ramp) +
                    static_cast<float>(amplitude * std::sin(phase));
                selected.velocity = static_cast<float>(
                    2.0 * kPi * frequency * amplitude * std::cos(phase));
            }
            selected.torque = 0.0F;
            selected.kp = std::max<std::int16_t>(
                vendor_selected.kp, static_cast<std::int16_t>(joint23_kp));
            selected.kd = std::max<std::int16_t>(
                vendor_selected.kd, static_cast<std::int16_t>(joint23_kd));
            selected.control = 4;
        }
    }

    if (limit_bounce) {
        bool has_body_joint = false;
        bool all_body_limits_complete = true;
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (!is_selected(index) || index % 4 == 3) {
                continue;
            }
            has_body_joint = true;
            if (limit_states[index].phase != LimitPhase::complete) {
                all_body_limits_complete = false;
                break;
            }
        }
        if (has_body_joint && all_body_limits_complete) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                make_passive(units[index]);
            }
            std::fprintf(
                stderr,
                "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
                "reason=all_body_limits_complete\n",
                selected_legs_mask(),
                selected_joints_mask());
            std::fflush(stderr);
            finished_announced = true;
            return;
        }
    }

    static double next_feedback_log = 0.0;
    if ((feedback_valid_mask.load(std::memory_order_acquire) &
         (1U << primary_index)) != 0 &&
        now >= next_feedback_log) {
        std::fprintf(
            stderr,
            "ISOLATOR_FEEDBACK leg=%d joint=%d elapsed=%.3f "
            "target=%.6f actual=%.6f velocity=%.6f torque=%.6f "
            "kp=%d kd=%d\n",
            primary_leg,
            primary_joint,
            elapsed,
            static_cast<double>(units[primary_index].position),
            static_cast<double>(
                feedback_positions[primary_index].load(
                    std::memory_order_relaxed)),
            static_cast<double>(
                feedback_velocities[primary_index].load(
                    std::memory_order_relaxed)),
            static_cast<double>(
                feedback_torques[primary_index].load(
                    std::memory_order_relaxed)),
            static_cast<int>(units[primary_index].kp),
            static_cast<int>(units[primary_index].kd));
        std::fflush(stderr);
        next_feedback_log = now + 0.25;
    }
}

}  // namespace

extern "C" ssize_t sendto(
    int socket,
    const void* buffer,
    std::size_t length,
    int flags,
    const sockaddr* destination,
    socklen_t destination_length) {
    SendTo function = real_sendto();
    if (function == nullptr) {
        return -1;
    }
    static const bool dry_run =
        env_integer("CD1_DRY_RUN", 0, 0, 1) != 0;
    const auto* original = static_cast<const std::uint8_t*>(buffer);
    if (!is_joint_command(original, length)) {
        if (dry_run) {
            static std::uint64_t suppressed_non_joint_frames = 0;
            ++suppressed_non_joint_frames;
            if (suppressed_non_joint_frames == 1) {
                std::fprintf(
                    stderr,
                    "ISOLATOR_DRY_RUN active: suppressing outbound frames; "
                    "first_unrecognized_size=%zu\\n",
                    length);
                std::fflush(stderr);
            }
            return static_cast<ssize_t>(length);
        }
        return function(
            socket, buffer, length, flags, destination, destination_length);
    }

    std::array<std::uint8_t, kFrameSize> rewritten{};
    std::memcpy(rewritten.data(), original, length);
    {
        std::lock_guard<std::mutex> lock(rewrite_mutex);
        rewrite_active_frame(rewritten.data());
    }
    write_u16(
        rewritten.data() + 22,
        byte_sum(rewritten.data() + kUnitOffset, kUnitSize * kJointCount));
    if (dry_run) {
        return static_cast<ssize_t>(length);
    }
    return function(
        socket,
        rewritten.data(),
        length,
        flags,
        destination,
        destination_length);
}

extern "C" ssize_t recvfrom(
    int socket,
    void* buffer,
    std::size_t length,
    int flags,
    sockaddr* source,
    socklen_t* source_length) {
    RecvFrom function = real_recvfrom();
    if (function == nullptr) {
        return -1;
    }
    const ssize_t received =
        function(socket, buffer, length, flags, source, source_length);
    if (received > 0 &&
        static_cast<std::size_t>(received) <= length) {
        inspect_feedback(
            static_cast<const std::uint8_t*>(buffer),
            static_cast<std::size_t>(received));
    }
    return received;
}

// LD_PRELOAD filter for the vendor swing_leg_run program.
//
// It keeps the vendor program's proven ECAN initialization/ownership path, but
// rewrites each active joint-command packet so only the requested motor slots
// are enabled. Joints 1..3 use the post-homing CD1 position-loop profile from
// /opt/robot/bin/pid_config.ini. Joint 4 is always treated as a wheel; the
// reference fatigue path advances a feedback-clamped position target at the
// operator's bounded speed and proves zero speed before every reversal.

#include <dlfcn.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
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
constexpr std::size_t kSharedFeedbackFrameCapacity = 2048;
constexpr const char* kSharedFeedbackPath =
    "/dev/shm/cd1_joint_feedback_v1";
constexpr const char* kExclusiveReadyPath =
    "/tmp/cd1_factory_isolator.ready";
constexpr const char* kExclusiveGoPath =
    "/tmp/cd1_factory_isolator.go";
constexpr const char* kHoldReferencePath =
    "/dev/shm/cd1_motion_master_command_v1";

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

struct alignas(8) SharedFeedbackFrame {
    std::uint64_t sequence;
    std::uint64_t monotonic_nanoseconds;
    std::uint32_t size;
    std::uint32_t reserved;
    std::array<std::uint8_t, kSharedFeedbackFrameCapacity> frame;
};

using SendTo = ssize_t (*)(
    int, const void*, std::size_t, int, const sockaddr*, socklen_t);
using RecvFrom = ssize_t (*)(
    int, void*, std::size_t, int, sockaddr*, socklen_t*);

std::atomic<std::uint32_t> feedback_valid_mask{0};
std::array<std::atomic<float>, kJointCount> feedback_positions{};
std::array<std::atomic<float>, kJointCount> feedback_velocities{};
std::array<std::atomic<float>, kJointCount> feedback_torques{};
std::array<std::atomic<std::uint64_t>, kJointCount> feedback_generations{};
std::array<std::atomic<double>, kJointCount> feedback_last_joint_at{};
std::atomic<bool> feedback_listener_ready{false};
// A normal reference completion is raised only after sendto() has delivered
// one final all-passive frame.  Keeping the request outside rewrite_active_frame
// avoids terminating the vendor process before that frame reaches ECAN.
std::atomic<bool> normal_completion_pending{false};
// Safety failures use a separate process-wide latch.  rewrite_active_frame()
// records the detailed reason and makes the current command passive, while
// sendto() first delivers that passive frame and only then raises SIGINT.
// Should the vendor catch SIGINT, every later command remains passive for the
// rest of this exact process lifetime.
std::atomic<bool> reference_safety_interrupt_latched{false};
std::atomic<bool> reference_safety_interrupt_pending{false};
std::once_flag feedback_listener_once;
std::mutex feedback_mutex;
std::mutex rewrite_mutex;
constexpr std::array<std::uint16_t, 3> kInitializationControls{1U, 17U, 2U};
std::array<std::array<std::uint8_t, kFrameSize>, 3>
    cached_initialization_frames{};
std::array<bool, 3> cached_initialization_valid{};
bool exclusive_initialization_replayed{false};
std::array<std::uint8_t, kMinimumFeedbackFrameSize> last_feedback_frame{};
bool last_feedback_frame_valid{false};
std::uint64_t duplicate_feedback_frames{0};

void request_reference_safety_interrupt() {
    reference_safety_interrupt_latched.store(true, std::memory_order_release);
    reference_safety_interrupt_pending.store(true, std::memory_order_release);
}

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
    double command_speed{0.0};
    double contact_position{0.0};
    double backoff_target{0.0};
    double backoff_wait_seconds{0.0};
    bool backoff_target_ready{false};
    bool backoff_requires_confirmation{false};
    bool backoff_is_limit_contact{false};
    std::array<double, 2> contact_actual_positions{};
    std::array<double, 2> contact_command_positions{};
    std::array<bool, 2> contact_side_valid{};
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

enum class TorqueGuardPhase {
    monitoring,
    backoff,
    released,
};

struct TorqueGuardState {
    TorqueGuardPhase phase{TorqueGuardPhase::monitoring};
    std::size_t trigger_index{0};
    double trigger_torque{0.0};
    double triggered_at{-1.0};
    std::array<std::uint64_t, kJointCount> last_feedback_generation{};
    std::array<int, kJointCount> soft_samples{};
    std::array<float, kJointCount> last_command_position{};
    std::array<float, kJointCount> last_command_velocity{};
    std::array<int, kJointCount> last_motion_direction{};
    std::array<bool, kJointCount> command_ready{};
    std::array<float, kJointCount> backoff_start_position{};
    std::array<int, kJointCount> backoff_direction{};
    bool calibrated_safe_boundary{false};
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

int env_integer_strict(
    const char* name, int fallback, int minimum, int maximum) {
    const char* text = std::getenv(name);
    if (text == nullptr || *text == '\0') {
        return fallback;
    }
    char* end = nullptr;
    errno = 0;
    const long value = std::strtol(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' || value < minimum ||
        value > maximum) {
        return fallback;
    }
    return static_cast<int>(value);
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
            return env_integer_strict("CD1_LEGS_MASK", 0, 1, 15);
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
            return env_integer_strict("CD1_JOINTS_MASK", 0, 1, 15);
        }
        const int joint = env_integer("CD1_ISOLATE_JOINT", 1, 1, 4);
        return 1 << (joint - 1);
    }();
    return value;
}

int reference_runtime_mode() {
    static const int value = [] {
        const char* text = std::getenv("CD1_REFERENCE_RUNTIME");
        if (text == nullptr || *text == '\0') {
            return 0;  // legacy invocations predate the reference contract
        }
        return env_integer_strict("CD1_REFERENCE_RUNTIME", -1, 0, 1);
    }();
    return value;
}

bool reference_runtime_requested() {
    return reference_runtime_mode() == 1;
}

int fixture_mode() {
    static const int value =
        env_integer_strict("CD1_FIXTURE_MODE", 0, 0, 3);
    return value;
}

bool fixture_environment_authorized() {
    const int reference_mode = reference_runtime_mode();
    if (reference_mode == 0) {
        return true;
    }
    if (reference_mode != 1) {
        return false;
    }
    if (env_integer_strict("CD1_FIXTURE_ACKNOWLEDGED", 0, 0, 1) != 1) {
        return false;
    }
    const bool has_body = (selected_joints_mask() & 0x7) != 0;
    const bool has_wheel = (selected_joints_mask() & 0x8) != 0;
    switch (fixture_mode()) {
        case 1:  // body_joint_fixture
            return has_body && !has_wheel;
        case 2:  // wheel_fixture
            return has_wheel && !has_body;
        case 3:  // full_clearance_fixture
            return has_body || has_wheel;
        default:
            return false;
    }
}

bool is_selected(std::size_t index) {
    const int leg = static_cast<int>(index / 4);
    const int joint = static_cast<int>(index % 4);
    return (selected_legs_mask() & (1 << leg)) != 0 &&
           (selected_joints_mask() & (1 << joint)) != 0;
}

int joint1_direction(std::size_t index) {
    // The 2026-07-30 leg-3 combination repeatedly reached the negative-side
    // mechanical stop.  Leg 3 must start in the positive direction; the
    // torque guard below remains responsible for reversing at either stop.
    static constexpr int kDirectionByLeg[kLegCount] = {-1, 1, 1, -1};
    const std::size_t leg = index / 4;
    return kDirectionByLeg[leg];
}

std::size_t primary_selected_index() {
    const int requested_joint =
        env_integer("CD1_TARGET_JOINT", 0, 0, 4);
    if (requested_joint != 0) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (is_selected(index) &&
                static_cast<int>(index % 4) + 1 == requested_joint) {
                return index;
            }
        }
    }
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

bool secure_root_marker_fd(int descriptor) {
    struct stat metadata {};
    return descriptor >= 0 && ::fstat(descriptor, &metadata) == 0 &&
           S_ISREG(metadata.st_mode) && metadata.st_uid == 0 &&
           metadata.st_gid == 0 &&
           (metadata.st_mode & 0777) == 0600 && metadata.st_nlink == 1 &&
           metadata.st_size <= 128;
}

bool exclusive_control_gate_open() {
    static const bool required =
        env_integer("CD1_REQUIRE_EXCLUSIVE_GATE", 0, 0, 1) != 0;
    static std::mutex state_mutex;
    static int state = 0;  // 0=unannounced, 1=open, -1=failed
    if (!required) {
        return true;
    }
    // sendto() may be reached concurrently by vendor worker threads.  Only
    // one of them may create/wait on the one-shot ready/go marker pair; every
    // other caller observes the same terminal gate result.
    std::lock_guard<std::mutex> state_lock(state_mutex);
    if (state != 0) {
        return state > 0;
    }

    const int marker = ::open(
        kExclusiveReadyPath,
        O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC,
        0600);
    if (marker < 0) {
        std::fprintf(
            stderr,
            "EXCLUSIVE_GATE_FAILED stage=ready_marker errno=%d\n",
            errno);
        std::fflush(stderr);
        state = -1;
        return false;
    }
    const char payload[] = "first_active_frame_blocked\n";
    const ssize_t written = ::write(marker, payload, sizeof(payload) - 1);
    const bool marker_secure = secure_root_marker_fd(marker);
    ::close(marker);
    if (written != static_cast<ssize_t>(sizeof(payload) - 1) ||
        !marker_secure) {
        ::unlink(kExclusiveReadyPath);
        std::fprintf(
            stderr,
            "EXCLUSIVE_GATE_FAILED stage=ready_write_or_metadata errno=%d\n",
            errno);
        std::fflush(stderr);
        state = -1;
        return false;
    }

    std::fprintf(
        stderr,
        "EXCLUSIVE_GATE_WAITING first_active_frame=blocked\n");
    std::fflush(stderr);
    const double deadline = monotonic_seconds() + 12.0;
    while (monotonic_seconds() < deadline) {
        const int gate = ::open(
            kExclusiveGoPath,
            O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
        if (gate >= 0) {
            const bool gate_secure = secure_root_marker_fd(gate);
            ::close(gate);
            if (!gate_secure) {
                std::fprintf(
                    stderr,
                    "EXCLUSIVE_GATE_FAILED stage=go_marker_metadata\n");
                std::fflush(stderr);
                state = -1;
                return false;
            }
            std::fprintf(
                stderr,
                "EXCLUSIVE_GATE_OPEN first_active_frame=released\n");
            std::fflush(stderr);
            state = 1;
            return true;
        }
        if (errno != ENOENT) {
            std::fprintf(
                stderr,
                "EXCLUSIVE_GATE_FAILED stage=go_marker_open errno=%d\n",
                errno);
            std::fflush(stderr);
            state = -1;
            return false;
        }
        ::usleep(10000);
    }
    std::fprintf(
        stderr,
        "EXCLUSIVE_GATE_FAILED stage=exclusive_timeout "
        "first_active_frame=passive\n");
    std::fflush(stderr);
    state = -1;
    return false;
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

bool feedback_bits_fresh(
    std::uint32_t required_bits,
    double now,
    double stale_seconds) {
    if (required_bits == 0U) {
        return false;
    }
    for (std::size_t index = 0; index < kJointCount; ++index) {
        if ((required_bits & (1U << index)) == 0U) {
            continue;
        }
        const double timestamp = feedback_last_joint_at[index].load(
            std::memory_order_acquire);
        if (timestamp <= 0.0 || now < timestamp ||
            now - timestamp > stale_seconds) {
            return false;
        }
    }
    return true;
}

double oldest_feedback_at(std::uint32_t required_bits) {
    double oldest = -1.0;
    for (std::size_t index = 0; index < kJointCount; ++index) {
        if ((required_bits & (1U << index)) == 0U) {
            continue;
        }
        const double timestamp = feedback_last_joint_at[index].load(
            std::memory_order_acquire);
        if (timestamp <= 0.0) {
            return -1.0;
        }
        oldest = oldest < 0.0 ? timestamp : std::min(oldest, timestamp);
    }
    return oldest;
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
    return frame != nullptr && size == kFrameSize &&
           frame[12] == 0x44 && frame[13] == 0x52 &&
           frame[14] == 0x44 && frame[15] == 0x52 &&
           frame[18] == 0x12 && frame[19] == 0x89 &&
           frame[20] == 0x80 && frame[21] == 0x01;
}

bool joint_command_checksum_valid(const std::uint8_t* frame) {
    return frame != nullptr &&
           read_u16(frame + 22) ==
               byte_sum(frame + kUnitOffset, kUnitSize * kJointCount);
}

bool load_hold_reference(
    std::array<JointUnit, kJointCount>& reference) {
    const int descriptor =
        ::open(kHoldReferencePath, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (descriptor < 0) {
        return false;
    }
    struct stat status {};
    std::array<std::uint8_t, kFrameSize> frame{};
    std::size_t offset = 0;
    const bool metadata_valid = ::fstat(descriptor, &status) == 0;
    timespec realtime {};
    const bool clock_valid = ::clock_gettime(CLOCK_REALTIME, &realtime) == 0;
    const double snapshot_age = metadata_valid && clock_valid
        ? static_cast<double>(realtime.tv_sec - status.st_mtim.tv_sec) +
              static_cast<double>(realtime.tv_nsec - status.st_mtim.tv_nsec) /
                  1.0e9
        : std::numeric_limits<double>::infinity();
    bool valid = metadata_valid && clock_valid &&
        S_ISREG(status.st_mode) &&
        status.st_size == static_cast<off_t>(frame.size()) &&
        status.st_uid == 0 && status.st_gid == 0 &&
        (status.st_mode & 0777) == 0600 && status.st_nlink == 1 &&
        snapshot_age >= -0.25 && snapshot_age <= 5.0;
    while (valid && offset < frame.size()) {
        const ssize_t received =
            ::read(descriptor, frame.data() + offset, frame.size() - offset);
        if (received <= 0) {
            valid = false;
            break;
        }
        offset += static_cast<std::size_t>(received);
    }
    ::close(descriptor);
    if (!valid || offset != frame.size() ||
        !is_joint_command(frame.data(), frame.size()) ||
        read_u16(frame.data() + 22) !=
            byte_sum(frame.data() + kUnitOffset, kUnitSize * kJointCount)) {
        return false;
    }
    std::memcpy(
        reference.data(),
        frame.data() + kUnitOffset,
        sizeof(reference));
    for (std::size_t index = 0; index < kJointCount; ++index) {
        JointUnit& unit = reference[index];
        if (unit.marker != 0x79 || !std::isfinite(unit.position) ||
            !std::isfinite(unit.velocity) || !std::isfinite(unit.torque) ||
            std::abs(static_cast<double>(unit.position)) > 20.0 ||
            std::abs(static_cast<double>(unit.velocity)) > 0.001 ||
            unit.kp < 0 || unit.kp > 1000 || unit.kd < 0 || unit.kd > 100 ||
            (unit.control != 4U &&
             !(unit.control == 60U && index % 4U == 3U))) {
            return false;
        }
        // The snapshot supplies only the current command-coordinate center
        // and already-vetted gains/control mode.  Never replay velocity or
        // feed-forward torque from a frame captured before takeover.
        unit.velocity = 0.0F;
        unit.torque = 0.0F;
    }
    return true;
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
    const bool duplicate_frame =
        last_feedback_frame_valid &&
        std::equal(
            frame,
            frame + kMinimumFeedbackFrameSize,
            last_feedback_frame.begin());
    if (duplicate_frame) {
        ++duplicate_feedback_frames;
    } else {
        std::copy(
            frame,
            frame + kMinimumFeedbackFrameSize,
            last_feedback_frame.begin());
        last_feedback_frame_valid = true;
        if (factory_feedback_state.active) {
            ++factory_feedback_state.fresh_frames;
        }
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
        // An identical replay is not a fresh safety sample.  Treating it as
        // new would let a frozen shared listener keep torque/contact counters
        // and the feedback-age gate alive indefinitely.  The first valid
        // frame is always non-duplicate; later exact replays retain the last
        // values for diagnostics but do not advance generation or freshness.
        if (!duplicate_frame) {
            feedback_generations[index].fetch_add(
                1, std::memory_order_release);
            feedback_last_joint_at[index].store(
                now, std::memory_order_release);
        }
        valid_bits |= 1U << index;
        if (!duplicate_frame &&
            factory_feedback_state.active && is_selected(index)) {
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
    RecvFrom receive = real_recvfrom();
    if (receive == nullptr) {
        std::fprintf(
            stderr,
            "ISOLATOR_FEEDBACK_LISTENER_ERROR stage=resolve_recvfrom\n");
        std::fflush(stderr);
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
    std::array<std::uint8_t, ETH_ALEN> source_mac{};
    std::memcpy(
        source_mac.data(), request.ifr_hwaddr.sa_data, source_mac.size());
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
    std::fprintf(
        stderr,
        "ISOLATOR_FEEDBACK_LISTENER_READY interface=eth1 index=%d "
        "mode=unbound_vendor_flags\n",
        interface_index);
    std::fflush(stderr);

    std::array<std::uint8_t, 2048> buffer{};
    double next_receive_error_log = 0.0;
    bool feedback_stream_announced = false;
    while (true) {
        pollfd event{descriptor, POLLIN, 0};
        const int ready = ::poll(&event, 1, 50);
        if (ready <= 0 || (event.revents & POLLIN) == 0) {
            continue;
        }
        sockaddr_ll address{};
        address.sll_family = AF_PACKET;
        address.sll_ifindex = interface_index;
        std::memcpy(
            address.sll_addr, source_mac.data(), source_mac.size());
        socklen_t address_size = sizeof(address);
        constexpr int kVendorReceiveFlags =
            static_cast<int>(0x80000000U);
        const ssize_t received = receive(
            descriptor,
            buffer.data(),
            buffer.size(),
            kVendorReceiveFlags,
            reinterpret_cast<sockaddr*>(&address),
            &address_size);
        if (received < 0) {
            const int receive_errno = errno;
            const double now = monotonic_seconds();
            if (receive_errno != EAGAIN && receive_errno != EWOULDBLOCK &&
                now >= next_receive_error_log) {
                std::fprintf(
                    stderr,
                    "ISOLATOR_FEEDBACK_LISTENER_ERROR stage=recvfrom errno=%d\n",
                    receive_errno);
                std::fflush(stderr);
                next_receive_error_log = now + 1.0;
            }
            continue;
        }
        if (received == 0 ||
            static_cast<std::size_t>(received) > buffer.size()) {
            continue;
        }
        inspect_feedback(buffer.data(), static_cast<std::size_t>(received));
        if (!feedback_stream_announced &&
            feedback_valid_mask.load(std::memory_order_acquire) != 0) {
            std::fprintf(
                stderr,
                "ISOLATOR_FEEDBACK_STREAM_ACTIVE valid=0x%04x\n",
                static_cast<unsigned int>(
                    feedback_valid_mask.load(std::memory_order_acquire)));
            std::fflush(stderr);
            feedback_stream_announced = true;
        }
    }
}

void shared_feedback_listener() {
    double next_open_error_log = 0.0;
    while (true) {
        const int descriptor =
            ::open(
                kSharedFeedbackPath,
                O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
        if (descriptor < 0) {
            const double now = monotonic_seconds();
            if (now >= next_open_error_log) {
                std::fprintf(
                    stderr,
                    "ISOLATOR_FEEDBACK_SHARED_WAIT path=%s errno=%d\n",
                    kSharedFeedbackPath,
                    errno);
                std::fflush(stderr);
                next_open_error_log = now + 5.0;
            }
            timespec pause{0, 100000000L};
            ::nanosleep(&pause, nullptr);
            continue;
        }
        struct stat metadata {};
        const int metadata_result = ::fstat(descriptor, &metadata);
        const int metadata_errno = metadata_result == 0 ? 0 : errno;
        const bool metadata_valid =
            metadata_result == 0 &&
            S_ISREG(metadata.st_mode) && metadata.st_uid == 0 &&
            metadata.st_gid == 0 &&
            (metadata.st_mode & 0777) == 0600 && metadata.st_nlink == 1 &&
            metadata.st_size ==
                static_cast<off_t>(sizeof(SharedFeedbackFrame));
        if (!metadata_valid) {
            ::close(descriptor);
            const double now = monotonic_seconds();
            if (now >= next_open_error_log) {
                std::fprintf(
                    stderr,
                    "ISOLATOR_FEEDBACK_SHARED_WAIT path=%s "
                    "reason=metadata errno=%d\n",
                    kSharedFeedbackPath,
                    metadata_errno);
                std::fflush(stderr);
                next_open_error_log = now + 5.0;
            }
            timespec pause{0, 100000000L};
            ::nanosleep(&pause, nullptr);
            continue;
        }
        void* mapping = ::mmap(
            nullptr,
            sizeof(SharedFeedbackFrame),
            PROT_READ,
            MAP_SHARED,
            descriptor,
            0);
        if (mapping == MAP_FAILED) {
            const int map_errno = errno;
            ::close(descriptor);
            std::fprintf(
                stderr,
                "ISOLATOR_FEEDBACK_SHARED_ERROR stage=mmap errno=%d\n",
                map_errno);
            std::fflush(stderr);
            timespec pause{0, 100000000L};
            ::nanosleep(&pause, nullptr);
            continue;
        }

        const auto* shared =
            static_cast<const SharedFeedbackFrame*>(mapping);
        feedback_listener_ready.store(true, std::memory_order_release);
        std::fprintf(
            stderr,
            "ISOLATOR_FEEDBACK_SHARED_READY path=%s\n",
            kSharedFeedbackPath);
        std::fflush(stderr);
        std::uint64_t last_sequence = 0;
        bool feedback_stream_announced = false;
        std::array<std::uint8_t, kSharedFeedbackFrameCapacity> buffer{};
        while (true) {
            const std::uint64_t sequence_before =
                __atomic_load_n(&shared->sequence, __ATOMIC_ACQUIRE);
            if (sequence_before == 0U ||
                (sequence_before & 1U) != 0U ||
                sequence_before == last_sequence) {
                timespec pause{0, 20000000L};
                ::nanosleep(&pause, nullptr);
                continue;
            }
            const std::uint64_t published_at =
                shared->monotonic_nanoseconds;
            const std::uint32_t size = shared->size;
            if (size == 0U || size > buffer.size()) {
                last_sequence = sequence_before;
                continue;
            }
            std::memcpy(buffer.data(), shared->frame.data(), size);
            const std::uint64_t sequence_after =
                __atomic_load_n(&shared->sequence, __ATOMIC_ACQUIRE);
            if (sequence_before != sequence_after ||
                (sequence_after & 1U) != 0U) {
                continue;
            }
            last_sequence = sequence_after;
            const std::uint64_t now_nanoseconds = static_cast<std::uint64_t>(
                monotonic_seconds() * 1000000000.0);
            if (published_at == 0U ||
                now_nanoseconds < published_at ||
                now_nanoseconds - published_at > 500000000ULL) {
                continue;
            }
            inspect_feedback(buffer.data(), static_cast<std::size_t>(size));
            if (!feedback_stream_announced &&
                feedback_valid_mask.load(std::memory_order_acquire) != 0) {
                std::fprintf(
                    stderr,
                    "ISOLATOR_FEEDBACK_SHARED_ACTIVE valid=0x%04x\n",
                    static_cast<unsigned int>(
                        feedback_valid_mask.load(
                            std::memory_order_acquire)));
                std::fflush(stderr);
                feedback_stream_announced = true;
            }
        }
    }
}

void start_feedback_listener() {
    std::call_once(feedback_listener_once, [] {
        std::thread(shared_feedback_listener).detach();
        if (env_integer(
                "CD1_RAW_FEEDBACK_FALLBACK", 0, 0, 1) != 0) {
            std::thread(feedback_listener).detach();
        }
    });
}

void make_passive(JointUnit& unit) {
    unit.velocity = 0.0F;
    unit.torque = 0.0F;
    unit.kp = 0;
    unit.kd = 0;
    unit.control = 1;
}

bool frame_has_active_control(const std::uint8_t* frame) {
    const auto* units =
        reinterpret_cast<const JointUnit*>(frame + kUnitOffset);
    for (std::size_t index = 0; index < kJointCount; ++index) {
        if (units[index].control == 4 || units[index].control == 60) {
            return true;
        }
    }
    return false;
}

void cache_initialization_frame(const std::uint8_t* frame) {
    const auto* units =
        reinterpret_cast<const JointUnit*>(frame + kUnitOffset);
    const std::uint16_t control = units[0].control;
    for (std::size_t index = 1; index < kJointCount; ++index) {
        if (units[index].control != control) {
            return;
        }
    }
    const auto found = std::find(
        kInitializationControls.begin(),
        kInitializationControls.end(),
        control);
    if (found == kInitializationControls.end()) {
        return;
    }
    const std::size_t slot = static_cast<std::size_t>(
        found - kInitializationControls.begin());
    if (cached_initialization_valid[slot]) {
        return;
    }
    std::memcpy(
        cached_initialization_frames[slot].data(),
        frame,
        kFrameSize);
    cached_initialization_valid[slot] = true;
    std::fprintf(
        stderr,
        "EXCLUSIVE_HANDSHAKE_CACHED control=%u slot=%zu\n",
        static_cast<unsigned int>(control),
        slot + 1);
    std::fflush(stderr);
}

void rewrite_active_frame(std::uint8_t* frame) {
    static const std::size_t primary_index = primary_selected_index();
    static const int primary_leg = static_cast<int>(primary_index / 4) + 1;
    static const int primary_joint = static_cast<int>(primary_index % 4) + 1;
    static std::array<JointUnit, kJointCount> hold_command_reference{};
    static bool hold_command_reference_loaded = false;
    static const double test_seconds =
        env_number("CD1_TEST_SECONDS", 60.0, 2.0, 21600.0);
    static const double wheel_speed =
        env_number("CD1_WHEEL_SPEED", 1.0, 0.01, 3.0);
    static const double body_torque_ff =
        env_number("CD1_BODY_TORQUE_FF", 0.0, 0.0, 30.0);
    static const bool preserve_unselected_control_codes =
        env_integer("CD1_PRESERVE_UNSELECTED_CONTROL_CODES", 0, 0, 1) != 0;
    static const bool hold_unselected_joints =
        env_integer("CD1_HOLD_UNSELECTED_JOINTS", 0, 0, 1) != 0;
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
    static const bool bypass_vendor_gain_gate =
        env_integer("CD1_BYPASS_VENDOR_GAIN_GATE", 0, 0, 1) != 0;
    static const bool use_factory_trajectory =
        env_integer("CD1_USE_FACTORY_TRAJECTORY", 0, 0, 1) != 0;
    static const bool use_vendor_home_sequence =
        env_integer("CD1_USE_VENDOR_HOME_SEQUENCE", 0, 0, 1) != 0;
    static const bool vendor_home_reverse =
        env_integer("CD1_VENDOR_HOME_REVERSE", 0, 0, 1) != 0;
    static const int companion_hold_joint =
        env_integer("CD1_HOLD_COMPANION_JOINT", 0, 0, 4);
    static const bool hold_selected_leg_companions =
        env_integer("CD1_HOLD_SELECTED_LEG_COMPANIONS", 0, 0, 1) != 0;
    static const bool use_factory_j23 =
        env_integer("CD1_USE_FACTORY_J23", 0, 0, 1) != 0;
    static const bool factory_j23_reverse =
        env_integer("CD1_FACTORY_J23_REVERSE", 0, 0, 1) != 0;
    static const double limit_speed =
        env_number("CD1_LIMIT_SPEED", 0.55, 0.01, 1.0);
    static const double limit_acceleration =
        env_number("CD1_LIMIT_ACCELERATION", 0.02, 0.001, 0.20);
    static const double joint1_limit_speed =
        env_number("CD1_J1_LIMIT_SPEED", 0.30, 0.01, 0.70);
    static const double joint1_limit_max_travel =
        env_number("CD1_J1_LIMIT_MAX_TRAVEL", 0.70, 0.005, 1.50);
    static const double joint23_limit_max_travel =
        env_number("CD1_J23_LIMIT_MAX_TRAVEL", 1.20, 0.005, 1.50);
    static const double limit_stall_velocity =
        env_number("CD1_LIMIT_STALL_VELOCITY", 0.06, 0.001, 0.10);
    static const double limit_backoff_seconds =
        env_number("CD1_LIMIT_BACKOFF_SECONDS", 0.80, 0.20, 600.0);
    static const double limit_backoff_distance =
        env_number(
            "CD1_LIMIT_BACKOFF_DISTANCE",
            std::clamp(limit_speed * limit_backoff_seconds, 0.002, 0.20),
            0.002,
            0.20);
    static const double limit_approach_seconds =
        env_number("CD1_LIMIT_APPROACH_SECONDS", 12.0, 2.0, 21600.0);
    static const int limit_contact_frames =
        env_integer("CD1_LIMIT_CONTACT_FRAMES", 3, 2, 60);
    static const int limit_max_hits =
        env_integer("CD1_LIMIT_MAX_HITS", 2, 2, 200000);
    static const double limit_torque_confirm_nm =
        env_number("CD1_LIMIT_TORQUE_CONFIRM_NM", 0.05, 0.05, 30.0);
    static const double limit_torque_rise_nm =
        env_number("CD1_LIMIT_TORQUE_RISE_NM", 0.20, 0.02, 10.0);
    static const double limit_tracking_error =
        env_number("CD1_LIMIT_TRACKING_ERROR", 0.01, 0.001, 0.30);
    static const double limit_arm_delay =
        env_number("CD1_LIMIT_ARM_DELAY", 15.0, 0.0, 30.0);
    static const double limit_return_seconds =
        env_number("CD1_LIMIT_RETURN_SECONDS", 12.0, 0.20, 21600.0);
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
    static const bool use_feedback_center =
        env_integer("CD1_USE_FEEDBACK_CENTER", 0, 0, 1) != 0;
    static const double frequency =
        env_number("CD1_POSITION_FREQUENCY", 0.15, 0.005, 0.50);
    static const double trajectory_blend_seconds =
        env_number("CD1_TRAJECTORY_BLEND_SECONDS", 2.0, 0.0, 10.0);
    static const double factory_j23_range_scale =
        env_number("CD1_FACTORY_J23_RANGE_SCALE", 1.0, 0.05, 1.0);
    static const bool torque_guard_enabled =
        env_integer("CD1_TORQUE_GUARD", 0, 0, 1) != 0;
    static const double torque_guard_arm_seconds =
        env_number("CD1_TORQUE_GUARD_ARM_SECONDS", 0.10, 0.0, 5.0);
    static const double torque_guard_soft_nm =
        env_number("CD1_TORQUE_GUARD_SOFT_NM", 10.0, 0.10, 100.0);
    static const double torque_guard_hard_nm =
        env_number("CD1_TORQUE_GUARD_HARD_NM", 18.0, 0.10, 100.0);
    static const int torque_guard_soft_samples =
        env_integer("CD1_TORQUE_GUARD_SOFT_SAMPLES", 2, 1, 20);
    static const double torque_guard_release_nm =
        env_number("CD1_TORQUE_GUARD_RELEASE_NM", 5.0, 0.1, 50.0);
    static const double torque_guard_backoff_speed =
        env_number("CD1_TORQUE_GUARD_BACKOFF_SPEED", 0.12, 0.01, 0.50);
    static const double torque_guard_backoff_distance =
        env_number("CD1_TORQUE_GUARD_BACKOFF_DISTANCE", 0.10, 0.002, 0.30);
    static const double torque_guard_backoff_timeout =
        env_number("CD1_TORQUE_GUARD_BACKOFF_TIMEOUT", 1.50, 0.30, 3.0);
    static const double torque_guard_feedback_timeout =
        env_number("CD1_TORQUE_GUARD_FEEDBACK_TIMEOUT", 0.75, 0.20, 3.0);
    static const double feedback_ready_timeout =
        env_number("CD1_FEEDBACK_READY_TIMEOUT", 8.0, 2.0, 30.0);
    static const bool calibrated_safe_ranges =
        env_integer("CD1_CALIBRATED_SAFE_RANGES", 0, 0, 1) != 0;
    static const std::array<double, 3> safe_actual_min{
        env_number("CD1_J1_SAFE_ACTUAL_MIN", 0.0, -20.0, 20.0),
        env_number("CD1_J2_SAFE_ACTUAL_MIN", 0.0, -20.0, 20.0),
        env_number("CD1_J3_SAFE_ACTUAL_MIN", 0.0, -20.0, 20.0),
    };
    static const std::array<double, 3> safe_actual_max{
        env_number("CD1_J1_SAFE_ACTUAL_MAX", 0.0, -20.0, 20.0),
        env_number("CD1_J2_SAFE_ACTUAL_MAX", 0.0, -20.0, 20.0),
        env_number("CD1_J3_SAFE_ACTUAL_MAX", 0.0, -20.0, 20.0),
    };
    static const std::array<double, 3> safe_command_min{
        env_number("CD1_J1_SAFE_COMMAND_MIN", 0.0, -20.0, 20.0),
        env_number("CD1_J2_SAFE_COMMAND_MIN", 0.0, -20.0, 20.0),
        env_number("CD1_J3_SAFE_COMMAND_MIN", 0.0, -20.0, 20.0),
    };
    static const std::array<double, 3> safe_command_max{
        env_number("CD1_J1_SAFE_COMMAND_MAX", 0.0, -20.0, 20.0),
        env_number("CD1_J2_SAFE_COMMAND_MAX", 0.0, -20.0, 20.0),
        env_number("CD1_J3_SAFE_COMMAND_MAX", 0.0, -20.0, 20.0),
    };
    static const bool calibrated_safe_ranges_valid = [] {
        if (!calibrated_safe_ranges) {
            return true;
        }
        if (selected_legs_mask() != (1 << 2) ||
            selected_joints_mask() != 0x7) {
            return false;
        }
        for (std::size_t joint = 0; joint < 3; ++joint) {
            if (safe_actual_max[joint] - safe_actual_min[joint] < 0.04 ||
                safe_command_max[joint] - safe_command_min[joint] < 0.04) {
                return false;
            }
        }
        return true;
    }();
    static const bool limit_scan_selection_valid = [] {
        if (!limit_bounce) {
            return true;
        }
        const int legs = selected_legs_mask();
        const int joints = selected_joints_mask();
        const bool one_leg = legs > 0 && (legs & (legs - 1)) == 0;
        const bool one_body_joint =
            !hold_selected_leg_companions &&
            (joints == 0x1 || joints == 0x2 || joints == 0x4);
        const bool one_target_with_held_companion =
            hold_selected_leg_companions &&
            joints == 0x6 &&
            (primary_joint == 2 || primary_joint == 3);
        return one_leg &&
            (one_body_joint || one_target_with_held_companion);
    }();
    static const int body_kp =
        env_integer("CD1_BODY_KP", 180, 0, 1000);
    static const int body_kd =
        env_integer("CD1_BODY_KD", 2, 0, 100);
    static const int joint23_kp =
        env_integer("CD1_J23_KP", 140, 0, 1000);
    static const int joint23_kd =
        env_integer("CD1_J23_KD", 6, 0, 100);
    static const double unselected_hold_max_excursion =
        env_number(
            "CD1_UNSELECTED_HOLD_MAX_EXCURSION", 0.010, 0.005, 0.100);
    static const double unselected_hold_body_soft_nm =
        env_number(
            "CD1_UNSELECTED_HOLD_BODY_SOFT_NM", 18.0, 1.0, 100.0);
    static const double unselected_hold_body_hard_nm =
        env_number(
            "CD1_UNSELECTED_HOLD_BODY_HARD_NM", 25.0, 1.0, 100.0);
    static const double unselected_hold_wheel_soft_nm =
        env_number(
            "CD1_UNSELECTED_HOLD_WHEEL_SOFT_NM", 5.0, 0.1, 30.0);
    static const double unselected_hold_wheel_hard_nm =
        env_number(
            "CD1_UNSELECTED_HOLD_WHEEL_HARD_NM", 8.0, 0.1, 30.0);
    static const double unselected_hold_wheel_overspeed =
        env_number(
            "CD1_UNSELECTED_HOLD_WHEEL_OVERSPEED", 0.15, 0.05, 1.0);
    static const int wheel_kd =
        env_integer("CD1_WHEEL_KD", 100, 0, 1000);
    static const bool wheel_sync =
        env_integer("CD1_WHEEL_SYNC", 0, 0, 1) != 0;
    static const std::array<int, kLegCount> wheel_kd_by_leg{
        env_integer("CD1_WHEEL_KD_LEG1", wheel_kd, 0, 1000),
        env_integer("CD1_WHEEL_KD_LEG2", wheel_kd, 0, 1000),
        env_integer("CD1_WHEEL_KD_LEG3", wheel_kd, 0, 1000),
        env_integer("CD1_WHEEL_KD_LEG4", wheel_kd, 0, 1000),
    };
    static const bool wheel_kd_ramp =
        env_integer("CD1_WHEEL_KD_RAMP", 0, 0, 1) != 0;
    static const int wheel_kd_ramp_start =
        env_integer("CD1_WHEEL_KD_RAMP_START", 300, 0, 1000);
    static const int wheel_kd_ramp_end =
        env_integer("CD1_WHEEL_KD_RAMP_END", 60, 0, 1000);
    static const bool wheel_speed_ramp =
        env_integer("CD1_WHEEL_SPEED_RAMP", 0, 0, 1) != 0;
    static const double wheel_speed_ramp_start =
        env_number("CD1_WHEEL_SPEED_RAMP_START", 0.30, 0.01, 3.0);
    static const double wheel_speed_ramp_end =
        env_number("CD1_WHEEL_SPEED_RAMP_END", 0.06, 0.01, 3.0);
    static const bool wheel_pulse =
        env_integer("CD1_WHEEL_PULSE", 0, 0, 1) != 0;
    static const double wheel_pulse_period =
        env_number("CD1_WHEEL_PULSE_PERIOD", 0.50, 0.10, 2.0);
    static const double wheel_pulse_duty =
        env_number("CD1_WHEEL_PULSE_DUTY", 0.10, 0.02, 1.0);
    static const bool wheel_position_servo =
        env_integer("CD1_WHEEL_POSITION_SERVO", 0, 0, 1) != 0;
    static const std::array<int, kLegCount> wheel_position_kp_by_leg{
        env_integer("CD1_WHEEL_POSITION_KP_LEG1", 40, 0, 1000),
        env_integer("CD1_WHEEL_POSITION_KP_LEG2", 40, 0, 1000),
        env_integer("CD1_WHEEL_POSITION_KP_LEG3", 10, 0, 1000),
        env_integer("CD1_WHEEL_POSITION_KP_LEG4", 10, 0, 1000),
    };
    static const int wheel_position_kd =
        env_integer("CD1_WHEEL_POSITION_KD", 2, 0, 100);
    static const double wheel_position_max_error =
        env_number("CD1_WHEEL_POSITION_MAX_ERROR", 0.010, 0.002, 0.100);
    static const double wheel_position_overspeed =
        env_number("CD1_WHEEL_POSITION_OVERSPEED", 0.15, 0.02, 0.50);
    static const double wheel_position_feedback_timeout =
        env_number("CD1_WHEEL_POSITION_FEEDBACK_TIMEOUT", 0.25, 0.05, 2.0);
    static const double wheel_acceleration =
        env_number("CD1_WHEEL_ACCELERATION", 0.03, 0.005, 0.20);
    static const double wheel_resistance_torque =
        env_number("CD1_WHEEL_RESISTANCE_TORQUE", 2.0, 0.05, 30.0);
    static const double wheel_emergency_torque =
        env_number("CD1_WHEEL_EMERGENCY_TORQUE", 4.0, 0.10, 40.0);
    static const double wheel_stall_speed =
        env_number("CD1_WHEEL_STALL_SPEED", 0.02, 0.001, 0.10);
    static const double wheel_stop_speed =
        env_number("CD1_WHEEL_STOP_SPEED", 0.005, 0.001, 0.10);
    static const double wheel_stop_confirm_seconds =
        env_number("CD1_WHEEL_STOP_CONFIRM_SECONDS", 0.60, 0.20, 5.0);
    static const int wheel_contact_frames =
        env_integer("CD1_WHEEL_CONTACT_FRAMES", 3, 2, 10);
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
    if (reference_safety_interrupt_latched.load(
            std::memory_order_acquire)) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        return;
    }
    bool has_active_control = false;
    int reference_kp = 0;
    for (std::size_t index = 0; index < kJointCount; ++index) {
        has_active_control =
            has_active_control ||
            units[index].control == 4 ||
            units[index].control == 60;
        if (index % 4 < 3) {
            reference_kp =
                std::max(reference_kp, std::abs(static_cast<int>(units[index].kp)));
        }
    }
    // Start before the vendor's initialization frames are sent.  Those frames
    // enable the ECAN feedback stream used for limit contact sensing.
    if (limit_bounce || use_feedback_center || torque_guard_enabled ||
        hold_unselected_joints ||
        wheel_position_servo ||
        use_factory_trajectory ||
        use_factory_j23 ||
        use_vendor_home_sequence || observe_only ||
        (selected_joints_mask() & (1 << 3)) != 0) {
        start_feedback_listener();
    }
    // Leave the vendor's three initialization frames (1, 17, 2) untouched.
    if (!has_active_control) {
        return;
    }
    if (!limit_scan_selection_valid) {
        static bool invalid_limit_selection_announced = false;
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        if (!invalid_limit_selection_announced) {
            std::fprintf(
                stderr,
                "LIMIT_SCAN_SELECTION_INVALID legs_mask=%d joints_mask=%d "
                "required=one_leg_one_moving_target "
                "optional_held_companion=J2_J3 "
                "action=passive_interrupt\n",
                selected_legs_mask(),
                selected_joints_mask());
            std::fflush(stderr);
            invalid_limit_selection_announced = true;
            request_reference_safety_interrupt();
        }
        return;
    }
    if (!calibrated_safe_ranges_valid) {
        static bool invalid_range_announced = false;
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        if (!invalid_range_announced) {
            std::fprintf(
                stderr,
                "CALIBRATED_SAFE_RANGE_INVALID legs_mask=%d joints_mask=%d "
                "required_leg=3 required_joints_mask=0x7 "
                "action=passive_interrupt\n",
                selected_legs_mask(),
                selected_joints_mask());
            std::fflush(stderr);
            invalid_range_announced = true;
            request_reference_safety_interrupt();
        }
        return;
    }
    // On CD1 v2, motion_master and the vendor process must not emit active
    // ECAN frames concurrently. Block the first active vendor frame until the
    // external supervisor has stopped motion_master and verified robot_server.
    if (!exclusive_control_gate_open()) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        request_reference_safety_interrupt();
        return;
    }
    if (hold_unselected_joints && !hold_command_reference_loaded) {
        if (!load_hold_reference(hold_command_reference)) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                make_passive(units[index]);
            }
            std::fprintf(
                stderr,
                "UNSELECTED_HOLD_REFERENCE_INVALID path=%s "
                "action=passive_interrupt\n",
                kHoldReferencePath);
            std::fflush(stderr);
            request_reference_safety_interrupt();
            return;
        }
        hold_command_reference_loaded = true;
        std::fprintf(
            stderr,
            "UNSELECTED_HOLD_REFERENCE_READY source=motion_master_raw "
            "slots=16 persistent_robot_write=0\n");
        std::fflush(stderr);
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
    static bool feedback_ready_timeout_announced = false;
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
            if (hold_unselected_joints || is_selected(index)) {
                selected_bits |= 1U << index;
            }
        }
        const std::uint32_t valid_bits =
            feedback_valid_mask.load(std::memory_order_acquire);
        const bool all_selected_feedback_ready =
            (valid_bits & selected_bits) == selected_bits;
        const double last_feedback = oldest_feedback_at(selected_bits);
        const bool fresh_feedback = feedback_bits_fresh(
            selected_bits, now, torque_guard_feedback_timeout);
        const bool feedback_required =
            limit_bounce || use_feedback_center || torque_guard_enabled ||
            hold_unselected_joints ||
            wheel_position_servo;
        if ((!all_selected_feedback_ready ||
             (feedback_required && !fresh_feedback)) &&
            (feedback_required || now - center_wait_started < 0.5)) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                make_passive(units[index]);
            }
            if (feedback_required && now >= next_feedback_wait_log) {
                std::fprintf(
                    stderr,
                    "ISOLATOR_WAITING_FEEDBACK selected=0x%04x valid=0x%04x "
                    "age=%.3f timeout=%.3f\n",
                    static_cast<unsigned int>(selected_bits),
                    static_cast<unsigned int>(valid_bits),
                    last_feedback < 0.0 ? -1.0 : now - last_feedback,
                    torque_guard_feedback_timeout);
                std::fflush(stderr);
                next_feedback_wait_log = now + 5.0;
            }
            if (feedback_required &&
                now - center_wait_started >= feedback_ready_timeout &&
                !feedback_ready_timeout_announced) {
                feedback_ready_timeout_announced = true;
                finished_announced = true;
                std::fprintf(
                    stderr,
                    "ISOLATOR_FEEDBACK_READY_TIMEOUT selected=0x%04x "
                    "valid=0x%04x waited=%.3f action=passive_interrupt\n",
                    static_cast<unsigned int>(selected_bits),
                    static_cast<unsigned int>(valid_bits),
                    now - center_wait_started);
                std::fflush(stderr);
                request_reference_safety_interrupt();
            }
            return;
        }
        for (std::size_t index = 0; index < kJointCount; ++index) {
            // Commands and feedback use different calibrated coordinate
            // conventions on some CD1 builds, so the vendor center remains
            // the default.  S10-26 leg-1 J2 was observed with a vendor center
            // more than 1 rad away from fresh feedback, causing the drive to
            // reject an otherwise valid position loop.  The opt-in feedback
            // center fixes that one path without changing legacy profiles.
            // A factory J2/J3 pair must keep its vendor command coordinates.
            // J1 can still start at fresh feedback, avoiding the >1 radian
            // startup mismatch observed on leg 3.
            const bool selected_feedback_center =
                (is_selected(index) &&
                 ((use_feedback_center &&
                   (!use_factory_j23 || index % 4 == 0)) ||
                  (wheel_position_servo && index % 4 == 3))) ||
                (hold_unselected_joints && !is_selected(index) &&
                 index % 4 == 3);
            centers[index] =
                hold_unselected_joints
                    ? hold_command_reference[index].position
                    : (selected_feedback_center &&
                               (valid_bits & (1U << index)) != 0
                           ? feedback_positions[index].load(
                                 std::memory_order_relaxed)
                           : units[index].position);
        }
        centers_captured = true;
        std::fprintf(
            stderr,
            "ISOLATOR_ARMED legs_mask=%d joints_mask=%d "
            "primary=%d:%d center=%.6f feedback_mask=0x%04x "
            "center_source=%s other_joints=%s\n",
            selected_legs_mask(),
            selected_joints_mask(),
            primary_leg,
            primary_joint,
            static_cast<double>(centers[primary_index]),
            static_cast<unsigned int>(valid_bits),
            hold_unselected_joints
                ? "motion_master_reference"
                : (wheel_position_servo
                ? "feedback_wheel"
                : (use_feedback_center
                       ? (use_factory_j23
                              ? "feedback_j1_vendor_j23"
                              : "feedback")
                       : "vendor")),
            hold_unselected_joints
                ? "strict_position_hold"
                : (preserve_unselected_control_codes
                       ? "zero_gain_active"
                       : "passive"));
        if (calibrated_safe_ranges) {
            for (std::size_t joint = 0; joint < 3; ++joint) {
                std::fprintf(
                    stderr,
                    "CALIBRATED_SAFE_RANGE leg=3 joint=%zu "
                    "actual=(%.6f,%.6f) command=(%.6f,%.6f)\n",
                    joint + 1,
                    safe_actual_min[joint],
                    safe_actual_max[joint],
                    safe_command_min[joint],
                    safe_command_max[joint]);
            }
        }
        std::fflush(stderr);
    }

    std::array<JointUnit, kJointCount> vendor_units{};
    std::copy(units, units + kJointCount, vendor_units.begin());
    static bool hold_feedback_centers_ready = false;
    static std::array<float, kJointCount> hold_feedback_centers{};
    if (hold_unselected_joints && !hold_feedback_centers_ready) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            hold_feedback_centers[index] =
                feedback_positions[index].load(std::memory_order_relaxed);
        }
        hold_feedback_centers_ready = true;
    }
    for (std::size_t index = 0; index < kJointCount; ++index) {
        make_passive(units[index]);
        if (hold_unselected_joints && !is_selected(index)) {
            units[index] = hold_command_reference[index];
        } else if (
            preserve_unselected_control_codes && !is_selected(index)) {
            units[index] = vendor_units[index];
            units[index].position = centers[index];
            units[index].velocity = 0.0F;
            units[index].torque = 0.0F;
            units[index].kp = 0;
            units[index].kd = 0;
            units[index].control = index % 4 == 3 ? 60 : 4;
        }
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
    if (reference_kp < 80 && !bypass_vendor_gain_gate) {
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
    if (finished_announced) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        return;
    }
    if (torque_guard_enabled) {
        std::uint32_t guarded_bits = 0U;
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (is_selected(index) || hold_unselected_joints) {
                guarded_bits |= 1U << index;
            }
        }
        const double last_feedback = oldest_feedback_at(guarded_bits);
        if (!feedback_bits_fresh(
                guarded_bits, now, torque_guard_feedback_timeout)) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                make_passive(units[index]);
            }
            std::fprintf(
                stderr,
                "TORQUE_GUARD_FEEDBACK_LOST elapsed=%.3f age=%.3f "
                "timeout=%.3f action=passive_end\n",
                elapsed,
                last_feedback < 0.0 ? -1.0 : now - last_feedback,
                torque_guard_feedback_timeout);
            std::fprintf(
                stderr,
                "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
                "elapsed=%.1f reason=feedback_lost\n",
                selected_legs_mask(),
                selected_joints_mask(),
                elapsed);
            std::fflush(stderr);
            finished_announced = true;
            request_reference_safety_interrupt();
            return;
        }
    }
    if (hold_unselected_joints) {
        static std::array<std::uint64_t, kJointCount>
            unselected_hold_generations{};
        static std::array<int, kJointCount> unselected_hold_soft_samples{};
        static double next_unselected_hold_log = 0.0;
        std::size_t guard_index = kJointCount;
        const char* guard_reason = nullptr;
        double guard_value = 0.0;
        double guard_limit = 0.0;
        double maximum_excursion = 0.0;
        double maximum_body_torque = 0.0;
        double maximum_wheel_torque = 0.0;
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (is_selected(index)) {
                continue;
            }
            const double actual_position = static_cast<double>(
                feedback_positions[index].load(std::memory_order_relaxed));
            const double actual_velocity = static_cast<double>(
                feedback_velocities[index].load(std::memory_order_relaxed));
            const double actual_torque = std::abs(static_cast<double>(
                feedback_torques[index].load(std::memory_order_relaxed)));
            const double excursion = std::abs(
                actual_position -
                static_cast<double>(hold_feedback_centers[index]));
            maximum_excursion = std::max(maximum_excursion, excursion);
            if (index % 4 == 3) {
                maximum_wheel_torque =
                    std::max(maximum_wheel_torque, actual_torque);
            } else {
                maximum_body_torque =
                    std::max(maximum_body_torque, actual_torque);
            }
            if (excursion > unselected_hold_max_excursion) {
                guard_index = index;
                guard_reason = "position_excursion";
                guard_value = excursion;
                guard_limit = unselected_hold_max_excursion;
                break;
            }
            if (index % 4 == 3 &&
                std::abs(actual_velocity) >
                    unselected_hold_wheel_overspeed) {
                guard_index = index;
                guard_reason = "wheel_overspeed";
                guard_value = std::abs(actual_velocity);
                guard_limit = unselected_hold_wheel_overspeed;
                break;
            }
            const std::uint64_t generation =
                feedback_generations[index].load(std::memory_order_acquire);
            if (generation == unselected_hold_generations[index]) {
                continue;
            }
            unselected_hold_generations[index] = generation;
            const double soft_threshold =
                index % 4 == 3
                    ? unselected_hold_wheel_soft_nm
                    : unselected_hold_body_soft_nm;
            const double hard_threshold =
                index % 4 == 3
                    ? unselected_hold_wheel_hard_nm
                    : unselected_hold_body_hard_nm;
            unselected_hold_soft_samples[index] =
                actual_torque >= soft_threshold
                    ? unselected_hold_soft_samples[index] + 1
                    : 0;
            if (actual_torque >= hard_threshold ||
                unselected_hold_soft_samples[index] >= 2) {
                guard_index = index;
                guard_reason =
                    actual_torque >= hard_threshold
                        ? "hard_torque"
                        : "sustained_torque";
                guard_value = actual_torque;
                guard_limit =
                    actual_torque >= hard_threshold
                        ? hard_threshold
                        : soft_threshold;
                break;
            }
        }
        if (now >= next_unselected_hold_log) {
            std::fprintf(
                stderr,
                "UNSELECTED_HOLD_SAMPLE elapsed=%.3f "
                "max_excursion=%.6f max_body_torque=%.6f "
                "max_wheel_torque=%.6f\n",
                elapsed,
                maximum_excursion,
                maximum_body_torque,
                maximum_wheel_torque);
            std::fflush(stderr);
            next_unselected_hold_log = now + 0.25;
        }
        if (guard_index != kJointCount) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                make_passive(units[index]);
            }
            std::fprintf(
                stderr,
                "UNSELECTED_HOLD_GUARD_TRIP leg=%zu joint=%zu "
                "elapsed=%.3f reason=%s value=%.6f limit=%.6f "
                "action=passive_interrupt\n",
                guard_index / 4 + 1,
                guard_index % 4 + 1,
                elapsed,
                guard_reason,
                guard_value,
                guard_limit);
            std::fprintf(
                stderr,
                "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
                "elapsed=%.3f reason=unselected_hold_guard\n",
                selected_legs_mask(),
                selected_joints_mask(),
                elapsed);
            std::fflush(stderr);
            finished_announced = true;
            request_reference_safety_interrupt();
            return;
        }
    }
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
            "wheel_speed=%.3f position_amplitude=%.3f frequency=%.3f "
            "trajectory_blend_seconds=%.3f j23_range_scale=%.3f "
            "torque_guard=%d torque_soft=%.3f torque_hard=%.3f\n",
            selected_legs_mask(),
            selected_joints_mask(),
            test_seconds,
            wheel_speed,
            amplitude,
            frequency,
            trajectory_blend_seconds,
            factory_j23_range_scale,
            torque_guard_enabled ? 1 : 0,
            torque_guard_soft_nm,
            torque_guard_hard_nm);
        if (wheel_sync && (selected_joints_mask() & (1 << 3)) != 0) {
            std::fprintf(
                stderr,
                "WHEEL_SYNC_PROFILE target_speed=%.3f "
                "kd_leg1=%d kd_leg2=%d kd_leg3=%d kd_leg4=%d "
                "mode=same_speed_different_effort\n",
                wheel_speed,
                wheel_kd_by_leg[0],
                wheel_kd_by_leg[1],
                wheel_kd_by_leg[2],
                wheel_kd_by_leg[3]);
        }
        if (wheel_kd_ramp && (selected_joints_mask() & (1 << 3)) != 0) {
            std::fprintf(
                stderr,
                "WHEEL_KD_RAMP_BEGIN start=%d end=%d seconds=%.1f "
                "target_speed=%.3f alternate=%d\n",
                wheel_kd_ramp_start,
                wheel_kd_ramp_end,
                test_seconds,
                wheel_speed,
                wheel_alternate ? 1 : 0);
        }
        if (wheel_speed_ramp && (selected_joints_mask() & (1 << 3)) != 0) {
            std::fprintf(
                stderr,
                "WHEEL_SPEED_RAMP_BEGIN start=%.3f end=%.3f seconds=%.1f "
                "alternate=%d\n",
                wheel_speed_ramp_start,
                wheel_speed_ramp_end,
                test_seconds,
                wheel_alternate ? 1 : 0);
        }
        if (wheel_pulse && (selected_joints_mask() & (1 << 3)) != 0) {
            std::fprintf(
                stderr,
                "WHEEL_PULSE_PROFILE period=%.3f duty=%.3f "
                "on_seconds=%.3f target_speed=%.3f\n",
                wheel_pulse_period,
                wheel_pulse_duty,
                wheel_pulse_period * wheel_pulse_duty,
                wheel_speed);
        }
        if (wheel_position_servo &&
            (selected_joints_mask() & (1 << 3)) != 0) {
            std::fprintf(
                stderr,
                "WHEEL_POSITION_PROFILE target_speed=%.3f "
                "kp_leg1=%d kp_leg2=%d kp_leg3=%d kp_leg4=%d kd=%d "
                "max_error=%.4f overspeed=%.3f feedback_timeout=%.3f "
                "acceleration=%.3f resistance_torque=%.3f "
                "emergency_torque=%.3f stall_speed=%.3f "
                "stop_speed=%.3f stop_confirm=%.3f contact_frames=%d\n",
                wheel_speed,
                wheel_position_kp_by_leg[0],
                wheel_position_kp_by_leg[1],
                wheel_position_kp_by_leg[2],
                wheel_position_kp_by_leg[3],
                wheel_position_kd,
                wheel_position_max_error,
                wheel_position_overspeed,
                wheel_position_feedback_timeout,
                wheel_acceleration,
                wheel_resistance_torque,
                std::max(wheel_emergency_torque,
                         wheel_resistance_torque + 0.05),
                wheel_stall_speed,
                wheel_stop_speed,
                wheel_stop_confirm_seconds,
                wheel_contact_frames);
        }
        if (limit_bounce) {
            std::fprintf(
                stderr,
                "LIMIT_SCAN_PROFILE speed=%.3f acceleration=%.3f "
                "j1_speed=%.3f "
                "j1_max_travel=%.3f j23_max_travel=%.3f "
                "stall_speed=%.3f backoff_seconds=%.3f "
                "backoff_distance=%.4f "
                "approach_timeout=%.3f return_timeout=%.3f "
                "contact_frames=%d max_hits=%d torque_confirm=%.3f "
                "torque_rise=%.3f tracking_error=%.4f "
                "policy=torque_rise_plus_stall_plus_tracking\n",
                limit_speed,
                limit_acceleration,
                joint1_limit_speed,
                joint1_limit_max_travel,
                joint23_limit_max_travel,
                limit_stall_velocity,
                limit_backoff_seconds,
                limit_backoff_distance,
                limit_approach_seconds,
                limit_return_seconds,
                limit_contact_frames,
                limit_max_hits,
                limit_torque_confirm_nm,
                limit_torque_rise_nm,
                limit_tracking_error);
        }
        std::fflush(stderr);
        announced = true;
    }

    // A default body-joint run is complete as soon as every selected J1~J3
    // has found both ends and returned to the midpoint.  Do not leave a
    // concurrently selected wheel spinning until an arbitrary wall-clock
    // timeout after the limit work is already finished.
    const bool selected_wheel_present =
        (selected_joints_mask() & (1 << 3)) != 0;
    if (elapsed >= test_seconds &&
        !(wheel_position_servo && selected_wheel_present)) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        if (!finished_announced) {
            std::fprintf(
                stderr,
                "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
                "elapsed=%.1f reason=runtime_deadline_exhausted\n",
                selected_legs_mask(),
                selected_joints_mask(),
                elapsed);
            if (reference_runtime_requested()) {
                std::fprintf(
                    stderr,
                    "REFERENCE_RUNTIME_DEADLINE_EXHAUSTED "
                    "elapsed=%.3f limit=%.3f action=passive_interrupt\n",
                    elapsed,
                    test_seconds);
                request_reference_safety_interrupt();
            }
            std::fflush(stderr);
            finished_announced = true;
        }
        return;
    }

    const double wheel_kd_ramp_progress =
        std::clamp(elapsed / test_seconds, 0.0, 1.0);
    const int wheel_kd_ramp_value = static_cast<int>(std::lround(
        static_cast<double>(wheel_kd_ramp_start) +
        static_cast<double>(wheel_kd_ramp_end - wheel_kd_ramp_start) *
            wheel_kd_ramp_progress));
    const double wheel_speed_ramp_value =
        wheel_speed_ramp_start +
        (wheel_speed_ramp_end - wheel_speed_ramp_start) *
            wheel_kd_ramp_progress;
    static bool wheel_kd_ramp_reference_ready = false;
    static std::array<float, kLegCount> wheel_kd_ramp_reference{};
    static double next_wheel_kd_ramp_log = 0.0;
    if (wheel_kd_ramp) {
        if (!wheel_kd_ramp_reference_ready) {
            for (std::size_t leg = 0; leg < kLegCount; ++leg) {
                const std::size_t wheel_index = leg * 4 + 3;
                wheel_kd_ramp_reference[leg] = feedback_positions[wheel_index].load(
                    std::memory_order_relaxed);
            }
            wheel_kd_ramp_reference_ready = true;
        }
        if (now >= next_wheel_kd_ramp_log) {
            const std::uint32_t valid_mask =
                feedback_valid_mask.load(std::memory_order_acquire);
            for (std::size_t leg = 0; leg < kLegCount; ++leg) {
                const std::size_t wheel_index = leg * 4 + 3;
                const float position = feedback_positions[wheel_index].load(
                    std::memory_order_relaxed);
                const float velocity = feedback_velocities[wheel_index].load(
                    std::memory_order_relaxed);
                const float torque = feedback_torques[wheel_index].load(
                    std::memory_order_relaxed);
                std::fprintf(
                    stderr,
                    "WHEEL_KD_RAMP_SAMPLE elapsed=%.3f kd=%d leg=%zu "
                    "position=%.6f displacement=%.6f velocity=%.6f "
                    "torque=%.6f feedback_valid=%d\n",
                    elapsed,
                    wheel_kd_ramp_value,
                    leg + 1,
                    static_cast<double>(position),
                    static_cast<double>(
                        position - wheel_kd_ramp_reference[leg]),
                    static_cast<double>(velocity),
                    static_cast<double>(torque),
                    (valid_mask & (1U << wheel_index)) != 0 ? 1 : 0);
            }
            std::fflush(stderr);
            next_wheel_kd_ramp_log = now + 0.5;
        }
    }
    static double next_wheel_speed_ramp_log = 0.0;
    if (wheel_speed_ramp && now >= next_wheel_speed_ramp_log) {
        std::fprintf(
            stderr,
            "WHEEL_SPEED_RAMP_SAMPLE elapsed=%.3f target_speed=%.6f\n",
            elapsed,
            wheel_speed_ramp_value);
        std::fflush(stderr);
        next_wheel_speed_ramp_log = now + 0.5;
    }

    static bool wheel_position_initialized = false;
    static std::array<double, kLegCount> wheel_position_targets{};
    static std::array<double, kLegCount> wheel_position_command_centers{};
    static std::array<double, kLegCount> wheel_position_feedback_centers{};
    static std::array<double, kLegCount> wheel_position_last_raw_feedback{};
    static std::array<double, kLegCount> wheel_position_unwrapped_feedback{};
    static std::array<double, kLegCount> wheel_position_mapped_feedback{};
    static double wheel_position_last_update = -1.0;
    static double next_wheel_position_log = 0.0;
    double wheel_position_dt = 0.0;
    if (wheel_position_servo) {
        const std::uint32_t valid_mask =
            feedback_valid_mask.load(std::memory_order_acquire);
        std::uint32_t selected_wheel_bits = 0U;
        for (std::size_t index = 3; index < kJointCount; index += 4) {
            if (is_selected(index)) {
                selected_wheel_bits |= 1U << index;
            }
        }
        const double last_feedback = oldest_feedback_at(selected_wheel_bits);
        const bool feedback_fresh = feedback_bits_fresh(
            selected_wheel_bits, now, wheel_position_feedback_timeout);
        std::size_t guard_index = kJointCount;
        double guard_velocity = 0.0;
        for (std::size_t index = 3; index < kJointCount; index += 4) {
            if (!is_selected(index)) {
                continue;
            }
            if ((valid_mask & (1U << index)) == 0 || !feedback_fresh) {
                guard_index = index;
                guard_velocity = std::numeric_limits<double>::quiet_NaN();
                break;
            }
            const double actual_velocity = std::abs(static_cast<double>(
                feedback_velocities[index].load(std::memory_order_relaxed)));
            if (actual_velocity > wheel_position_overspeed) {
                guard_index = index;
                guard_velocity = actual_velocity;
                break;
            }
        }
        if (guard_index != kJointCount) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                make_passive(units[index]);
            }
            if (std::isfinite(guard_velocity)) {
                std::fprintf(
                    stderr,
                    "WHEEL_POSITION_GUARD_TRIP leg=%zu "
                    "actual_velocity=%.6f limit=%.6f action=passive_end\n",
                    guard_index / 4 + 1,
                    guard_velocity,
                    wheel_position_overspeed);
            } else {
                std::fprintf(
                    stderr,
                    "WHEEL_POSITION_GUARD_TRIP leg=%zu "
                    "reason=feedback_missing_or_stale age=%.6f "
                    "limit=%.6f action=passive_end\n",
                    guard_index / 4 + 1,
                    last_feedback < 0.0 ? -1.0 : now - last_feedback,
                    wheel_position_feedback_timeout);
            }
            std::fprintf(
                stderr,
                "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
                "elapsed=%.3f reason=wheel_position_guard\n",
                selected_legs_mask(),
                selected_joints_mask(),
                elapsed);
            std::fflush(stderr);
            finished_announced = true;
            request_reference_safety_interrupt();
            return;
        }
        if (!wheel_position_initialized) {
            for (std::size_t leg = 0; leg < kLegCount; ++leg) {
                const std::size_t wheel_index = leg * 4 + 3;
                const double raw_feedback = static_cast<double>(
                    feedback_positions[wheel_index].load(
                        std::memory_order_relaxed));
                // As with J2/J3, a wheel's absolute feedback coordinate is
                // not assumed to equal the vendor command coordinate.  Start
                // from the vendor's current command center and preserve only
                // subsequent measured displacement.  This prevents the first
                // position-servo frame from stepping to an unrelated absolute
                // feedback angle.
                wheel_position_command_centers[leg] = centers[wheel_index];
                wheel_position_feedback_centers[leg] = raw_feedback;
                wheel_position_last_raw_feedback[leg] = raw_feedback;
                wheel_position_unwrapped_feedback[leg] = raw_feedback;
                wheel_position_mapped_feedback[leg] = centers[wheel_index];
                wheel_position_targets[leg] = centers[wheel_index];
            }
            wheel_position_last_update = now;
            wheel_position_initialized = true;
        }
        wheel_position_dt = std::clamp(
            now - wheel_position_last_update, 0.0, 0.020);
        wheel_position_last_update = now;
    }

    static TorqueGuardState torque_guard{};
    if (torque_guard_enabled &&
        torque_guard.phase == TorqueGuardPhase::monitoring &&
        elapsed >= torque_guard_arm_seconds) {
        const std::uint32_t valid_mask =
            feedback_valid_mask.load(std::memory_order_acquire);
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (!is_selected(index) || index % 4 == 3 ||
                (valid_mask & (1U << index)) == 0) {
                continue;
            }
            const std::uint64_t generation =
                feedback_generations[index].load(std::memory_order_acquire);
            if (generation == torque_guard.last_feedback_generation[index]) {
                continue;
            }
            torque_guard.last_feedback_generation[index] = generation;
            const double torque = std::abs(static_cast<double>(
                feedback_torques[index].load(std::memory_order_relaxed)));
            torque_guard.soft_samples[index] =
                torque >= torque_guard_soft_nm
                    ? torque_guard.soft_samples[index] + 1
                    : 0;
            const bool hard_contact =
                torque >= std::max(torque_guard_hard_nm, torque_guard_soft_nm);
            const bool sustained_contact =
                torque_guard.soft_samples[index] >= torque_guard_soft_samples;
            if (!hard_contact && !sustained_contact) {
                continue;
            }

            torque_guard.phase = TorqueGuardPhase::backoff;
            torque_guard.trigger_index = index;
            torque_guard.trigger_torque = torque;
            torque_guard.triggered_at = now;
            torque_guard.calibrated_safe_boundary = false;
            for (std::size_t candidate = 0;
                 candidate < kJointCount;
                 ++candidate) {
                if (!is_selected(candidate) || candidate % 4 == 3) {
                    continue;
                }
                torque_guard.backoff_start_position[candidate] =
                    torque_guard.command_ready[candidate]
                        ? torque_guard.last_command_position[candidate]
                        : centers[candidate];
                double command_velocity = static_cast<double>(
                    torque_guard.last_command_velocity[candidate]);
                int motion_direction =
                    torque_guard.last_motion_direction[candidate];
                if (std::abs(command_velocity) < 0.0001) {
                    command_velocity = static_cast<double>(
                        vendor_units[candidate].velocity);
                }
                if (std::abs(command_velocity) < 0.0001) {
                    command_velocity = static_cast<double>(
                        feedback_velocities[candidate].load(
                            std::memory_order_relaxed));
                }
                if (std::abs(command_velocity) >= 0.0001) {
                    motion_direction = command_velocity > 0.0 ? 1 : -1;
                }
                torque_guard.backoff_direction[candidate] =
                    motion_direction == 0 ? 0 : -motion_direction;
            }
            std::fprintf(
                stderr,
                "TORQUE_LIMIT_CONTACT leg=%zu joint=%zu elapsed=%.3f "
                "torque=%.3f soft_threshold=%.3f hard_threshold=%.3f "
                "soft_samples=%d reason=%s "
                "action=same_cycle_reverse_backoff\n",
                index / 4 + 1,
                index % 4 + 1,
                elapsed,
                torque,
                torque_guard_soft_nm,
                torque_guard_hard_nm,
                torque_guard.soft_samples[index],
                hard_contact ? "hard_threshold" : "sustained_threshold");
            for (std::size_t candidate = 0;
                 candidate < kJointCount;
                 ++candidate) {
                if (!is_selected(candidate) || candidate % 4 == 3) {
                    continue;
                }
                std::fprintf(
                    stderr,
                    "TORQUE_LIMIT_BACKOFF leg=%zu joint=%zu "
                    "start=%.6f reverse_direction=%d speed=%.3f "
                    "distance=%.3f\n",
                    candidate / 4 + 1,
                    candidate % 4 + 1,
                    static_cast<double>(
                        torque_guard.backoff_start_position[candidate]),
                    torque_guard.backoff_direction[candidate],
                    torque_guard_backoff_speed,
                    torque_guard_backoff_distance);
            }
            std::fflush(stderr);
            break;
        }
    }

    // J4 uses one coordinated group state. Per-wheel resistance counters are
    // independent, while a confirmed obstacle zeroes every selected wheel.
    // Reversal starts only after fresh low-speed samples prove the group has
    // stopped, preventing one wheel from reversing against three moving ones.
    static bool wheel_group_initialized = false;
    static bool wheel_group_stopping = false;
    static bool wheel_release_requested = false;
    static bool wheel_stop_was_scheduled = false;
    static int wheel_group_direction = 1;
    static int wheel_pending_direction = -1;
    static int wheel_last_timed_direction = 1;
    static double wheel_group_command_speed = 0.0;
    static double wheel_group_last_update = -1.0;
    static std::array<int, kLegCount> wheel_resistance_samples{};
    static std::array<double, kLegCount> wheel_stop_below_since{};
    static std::array<int, kLegCount> wheel_stop_fresh_samples{};
    static std::array<bool, kLegCount> wheel_stop_confirmed{};
    static std::array<std::uint64_t, kLegCount>
        wheel_last_feedback_generation{};
    static std::array<bool, kLegCount> wheel_feedback_seen{};
    static std::array<double, kLegCount> wheel_feedback_received_at{};
    static double next_wheel_feedback_wait_log = 0.0;
    const double wheel_cycle = std::fmod(elapsed * frequency, 1.0);
    const int wheel_timed_direction =
        !wheel_alternate || wheel_cycle < 0.5 ? 1 : -1;
    if (!wheel_group_initialized) {
        wheel_group_direction = wheel_timed_direction;
        wheel_pending_direction = -wheel_group_direction;
        wheel_last_timed_direction = wheel_timed_direction;
        wheel_group_last_update = now;
        wheel_stop_below_since.fill(-1.0);
        wheel_feedback_received_at.fill(-1.0);
        wheel_group_initialized = true;
    }
    bool has_selected_wheel = false;
    bool wheel_candidate_hold = false;
    bool wheel_emergency = false;
    bool wheel_position_discontinuity = false;
    std::size_t wheel_trigger_leg = kLegCount;
    double wheel_trigger_torque = 0.0;
    double wheel_trigger_position_step = 0.0;
    double wheel_trigger_position_step_limit = 0.0;
    if (wheel_position_servo && elapsed >= test_seconds &&
        !wheel_release_requested) {
        wheel_release_requested = true;
        wheel_group_stopping = true;
        wheel_stop_was_scheduled = false;
        wheel_group_command_speed = 0.0;
        wheel_stop_below_since.fill(-1.0);
        wheel_stop_fresh_samples.fill(0);
        wheel_stop_confirmed.fill(false);
        std::fprintf(
            stderr,
            "WHEEL_GROUP_RELEASE_REQUEST elapsed=%.3f action=zero_all\n",
            elapsed);
        std::fflush(stderr);
    }
    if (!wheel_release_requested && wheel_alternate &&
        wheel_timed_direction != wheel_last_timed_direction) {
        wheel_last_timed_direction = wheel_timed_direction;
        if (!wheel_group_stopping) {
            wheel_group_stopping = true;
            wheel_stop_was_scheduled = true;
            wheel_pending_direction = wheel_timed_direction;
            wheel_group_command_speed = 0.0;
            wheel_stop_below_since.fill(-1.0);
            wheel_stop_fresh_samples.fill(0);
            wheel_stop_confirmed.fill(false);
            std::fprintf(
                stderr,
                "WHEEL_GROUP_STOP_REQUEST reason=scheduled_reverse "
                "next_direction=%d action=zero_all\n",
                wheel_pending_direction);
            std::fflush(stderr);
        }
    }
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        const std::size_t wheel_index = leg * 4 + 3;
        if (!is_selected(wheel_index)) {
            continue;
        }
        has_selected_wheel = true;
        const std::uint64_t generation =
            feedback_generations[wheel_index].load(std::memory_order_acquire);
        if (generation == wheel_last_feedback_generation[leg]) {
            wheel_candidate_hold =
                wheel_candidate_hold || wheel_resistance_samples[leg] > 0;
            continue;
        }
        wheel_last_feedback_generation[leg] = generation;
        wheel_feedback_seen[leg] = true;
        const double previous_feedback_at = wheel_feedback_received_at[leg];
        const double raw_position = static_cast<double>(
            feedback_positions[wheel_index].load(std::memory_order_relaxed));
        double position_step =
            raw_position - wheel_position_last_raw_feedback[leg];
        if (position_step > kPi) {
            position_step -= 2.0 * kPi;
        } else if (position_step < -kPi) {
            position_step += 2.0 * kPi;
        }
        const double feedback_interval = previous_feedback_at >= 0.0
            ? std::clamp(now - previous_feedback_at, 0.0, 0.25)
            : 0.02;
        const double position_step_limit = std::max(
            0.05,
            2.0 * wheel_position_max_error +
                2.0 * wheel_position_overspeed *
                    std::max(0.02, feedback_interval));
        if (wheel_position_servo &&
            std::abs(position_step) > position_step_limit) {
            wheel_position_discontinuity = true;
            wheel_trigger_leg = leg;
            wheel_trigger_position_step = position_step;
            wheel_trigger_position_step_limit = position_step_limit;
            break;
        }
        wheel_position_last_raw_feedback[leg] = raw_position;
        wheel_position_unwrapped_feedback[leg] += position_step;
        wheel_position_mapped_feedback[leg] =
            wheel_position_command_centers[leg] +
            wheel_position_unwrapped_feedback[leg] -
            wheel_position_feedback_centers[leg];
        wheel_feedback_received_at[leg] = now;
        const double actual_speed = std::abs(static_cast<double>(
            feedback_velocities[wheel_index].load(std::memory_order_relaxed)));
        const double actual_torque = std::abs(static_cast<double>(
            feedback_torques[wheel_index].load(std::memory_order_relaxed)));
        if (actual_torque >= std::max(
                wheel_emergency_torque,
                wheel_resistance_torque + 0.05)) {
            wheel_emergency = true;
            wheel_trigger_leg = leg;
            wheel_trigger_torque = actual_torque;
            break;
        }
        if (wheel_group_stopping) {
            if (actual_speed <= wheel_stop_speed) {
                if (wheel_stop_below_since[leg] < 0.0) {
                    wheel_stop_below_since[leg] = now;
                    wheel_stop_fresh_samples[leg] = 1;
                } else {
                    ++wheel_stop_fresh_samples[leg];
                }
                wheel_stop_confirmed[leg] =
                    wheel_stop_fresh_samples[leg] >= 2 &&
                    now - wheel_stop_below_since[leg] >=
                        wheel_stop_confirm_seconds;
            } else {
                wheel_stop_below_since[leg] = -1.0;
                wheel_stop_fresh_samples[leg] = 0;
                wheel_stop_confirmed[leg] = false;
            }
            continue;
        }
        const bool resistance =
            actual_torque >= wheel_resistance_torque &&
            actual_speed <= wheel_stall_speed;
        wheel_resistance_samples[leg] =
            resistance ? wheel_resistance_samples[leg] + 1 : 0;
        wheel_candidate_hold =
            wheel_candidate_hold || wheel_resistance_samples[leg] > 0;
        if (wheel_resistance_samples[leg] > 0) {
            std::fprintf(
                stderr,
                "WHEEL_RESISTANCE_CANDIDATE leg=%zu sample=%d/%d "
                "speed=%.6f torque=%.6f action=zero_all_hold\n",
                leg + 1,
                wheel_resistance_samples[leg],
                wheel_contact_frames,
                actual_speed,
                actual_torque);
            std::fflush(stderr);
        }
        if (wheel_resistance_samples[leg] >= wheel_contact_frames) {
            wheel_group_stopping = true;
            wheel_stop_was_scheduled = false;
            wheel_pending_direction = -wheel_group_direction;
            wheel_group_command_speed = 0.0;
            wheel_stop_below_since.fill(-1.0);
            wheel_stop_fresh_samples.fill(0);
            wheel_stop_confirmed.fill(false);
            wheel_resistance_samples.fill(0);
            wheel_trigger_leg = leg;
            wheel_trigger_torque = actual_torque;
            std::fprintf(
                stderr,
                "WHEEL_GROUP_STOP_REQUEST reason=resistance_confirmed "
                "leg=%zu torque=%.6f next_direction=%d action=zero_all\n",
                leg + 1,
                actual_torque,
                wheel_pending_direction);
            std::fflush(stderr);
            break;
        }
    }
    if (wheel_position_discontinuity) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        std::fprintf(
            stderr,
            "WHEEL_POSITION_FEEDBACK_DISCONTINUITY leg=%zu "
            "step=%.6f limit=%.6f action=passive_end\n",
            wheel_trigger_leg + 1,
            wheel_trigger_position_step,
            wheel_trigger_position_step_limit);
        std::fprintf(
            stderr,
            "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
            "elapsed=%.3f reason=wheel_position_feedback_discontinuity\n",
            selected_legs_mask(),
            selected_joints_mask(),
            elapsed);
        std::fflush(stderr);
        finished_announced = true;
        request_reference_safety_interrupt();
        return;
    }
    if (wheel_emergency) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        std::fprintf(
            stderr,
            "WHEEL_EMERGENCY_TORQUE leg=%zu torque=%.6f limit=%.6f "
            "action=passive_end\n",
            wheel_trigger_leg + 1,
            wheel_trigger_torque,
            std::max(wheel_emergency_torque,
                     wheel_resistance_torque + 0.05));
        std::fprintf(
            stderr,
            "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
            "elapsed=%.3f reason=wheel_emergency_torque\n",
            selected_legs_mask(),
            selected_joints_mask(),
            elapsed);
        std::fflush(stderr);
        finished_announced = true;
        request_reference_safety_interrupt();
        return;
    }
    bool wheel_feedback_waiting = false;
    std::size_t wheel_feedback_problem_leg = kLegCount;
    double wheel_feedback_problem_age = -1.0;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        const std::size_t wheel_index = leg * 4 + 3;
        if (!is_selected(wheel_index)) {
            continue;
        }
        if (!wheel_feedback_seen[leg]) {
            wheel_feedback_waiting = true;
            if (wheel_feedback_problem_leg == kLegCount) {
                wheel_feedback_problem_leg = leg;
            }
            continue;
        }
        const double age = now - wheel_feedback_received_at[leg];
        if (age > wheel_position_feedback_timeout) {
            wheel_feedback_problem_leg = leg;
            wheel_feedback_problem_age = age;
            break;
        }
    }
    if (wheel_feedback_problem_age >= 0.0) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        std::fprintf(
            stderr,
            "WHEEL_GROUP_FEEDBACK_LOST leg=%zu age=%.6f limit=%.6f "
            "action=passive_end\n",
            wheel_feedback_problem_leg + 1,
            wheel_feedback_problem_age,
            wheel_position_feedback_timeout);
        std::fprintf(
            stderr,
            "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
            "elapsed=%.3f reason=wheel_selected_feedback_lost\n",
            selected_legs_mask(),
            selected_joints_mask(),
            elapsed);
        std::fflush(stderr);
        finished_announced = true;
        request_reference_safety_interrupt();
        return;
    }
    if (wheel_feedback_waiting) {
        wheel_candidate_hold = true;
        if (elapsed > wheel_position_feedback_timeout) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                make_passive(units[index]);
            }
            std::fprintf(
                stderr,
                "WHEEL_GROUP_FEEDBACK_MISSING leg=%zu waited=%.6f "
                "limit=%.6f action=passive_end\n",
                wheel_feedback_problem_leg + 1,
                elapsed,
                wheel_position_feedback_timeout);
            std::fprintf(
                stderr,
                "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
                "elapsed=%.3f reason=wheel_selected_feedback_missing\n",
                selected_legs_mask(),
                selected_joints_mask(),
                elapsed);
            std::fflush(stderr);
            finished_announced = true;
            request_reference_safety_interrupt();
            return;
        }
        if (now >= next_wheel_feedback_wait_log) {
            std::fprintf(
                stderr,
                "WHEEL_GROUP_FEEDBACK_WAIT leg=%zu action=zero_all_hold\n",
                wheel_feedback_problem_leg + 1);
            std::fflush(stderr);
            next_wheel_feedback_wait_log = now + 1.0;
        }
    }
    if (wheel_group_stopping && has_selected_wheel) {
        bool all_wheels_stopped = true;
        for (std::size_t leg = 0; leg < kLegCount; ++leg) {
            const std::size_t wheel_index = leg * 4 + 3;
            if (is_selected(wheel_index) && !wheel_stop_confirmed[leg]) {
                all_wheels_stopped = false;
                break;
            }
        }
        if (all_wheels_stopped) {
            if (wheel_release_requested) {
                for (std::size_t index = 0; index < kJointCount; ++index) {
                    make_passive(units[index]);
                }
                std::fprintf(
                    stderr,
                    "WHEEL_GROUP_RELEASE_CONFIRMED elapsed=%.3f "
                    "reason=all_selected_wheels_stopped action=passive_end\n",
                    elapsed);
                std::fprintf(
                    stderr,
                    "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
                    "elapsed=%.3f reason=wheel_release_confirmed\n",
                    selected_legs_mask(),
                    selected_joints_mask(),
                    elapsed);
                std::fflush(stderr);
                finished_announced = true;
                normal_completion_pending.store(
                    true, std::memory_order_release);
                return;
            }
            wheel_group_direction = wheel_pending_direction;
            wheel_group_stopping = false;
            wheel_group_command_speed = 0.0;
            wheel_resistance_samples.fill(0);
            wheel_stop_below_since.fill(-1.0);
            wheel_stop_fresh_samples.fill(0);
            wheel_stop_confirmed.fill(false);
            std::fprintf(
                stderr,
                "WHEEL_GROUP_REVERSE direction=%d "
                "trigger=%s reason=all_selected_wheels_stopped "
                "action=ramp_resume\n",
                wheel_group_direction,
                wheel_stop_was_scheduled
                    ? "scheduled_reverse"
                    : "resistance_confirmed");
            if (wheel_stop_was_scheduled) {
                std::fprintf(
                    stderr,
                    "WHEEL_SCHEDULED_REVERSE_CONFIRMED direction=%d "
                    "reason=feedback_proven_zero_speed\n",
                    wheel_group_direction);
            }
            wheel_stop_was_scheduled = false;
            std::fflush(stderr);
        }
    }
    const double wheel_group_dt = std::clamp(
        now - wheel_group_last_update, 0.0, 0.050);
    wheel_group_last_update = now;
    const double requested_wheel_speed =
        wheel_speed_ramp ? wheel_speed_ramp_value : wheel_speed;
    const double wheel_group_target_speed =
        wheel_group_stopping || wheel_candidate_hold
            ? 0.0
            : requested_wheel_speed;
    const double wheel_speed_step = wheel_acceleration * wheel_group_dt;
    if (std::abs(wheel_group_target_speed - wheel_group_command_speed) <=
        wheel_speed_step) {
        wheel_group_command_speed = wheel_group_target_speed;
    } else {
        wheel_group_command_speed += std::copysign(
            wheel_speed_step,
            wheel_group_target_speed - wheel_group_command_speed);
    }

    for (std::size_t index = 0; index < kJointCount; ++index) {
        if (!is_selected(index)) {
            continue;
        }
        const int joint = static_cast<int>(index % 4) + 1;
        JointUnit& selected = units[index];
        const JointUnit& vendor_selected = vendor_units[index];
        const std::size_t leg = index / 4;
        if (torque_guard_enabled &&
            torque_guard.phase == TorqueGuardPhase::backoff) {
            if (joint == 4) {
                selected.position = centers[index];
                selected.velocity = 0.0F;
                selected.torque = 0.0F;
                selected.kp = 0;
                selected.kd = static_cast<std::int16_t>(wheel_kd);
                selected.control = 60;
            } else {
                const double backoff_elapsed =
                    std::max(0.0, now - torque_guard.triggered_at);
                const double backoff_travel = std::min(
                    torque_guard_backoff_distance,
                    torque_guard_backoff_speed *
                        std::max(0.005, backoff_elapsed));
                const int reverse_direction =
                    torque_guard.backoff_direction[index];
                selected.position = static_cast<float>(
                    static_cast<double>(
                        torque_guard.backoff_start_position[index]) +
                    static_cast<double>(reverse_direction) * backoff_travel);
                selected.velocity = static_cast<float>(
                    static_cast<double>(reverse_direction) *
                    torque_guard_backoff_speed);
                selected.torque = 0.0F;
                const int backoff_kp = joint == 1 ? body_kp : joint23_kp;
                const int backoff_kd = joint == 1 ? body_kd : joint23_kd;
                selected.kp = std::max<std::int16_t>(
                    vendor_selected.kp,
                    static_cast<std::int16_t>(backoff_kp));
                selected.kd = std::max<std::int16_t>(
                    vendor_selected.kd,
                    static_cast<std::int16_t>(backoff_kd));
                selected.control = 4;
            }
            continue;
        }
        const bool is_coupled_companion =
            (primary_joint == 2 && joint == 3) ||
            (primary_joint == 3 && joint == 2);
        if (hold_selected_leg_companions && is_coupled_companion) {
            selected.position = centers[index];
            selected.velocity = 0.0F;
            selected.torque = 0.0F;
            selected.kp = std::max<std::int16_t>(
                vendor_selected.kp, static_cast<std::int16_t>(joint23_kp));
            selected.kd = std::max<std::int16_t>(
                vendor_selected.kd, static_cast<std::int16_t>(joint23_kd));
            selected.control = 4;
            continue;
        }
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
            const bool wheel_pulse_on =
                !wheel_pulse ||
                std::fmod(elapsed, wheel_pulse_period) <
                    wheel_pulse_period * wheel_pulse_duty;
            const double current_wheel_speed = wheel_group_command_speed;
            if (wheel_position_servo) {
                const double mapped_actual_position =
                    wheel_position_mapped_feedback[leg];
                wheel_position_targets[leg] +=
                    static_cast<double>(wheel_group_direction) *
                    current_wheel_speed * wheel_position_dt;
                wheel_position_targets[leg] = std::clamp(
                    wheel_position_targets[leg],
                    mapped_actual_position - wheel_position_max_error,
                    mapped_actual_position + wheel_position_max_error);
                selected.position =
                    static_cast<float>(wheel_position_targets[leg]);
                selected.velocity = 0.0F;
                selected.torque = 0.0F;
                selected.kp = static_cast<std::int16_t>(
                    wheel_position_kp_by_leg[leg]);
                selected.kd =
                    static_cast<std::int16_t>(wheel_position_kd);
                selected.control = 4;
            } else {
                selected.position = centers[index];
                selected.velocity = static_cast<float>(
                    !wheel_pulse_on
                        ? 0.0
                        : static_cast<double>(wheel_group_direction) *
                              current_wheel_speed);
                selected.torque = 0.0F;
                selected.kp = 0;
                selected.kd = static_cast<std::int16_t>(
                    !wheel_pulse_on
                        ? 0
                        : (wheel_kd_ramp
                               ? wheel_kd_ramp_value
                               : (wheel_sync ? wheel_kd_by_leg[leg] : wheel_kd)));
                selected.control = 60;
            }
        } else if (limit_bounce) {
            LimitState& state = limit_states[index];
            const double actual_velocity = static_cast<double>(
                feedback_velocities[index].load(std::memory_order_relaxed));
            const double actual_torque = static_cast<double>(
                feedback_torques[index].load(std::memory_order_relaxed));
            const double actual_position = static_cast<double>(
                feedback_positions[index].load(std::memory_order_relaxed));
            const double factory_torque =
                std::abs(static_cast<double>(kCd1FactoryTorques[index]));
            const double phase_elapsed = now - state.phase_started;
            const double commanded_speed = joint == 1
                ? std::min(limit_speed, joint1_limit_speed)
                : limit_speed;
            const double max_travel = joint == 1
                ? joint1_limit_max_travel
                : joint23_limit_max_travel;
            const double lower_limit = centers[index] - max_travel;
            const double upper_limit = centers[index] + max_travel;
            const auto feedback_position_in_command_coordinates =
                [&](double feedback_position) {
                    // J2/J3 feedback and vendor command coordinates can have
                    // a large fixed offset.  Preserve that startup offset and
                    // map only the measured local displacement; copying an
                    // absolute feedback angle into a command target can cause
                    // a dangerous step on those models.
                    return hold_unselected_joints &&
                                   hold_feedback_centers_ready
                               ? static_cast<double>(centers[index]) +
                                     feedback_position -
                                     static_cast<double>(
                                         hold_feedback_centers[index])
                               : feedback_position;
                };
            const auto schedule_backoff_target = [&](double base_position) {
                state.backoff_target = std::clamp(
                    base_position +
                        static_cast<double>(state.direction) *
                            limit_backoff_distance,
                    lower_limit,
                    upper_limit);
                const double command_distance = std::abs(
                    state.backoff_target - state.command_position);
                // Starting each reversal from zero speed is intentional.  Do
                // not let an undersized operator timeout evaluate the
                // physical backoff before the bounded ramp could reach its
                // target.  The configured value remains a minimum and can
                // add an arbitrary settling margin.
                const double kinematic_seconds =
                    commanded_speed / limit_acceleration +
                    command_distance / commanded_speed;
                state.backoff_wait_seconds = std::max(
                    limit_backoff_seconds,
                    kinematic_seconds);
                state.backoff_target_ready = true;
            };
            bool at_travel_cap = false;

            if (state.phase == LimitPhase::complete) {
                make_passive(selected);
            } else {
                if (!state.command_position_ready) {
                    state.command_position = centers[index];
                    state.command_position_ready = true;
                    state.command_updated_at = now;
                }
                // Once the first multi-signal resistance sample appears,
                // hold the current target while confirmation accumulates.
                // Continuing to advance during the confirmation window would
                // turn a diagnostic probe into a sustained impact.
                const bool contact_candidate_hold =
                    state.phase == LimitPhase::approach &&
                    state.contact_samples > 0;
                const double command_dt = std::clamp(
                    now - state.command_updated_at, 0.0, 0.050);
                if (contact_candidate_hold) {
                    state.command_speed = 0.0;
                } else {
                    state.command_speed = std::min(
                        commanded_speed,
                        state.command_speed + limit_acceleration * command_dt);
                }
                const double command_step =
                    state.command_speed * command_dt;
                bool return_command_reached = false;
                double target_velocity = contact_candidate_hold
                    ? 0.0
                    : state.command_speed * state.direction;
                if (state.phase == LimitPhase::returning) {
                    const double remaining =
                        state.return_target - state.command_position;
                    if (std::abs(remaining) <= command_step) {
                        state.command_position = state.return_target;
                        return_command_reached = true;
                        state.command_speed = 0.0;
                        target_velocity = 0.0;
                    } else {
                        state.command_position +=
                            std::copysign(command_step, remaining);
                        target_velocity =
                            std::copysign(state.command_speed, remaining);
                    }
                } else if (state.phase == LimitPhase::backoff) {
                    if (!state.backoff_target_ready) {
                        schedule_backoff_target(state.command_position);
                    }
                    const double remaining =
                        state.backoff_target - state.command_position;
                    if (std::abs(remaining) <= command_step) {
                        state.command_position = state.backoff_target;
                        state.command_speed = 0.0;
                        target_velocity = 0.0;
                    } else {
                        state.command_position +=
                            std::copysign(command_step, remaining);
                        target_velocity =
                            std::copysign(state.command_speed, remaining);
                    }
                } else {
                    const double requested_position =
                        state.command_position + command_step * state.direction;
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
                    const double mapped_actual_position =
                        feedback_position_in_command_coordinates(
                            actual_position);
                    const double return_error = std::abs(
                        mapped_actual_position - state.return_target);
                    const double return_speed_limit = std::max(
                        limit_stall_velocity, commanded_speed * 0.50);
                    const bool return_feedback_reached =
                        return_command_reached &&
                        return_error <= std::max(limit_tracking_error, 0.01) &&
                        std::abs(actual_velocity) <= return_speed_limit;
                    const bool return_resistance =
                        std::abs(actual_torque) >= std::max(
                            limit_torque_confirm_nm,
                            factory_torque * limit_return_abort_torque_ratio) &&
                        std::abs(actual_velocity) <= return_speed_limit;
                    if (return_feedback_reached) {
                        make_passive(selected);
                        state.phase = LimitPhase::complete;
                        std::fprintf(
                            stderr,
                            "LIMIT_SCAN_COMPLETE leg=%zu joint=%d hits=%d "
                            "return_target=%.5f actual=%.5f "
                            "mapped_actual=%.5f error=%.5f "
                            "reason=midpoint_feedback_confirmed action=passive\n",
                            index / 4 + 1,
                            joint,
                            state.limit_hits,
                            state.return_target,
                            actual_position,
                            mapped_actual_position,
                            return_error);
                        std::fflush(stderr);
                    } else if (return_resistance ||
                               phase_elapsed >= limit_return_seconds) {
                        for (std::size_t unit_index = 0;
                             unit_index < kJointCount;
                             ++unit_index) {
                            make_passive(units[unit_index]);
                        }
                        std::fprintf(
                            stderr,
                            "LIMIT_SCAN_ABORT leg=%zu joint=%d hits=%d "
                            "reason=%s return_target=%.5f actual=%.5f "
                            "mapped_actual=%.5f error=%.5f torque=%.5f "
                            "action=passive_end\n",
                            index / 4 + 1,
                            joint,
                            state.limit_hits,
                            return_resistance
                                ? "return_resistance"
                                : "return_timeout",
                            state.return_target,
                            actual_position,
                            mapped_actual_position,
                            return_error,
                            actual_torque);
                        std::fprintf(
                            stderr,
                            "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
                            "elapsed=%.3f reason=limit_return_unconfirmed\n",
                            selected_legs_mask(),
                            selected_joints_mask(),
                            elapsed);
                        std::fflush(stderr);
                        finished_announced = true;
                        request_reference_safety_interrupt();
                        return;
                    }
                } else if (state.phase == LimitPhase::backoff) {
                    if (phase_elapsed >= state.backoff_wait_seconds) {
                        if (state.backoff_requires_confirmation) {
                            const double reverse_travel =
                                (actual_position - state.contact_position) *
                                static_cast<double>(state.direction);
                            const double required_travel =
                                0.8 * limit_backoff_distance;
                            const double tracking_error = std::abs(
                                state.command_position -
                                feedback_position_in_command_coordinates(
                                    actual_position));
                            const bool backoff_command_reached =
                                state.backoff_target_ready &&
                                std::abs(
                                    state.command_position -
                                    state.backoff_target) <= 1.0e-6;
                            const bool resistance_relieved =
                                std::abs(actual_torque) < limit_torque_confirm_nm &&
                                tracking_error <=
                                    std::max(limit_tracking_error, 0.01);
                            if (reverse_travel < required_travel ||
                                !resistance_relieved ||
                                !backoff_command_reached) {
                                for (std::size_t unit_index = 0;
                                     unit_index < kJointCount;
                                     ++unit_index) {
                                    make_passive(units[unit_index]);
                                }
                                std::fprintf(
                                    stderr,
                                    "LIMIT_SCAN_ABORT leg=%zu joint=%d hits=%d "
                                    "reason=backoff_not_confirmed "
                                    "reverse_travel=%.5f required=%.5f "
                                    "backoff_target=%.5f command=%.5f "
                                    "command_reached=%d "
                                    "wait=%.3f elapsed=%.3f "
                                    "torque=%.5f tracking_error=%.5f "
                                    "action=passive_end\n",
                                    index / 4 + 1,
                                    joint,
                                    state.limit_hits,
                                    reverse_travel,
                                    required_travel,
                                    state.backoff_target,
                                    state.command_position,
                                    backoff_command_reached ? 1 : 0,
                                    state.backoff_wait_seconds,
                                    phase_elapsed,
                                    actual_torque,
                                    tracking_error);
                                std::fprintf(
                                    stderr,
                                    "ISOLATED_MOTION_END legs_mask=%d "
                                    "joints_mask=%d elapsed=%.3f "
                                    "reason=limit_backoff_unconfirmed\n",
                                    selected_legs_mask(),
                                    selected_joints_mask(),
                                    elapsed);
                                std::fflush(stderr);
                                finished_announced = true;
                                request_reference_safety_interrupt();
                                return;
                            }
                            if (state.backoff_is_limit_contact) {
                                std::fprintf(
                                    stderr,
                                    "LIMIT_BACKOFF_CONFIRMED leg=%zu joint=%d "
                                    "reverse_travel=%.5f required=%.5f "
                                    "backoff_target=%.5f command=%.5f "
                                    "torque=%.5f tracking_error=%.5f\n",
                                    index / 4 + 1,
                                    joint,
                                    reverse_travel,
                                    required_travel,
                                    state.backoff_target,
                                    state.command_position,
                                    actual_torque,
                                    tracking_error);
                            } else {
                                std::fprintf(
                                    stderr,
                                    "OBSTACLE_BACKOFF_CONFIRMED leg=%zu joint=%d "
                                    "reverse_travel=%.5f required=%.5f "
                                    "backoff_target=%.5f command=%.5f "
                                    "torque=%.5f tracking_error=%.5f\n",
                                    index / 4 + 1,
                                    joint,
                                    reverse_travel,
                                    required_travel,
                                    state.backoff_target,
                                    state.command_position,
                                    actual_torque,
                                    tracking_error);
                            }
                            std::fflush(stderr);
                            state.backoff_requires_confirmation = false;
                            state.backoff_is_limit_contact = false;
                        }
                        state.backoff_target_ready = false;
                        state.phase = LimitPhase::approach;
                        state.phase_started = now;
                        reset_limit_baseline(state);
                    }
                } else {
                    const double resistance = std::abs(actual_torque);
                    const double tracking_error = std::abs(
                        state.command_position -
                        feedback_position_in_command_coordinates(
                            actual_position));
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
                        torque_jump_threshold = std::max(
                            torque_jump_threshold,
                            limit_torque_rise_nm);
                        const bool contact =
                            resistance >= limit_torque_confirm_nm &&
                            torque_jump >= torque_jump_threshold &&
                            std::abs(actual_velocity) <= allowed_velocity &&
                            tracking_error >= limit_tracking_error;
                        state.contact_samples =
                            contact ? state.contact_samples + 1 : 0;
                        if (!contact) {
                            state.resistance_baseline += limit_baseline_alpha *
                                (resistance - state.resistance_baseline);
                        }
                    }
                    if (state.contact_samples >= limit_contact_frames) {
                        const double command_travel_from_center = std::abs(
                            state.command_position - centers[index]);
                        const double actual_travel_from_center =
                            hold_unselected_joints &&
                                    hold_feedback_centers_ready
                                ? std::abs(
                                      actual_position -
                                      static_cast<double>(
                                          hold_feedback_centers[index]))
                                : command_travel_from_center;
                        const double contact_edge_window = std::max(
                            limit_backoff_distance,
                            std::max(0.01, max_travel * 0.10));
                        const double minimum_limit_travel = std::max(
                            max_travel * 0.50,
                            max_travel - contact_edge_window);
                        const bool near_search_edge =
                            command_travel_from_center >= minimum_limit_travel &&
                            actual_travel_from_center >= minimum_limit_travel;
                        state.contact_position = actual_position;
                        const double mapped_contact_command =
                            feedback_position_in_command_coordinates(
                                actual_position);
                        state.phase_started = now;
                        if (!near_search_edge) {
                            // Torque alone cannot distinguish a fixture or
                            // cable from a mechanical endpoint.  An early
                            // resistance event must reverse and unload, but it
                            // must never consume a limit hit.
                            state.direction = -state.direction;
                            state.phase = LimitPhase::backoff;
                            state.command_speed = 0.0;
                            schedule_backoff_target(mapped_contact_command);
                            state.backoff_requires_confirmation = true;
                            state.backoff_is_limit_contact = false;
                            selected.position = static_cast<float>(
                                state.command_position);
                            selected.velocity = 0.0F;
                            std::fprintf(
                                stderr,
                                "OBSTACLE_REVERSE leg=%zu joint=%d "
                                "position=%.5f command_target=%.5f "
                                "command_travel_from_center=%.5f "
                                "actual_travel_from_center=%.5f "
                                "minimum_limit_travel=%.5f resistance=%.4f "
                                "baseline=%.4f next_direction=%d "
                                "backoff_target=%.5f wait=%.3f "
                                "action=zero_then_accelerated_backoff "
                                "limit_hit_consumed=0\n",
                                index / 4 + 1,
                                joint,
                                actual_position,
                                state.command_position,
                                command_travel_from_center,
                                actual_travel_from_center,
                                minimum_limit_travel,
                                resistance,
                                state.resistance_baseline,
                                state.direction,
                                state.backoff_target,
                                state.backoff_wait_seconds);
                            std::fflush(stderr);
                            reset_limit_baseline(state);
                            continue;
                        }
                        const std::size_t contact_side =
                            state.direction > 0 ? 1U : 0U;
                        state.contact_actual_positions[contact_side] =
                            actual_position;
                        state.contact_command_positions[contact_side] =
                            mapped_contact_command;
                        state.contact_side_valid[contact_side] = true;
                        ++state.limit_hits;
                        std::fprintf(
                            stderr,
                            "LIMIT_CONTACT leg=%zu joint=%d hit=%d "
                            "position=%.5f command_target=%.5f velocity=%.4f "
                            "command_speed=%.4f "
                            "resistance=%.4f baseline=%.4f jump=%.4f "
                            "jump_threshold=%.4f factory_torque=%.2f direction=%d "
                            "tracking_error=%.5f tracking_threshold=%.5f "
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
                            state.direction,
                            tracking_error,
                            limit_tracking_error);
                        if (state.limit_hits >= limit_max_hits) {
                            if (!state.contact_side_valid[0] ||
                                !state.contact_side_valid[1]) {
                                for (std::size_t unit_index = 0;
                                     unit_index < kJointCount;
                                     ++unit_index) {
                                    make_passive(units[unit_index]);
                                }
                                std::fprintf(
                                    stderr,
                                    "LIMIT_SCAN_ABORT leg=%zu joint=%d hits=%d "
                                    "reason=both_contact_sides_not_proven "
                                    "action=passive_end\n",
                                    index / 4 + 1,
                                    joint,
                                    state.limit_hits);
                                std::fprintf(
                                    stderr,
                                    "ISOLATED_MOTION_END legs_mask=%d "
                                    "joints_mask=%d elapsed=%.3f "
                                    "reason=limit_contact_sides_unproven\n",
                                    selected_legs_mask(),
                                    selected_joints_mask(),
                                    elapsed);
                                std::fflush(stderr);
                                finished_announced = true;
                                request_reference_safety_interrupt();
                                return;
                            }
                            state.return_target = 0.5 * (
                                state.contact_command_positions[0] +
                                state.contact_command_positions[1]);
                            state.phase = LimitPhase::returning;
                            state.command_speed = 0.0;
                            state.backoff_target_ready = false;
                            state.backoff_requires_confirmation = false;
                            state.backoff_is_limit_contact = false;
                            reset_limit_baseline(state);
                            selected.position = static_cast<float>(
                                state.command_position);
                            selected.velocity = 0.0F;
                            std::fprintf(
                                stderr,
                                "LIMIT_SCAN_RETURN leg=%zu joint=%d hits=%d "
                                "contact_actual=(%.5f,%.5f) "
                                "contact_commands=(%.5f,%.5f) "
                                "return_target=%.5f "
                                "action=same_cycle_return_to_midpoint\n",
                                index / 4 + 1,
                                joint,
                                state.limit_hits,
                                state.contact_actual_positions[0],
                                state.contact_actual_positions[1],
                                state.contact_command_positions[0],
                                state.contact_command_positions[1],
                                state.return_target);
                        } else {
                            state.direction = -state.direction;
                            state.phase = LimitPhase::backoff;
                            state.command_speed = 0.0;
                            schedule_backoff_target(mapped_contact_command);
                            state.backoff_requires_confirmation = true;
                            state.backoff_is_limit_contact = true;
                            reset_limit_baseline(state);
                            selected.position = static_cast<float>(
                                state.command_position);
                            selected.velocity = 0.0F;
                            std::fprintf(
                                stderr,
                                "LIMIT_REBOUND leg=%zu joint=%d hits=%d "
                                "next_direction=%d "
                                "backoff_target=%.5f wait=%.3f "
                                "action=zero_then_accelerated_backoff\n",
                                index / 4 + 1,
                                joint,
                                state.limit_hits,
                                state.direction,
                                state.backoff_target,
                                state.backoff_wait_seconds);
                        }
                        std::fflush(stderr);
                    } else if (at_travel_cap) {
                        state.direction = -state.direction;
                        state.phase = LimitPhase::backoff;
                        state.phase_started = now;
                        state.command_speed = 0.0;
                        schedule_backoff_target(state.command_position);
                        state.backoff_requires_confirmation = false;
                        state.backoff_is_limit_contact = false;
                        reset_limit_baseline(state);
                        std::fprintf(
                            stderr,
                            "LIMIT_SEARCH_REVERSE leg=%zu joint=%d "
                            "reason=software_travel_cap target=%.5f "
                            "next_direction=%d backoff_target=%.5f "
                            "wait=%.3f\n",
                            index / 4 + 1,
                            joint,
                            state.command_position,
                            state.direction,
                            state.backoff_target,
                            state.backoff_wait_seconds);
                        std::fflush(stderr);
                    } else if (phase_elapsed >= limit_approach_seconds) {
                        state.direction = -state.direction;
                        state.phase = LimitPhase::backoff;
                        state.phase_started = now;
                        state.command_speed = 0.0;
                        schedule_backoff_target(state.command_position);
                        state.backoff_requires_confirmation = false;
                        state.backoff_is_limit_contact = false;
                        reset_limit_baseline(state);
                        std::fprintf(
                            stderr,
                            "LIMIT_SEARCH_REVERSE leg=%zu joint=%d "
                            "reason=no_contact next_direction=%d "
                            "backoff_target=%.5f wait=%.3f\n",
                            index / 4 + 1,
                            joint,
                            state.direction,
                            state.backoff_target,
                            state.backoff_wait_seconds);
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
            const double torque_direction =
                kCd1FactoryTorques[index] < 0.0F ? -1.0 : 1.0;
            selected.torque = static_cast<float>(
                torque_direction * body_torque_ff);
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
                float factory_position = vendor_selected.position;
                float factory_velocity = vendor_selected.velocity;
                float factory_torque = vendor_selected.torque;
                if (factory_j23_reverse) {
                    factory_position = -factory_position;
                    factory_velocity = -factory_velocity;
                    factory_torque = -factory_torque;
                }
                // Scale both J2 and J3 around their captured vendor centers
                // with the same factor.  This preserves their paired geometry
                // while limiting travel; gains and sustained drive capability
                // remain unchanged.
                factory_position = static_cast<float>(
                    static_cast<double>(centers[index]) +
                    factory_j23_range_scale *
                        static_cast<double>(
                            factory_position - centers[index]));
                factory_velocity = static_cast<float>(
                    factory_j23_range_scale *
                    static_cast<double>(factory_velocity));
                if (trajectory_blend_seconds > 0.0 &&
                    elapsed < trajectory_blend_seconds) {
                    // Keep the final high-output gains, but join the vendor
                    // J2/J3 trajectory from the already-held center without a
                    // position, velocity, or feed-forward step.  The quintic
                    // blend has zero first derivative at both ends.
                    const double progress = std::clamp(
                        elapsed / trajectory_blend_seconds, 0.0, 1.0);
                    const double blend =
                        progress * progress * progress *
                        (progress * (progress * 6.0 - 15.0) + 10.0);
                    const double blend_rate =
                        30.0 * progress * progress *
                        (progress - 1.0) * (progress - 1.0) /
                        trajectory_blend_seconds;
                    const double position_delta =
                        static_cast<double>(factory_position - centers[index]);
                    selected.position = static_cast<float>(
                        static_cast<double>(centers[index]) +
                        blend * position_delta);
                    selected.velocity = static_cast<float>(
                        blend * static_cast<double>(factory_velocity) +
                        blend_rate * position_delta);
                    selected.torque =
                        static_cast<float>(blend * factory_torque);
                } else {
                    selected.position = factory_position;
                    selected.velocity = factory_velocity;
                    selected.torque = factory_torque;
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

    static double next_safe_range_log = 0.0;
    if (calibrated_safe_ranges) {
        const std::uint32_t valid_mask =
            feedback_valid_mask.load(std::memory_order_acquire);
        std::size_t boundary_index = kJointCount;
        double boundary_actual = 0.0;
        double boundary_velocity = 0.0;
        const char* boundary_side = "";
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (!is_selected(index) || index % 4 == 3) {
                continue;
            }
            const std::size_t joint = index % 4;
            const double requested =
                static_cast<double>(units[index].position);
            const double clamped = std::clamp(
                requested,
                safe_command_min[joint],
                safe_command_max[joint]);
            if (clamped != requested) {
                units[index].position = static_cast<float>(clamped);
                const bool pushes_below =
                    requested < safe_command_min[joint] &&
                    units[index].velocity < 0.0F;
                const bool pushes_above =
                    requested > safe_command_max[joint] &&
                    units[index].velocity > 0.0F;
                if (pushes_below || pushes_above) {
                    units[index].velocity = 0.0F;
                }
                if (now >= next_safe_range_log) {
                    std::fprintf(
                        stderr,
                        "CALIBRATED_COMMAND_CLAMP leg=%zu joint=%zu "
                        "requested=%.6f clamped=%.6f safe=(%.6f,%.6f)\n",
                        index / 4 + 1,
                        joint + 1,
                        requested,
                        clamped,
                        safe_command_min[joint],
                        safe_command_max[joint]);
                    next_safe_range_log = now + 0.25;
                }
            }
            if ((valid_mask & (1U << index)) == 0) {
                continue;
            }
            const double actual = static_cast<double>(
                feedback_positions[index].load(std::memory_order_relaxed));
            const double actual_velocity = static_cast<double>(
                feedback_velocities[index].load(std::memory_order_relaxed));
            const bool outward_low =
                actual <= safe_actual_min[joint] && actual_velocity < 0.0;
            const bool outward_high =
                actual >= safe_actual_max[joint] && actual_velocity > 0.0;
            if (boundary_index == kJointCount &&
                (outward_low || outward_high)) {
                boundary_index = index;
                boundary_actual = actual;
                boundary_velocity = actual_velocity;
                boundary_side = outward_low ? "low" : "high";
            }
        }
        if (boundary_index != kJointCount &&
            torque_guard.phase == TorqueGuardPhase::monitoring) {
            torque_guard.phase = TorqueGuardPhase::backoff;
            torque_guard.trigger_index = boundary_index;
            torque_guard.trigger_torque = std::abs(static_cast<double>(
                feedback_torques[boundary_index].load(
                    std::memory_order_relaxed)));
            torque_guard.triggered_at = now;
            torque_guard.calibrated_safe_boundary = true;
            const double immediate_step = std::min(
                torque_guard_backoff_distance,
                torque_guard_backoff_speed * 0.005);
            for (std::size_t candidate = 0;
                 candidate < kJointCount;
                 ++candidate) {
                if (!is_selected(candidate) || candidate % 4 == 3) {
                    continue;
                }
                torque_guard.backoff_start_position[candidate] =
                    units[candidate].position;
                double command_velocity =
                    static_cast<double>(units[candidate].velocity);
                if (std::abs(command_velocity) < 0.0001 &&
                    candidate == boundary_index) {
                    command_velocity = boundary_velocity;
                }
                const int motion_direction =
                    command_velocity > 0.0001
                        ? 1
                        : (command_velocity < -0.0001 ? -1 : 0);
                const int reverse_direction =
                    motion_direction == 0 ? 0 : -motion_direction;
                torque_guard.backoff_direction[candidate] =
                    reverse_direction;
                const std::size_t joint = candidate % 4;
                units[candidate].position = static_cast<float>(std::clamp(
                    static_cast<double>(
                        torque_guard.backoff_start_position[candidate]) +
                        static_cast<double>(reverse_direction) *
                            immediate_step,
                    safe_command_min[joint],
                    safe_command_max[joint]));
                units[candidate].velocity = static_cast<float>(
                    static_cast<double>(reverse_direction) *
                    torque_guard_backoff_speed);
                units[candidate].torque = 0.0F;
                const int backoff_kp =
                    joint == 0 ? body_kp : joint23_kp;
                const int backoff_kd =
                    joint == 0 ? body_kd : joint23_kd;
                units[candidate].kp = std::max<std::int16_t>(
                    vendor_units[candidate].kp,
                    static_cast<std::int16_t>(backoff_kp));
                units[candidate].kd = std::max<std::int16_t>(
                    vendor_units[candidate].kd,
                    static_cast<std::int16_t>(backoff_kd));
                units[candidate].control = 4;
            }
            std::fprintf(
                stderr,
                "CALIBRATED_SAFE_CONTACT leg=%zu joint=%zu side=%s "
                "actual=%.6f actual_velocity=%.6f "
                "safe=(%.6f,%.6f) "
                "action=same_cycle_reverse_backoff\n",
                boundary_index / 4 + 1,
                boundary_index % 4 + 1,
                boundary_side,
                boundary_actual,
                boundary_velocity,
                safe_actual_min[boundary_index % 4],
                safe_actual_max[boundary_index % 4]);
            std::fflush(stderr);
        }
    }

    if (torque_guard_enabled &&
        torque_guard.phase == TorqueGuardPhase::monitoring) {
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (!is_selected(index) || index % 4 == 3) {
                continue;
            }
            torque_guard.last_command_position[index] = units[index].position;
            torque_guard.last_command_velocity[index] = units[index].velocity;
            if (std::abs(static_cast<double>(units[index].velocity)) >= 0.0001) {
                torque_guard.last_motion_direction[index] =
                    units[index].velocity > 0.0F ? 1 : -1;
            }
            torque_guard.command_ready[index] = true;
        }
    } else if (
        torque_guard_enabled &&
        torque_guard.phase == TorqueGuardPhase::backoff) {
        const double backoff_elapsed =
            std::max(0.0, now - torque_guard.triggered_at);
        const double full_backoff_seconds =
            torque_guard_backoff_distance / torque_guard_backoff_speed;
        bool torque_released = true;
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (!is_selected(index) || index % 4 == 3) {
                continue;
            }
            const double torque = std::abs(static_cast<double>(
                feedback_torques[index].load(std::memory_order_relaxed)));
            if (torque > torque_guard_release_nm) {
                torque_released = false;
                break;
            }
        }
        const bool completed_backoff =
            backoff_elapsed >= full_backoff_seconds && torque_released;
        const bool forced_passive =
            backoff_elapsed >= torque_guard_backoff_timeout;
        if (completed_backoff || forced_passive) {
            for (std::size_t index = 0; index < kJointCount; ++index) {
                make_passive(units[index]);
            }
            torque_guard.phase = TorqueGuardPhase::released;
            std::fprintf(
                stderr,
                "TORQUE_LIMIT_RELEASED leg=%zu joint=%zu elapsed=%.3f "
                "trigger_torque=%.3f release_threshold=%.3f "
                "trigger_source=%s reason=%s "
                "action=passive_end\n",
                torque_guard.trigger_index / 4 + 1,
                torque_guard.trigger_index % 4 + 1,
                elapsed,
                torque_guard.trigger_torque,
                torque_guard_release_nm,
                torque_guard.calibrated_safe_boundary
                    ? "calibrated_safe_boundary"
                    : "torque",
                completed_backoff ? "backoff_complete"
                                  : "backoff_timeout");
            std::fprintf(
                stderr,
                "ISOLATED_MOTION_END legs_mask=%d joints_mask=%d "
                "elapsed=%.1f reason=torque_guard\n",
                selected_legs_mask(),
                selected_joints_mask(),
                elapsed);
            std::fflush(stderr);
            finished_announced = true;
            request_reference_safety_interrupt();
            return;
        }
    }

    if (limit_bounce) {
        bool has_body_joint = false;
        bool all_body_limits_complete = true;
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if (!is_selected(index) || index % 4 == 3) {
                continue;
            }
            const int joint = static_cast<int>(index % 4) + 1;
            const bool is_held_coupled_companion =
                hold_selected_leg_companions &&
                ((primary_joint == 2 && joint == 3) ||
                 (primary_joint == 3 && joint == 2));
            if (is_held_coupled_companion) {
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
            normal_completion_pending.store(
                true, std::memory_order_release);
            return;
        }
    }

    if (wheel_position_servo && now >= next_wheel_position_log) {
        const std::uint32_t valid_mask =
            feedback_valid_mask.load(std::memory_order_acquire);
        for (std::size_t leg = 0; leg < kLegCount; ++leg) {
            const std::size_t index = leg * 4 + 3;
            if (!is_selected(index)) {
                continue;
            }
            std::fprintf(
                stderr,
                "WHEEL_POSITION_SAMPLE elapsed=%.3f leg=%zu "
                "target=%.6f actual=%.6f mapped_actual=%.6f "
                "velocity=%.6f torque=%.6f "
                "kp=%d kd=%d feedback_valid=%d "
                "group_direction=%d group_speed=%.6f group_stopping=%d "
                "resistance_samples=%d stop_confirmed=%d "
                "feedback_seen=%d feedback_generation=%llu "
                "feedback_age=%.6f\n",
                elapsed,
                leg + 1,
                wheel_position_targets[leg],
                static_cast<double>(
                    feedback_positions[index].load(
                        std::memory_order_relaxed)),
                wheel_position_mapped_feedback[leg],
                static_cast<double>(
                    feedback_velocities[index].load(
                        std::memory_order_relaxed)),
                static_cast<double>(
                    feedback_torques[index].load(
                        std::memory_order_relaxed)),
                wheel_position_kp_by_leg[leg],
                wheel_position_kd,
                (valid_mask & (1U << index)) != 0 ? 1 : 0,
                wheel_group_direction,
                wheel_group_command_speed,
                wheel_group_stopping ? 1 : 0,
                wheel_resistance_samples[leg],
                wheel_stop_confirmed[leg] ? 1 : 0,
                wheel_feedback_seen[leg] ? 1 : 0,
                static_cast<unsigned long long>(
                    wheel_last_feedback_generation[leg]),
                wheel_feedback_received_at[leg] < 0.0
                    ? -1.0
                    : now - wheel_feedback_received_at[leg]);
        }
        std::fflush(stderr);
        next_wheel_position_log = now + 0.25;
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

__attribute__((constructor)) void cd1_factory_isolator_loaded() {
    std::fprintf(
        stderr,
        "ISOLATOR_LIBRARY_LOADED pid=%ld\n",
        static_cast<long>(::getpid()));
    std::fflush(stderr);
}

extern "C" ssize_t sendto(
    int socket,
    const void* buffer,
    std::size_t length,
    int flags,
    const sockaddr* destination,
    socklen_t destination_length) {
    static std::atomic<bool> hook_announced{false};
    static std::atomic<bool> exclusive_handshake_replay_failed{false};
    static std::atomic<bool> exclusive_handshake_failure_signalled{false};
    static std::atomic<bool> invalid_joint_command_latched{false};
    static std::atomic<bool> invalid_joint_command_signalled{false};
    if (!hook_announced.exchange(true, std::memory_order_acq_rel)) {
        const auto* bytes = static_cast<const std::uint8_t*>(buffer);
        std::fprintf(
            stderr,
            "ISOLATOR_SENDTO_HOOK pid=%ld first_size=%zu "
            "header=%02x%02x%02x%02x "
            "capability=CONTROL60_ALWAYS_ACTIVE,"
            "COMMAND_FRAME_CHECKSUM_FAIL_CLOSED,"
            "REFERENCE_SAFETY_INTERRUPT\n",
            static_cast<long>(::getpid()),
            length,
            bytes != nullptr && length > 12
                ? static_cast<unsigned int>(bytes[12]) : 0U,
            bytes != nullptr && length > 13
                ? static_cast<unsigned int>(bytes[13]) : 0U,
            bytes != nullptr && length > 14
                ? static_cast<unsigned int>(bytes[14]) : 0U,
            bytes != nullptr && length > 15
                ? static_cast<unsigned int>(bytes[15]) : 0U);
        std::fflush(stderr);
    }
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
    if (!joint_command_checksum_valid(original)) {
        invalid_joint_command_latched.store(true, std::memory_order_release);
        auto* units = reinterpret_cast<JointUnit*>(
            rewritten.data() + kUnitOffset);
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        write_u16(
            rewritten.data() + 22,
            byte_sum(
                rewritten.data() + kUnitOffset,
                kUnitSize * kJointCount));
        const ssize_t passive_result = dry_run
            ? static_cast<ssize_t>(length)
            : function(
                  socket,
                  rewritten.data(),
                  length,
                  flags,
                  destination,
                  destination_length);
        if (!invalid_joint_command_signalled.exchange(
                true, std::memory_order_acq_rel)) {
            std::fprintf(
                stderr,
                "COMMAND_FRAME_CHECKSUM_FAIL_CLOSED "
                "passive_frame_sent=%d dry_run=%d signal=SIGINT\n",
                !dry_run &&
                        passive_result == static_cast<ssize_t>(length)
                    ? 1
                    : 0,
                dry_run ? 1 : 0);
            std::fflush(stderr);
            ::raise(SIGINT);
        }
        // The corrupt frame itself is converted to passive before signaling.
        // If the vendor catches SIGINT, the process-wide latch below keeps
        // every later command passive for the rest of this process lifetime.
        return passive_result;
    }
    if (invalid_joint_command_latched.load(std::memory_order_acquire)) {
        auto* units = reinterpret_cast<JointUnit*>(
            rewritten.data() + kUnitOffset);
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
        write_u16(
            rewritten.data() + 22,
            byte_sum(
                rewritten.data() + kUnitOffset,
                kUnitSize * kJointCount));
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
    const bool original_was_active = frame_has_active_control(original);
    if (original_was_active && !fixture_environment_authorized()) {
        static std::atomic<bool> refused{false};
        if (!refused.exchange(true, std::memory_order_acq_rel)) {
            std::fprintf(
                stderr,
                "TEST_ENVIRONMENT_REFUSED reference_mode=%d mode=%d acknowledged=%d "
                "joints_mask=%d action=interrupt_before_active_frame\n",
                reference_runtime_mode(),
                fixture_mode(),
                env_integer_strict("CD1_FIXTURE_ACKNOWLEDGED", 0, 0, 1),
                selected_joints_mask());
            std::fflush(stderr);
        }
        ::raise(SIGINT);
        return static_cast<ssize_t>(length);
    }
    if (original_was_active && reference_runtime_requested()) {
        static std::atomic<bool> accepted{false};
        if (!accepted.exchange(true, std::memory_order_acq_rel)) {
            std::fprintf(
                stderr,
                "TEST_ENVIRONMENT_ACCEPTED mode=%d joints_mask=%d "
                "operator_acknowledged=1\n",
                fixture_mode(),
                selected_joints_mask());
            std::fflush(stderr);
        }
    }
    bool replay_initialization = false;
    bool initialization_complete = false;
    {
        std::lock_guard<std::mutex> lock(rewrite_mutex);
        if (!original_was_active) {
            cache_initialization_frame(original);
        }
        rewrite_active_frame(rewritten.data());
        static const bool replay_after_gate =
            env_integer(
                "CD1_REPLAY_HANDSHAKE_AFTER_GATE", 0, 0, 1) != 0;
        if (original_was_active && replay_after_gate &&
            !exclusive_initialization_replayed &&
            exclusive_control_gate_open()) {
            replay_initialization = true;
            initialization_complete = std::all_of(
                cached_initialization_valid.begin(),
                cached_initialization_valid.end(),
                [](bool valid) { return valid; });
            exclusive_initialization_replayed = true;
        }
    }
    if (replay_initialization) {
        if (!initialization_complete) {
            auto* units = reinterpret_cast<JointUnit*>(
                rewritten.data() + kUnitOffset);
            for (std::size_t index = 0; index < kJointCount; ++index) {
                make_passive(units[index]);
            }
            exclusive_handshake_replay_failed.store(
                true, std::memory_order_release);
            std::fprintf(
                stderr,
                "EXCLUSIVE_HANDSHAKE_REPLAY_FAILED "
                "reason=missing_initialization_frame active_frame=passive\n");
            std::fflush(stderr);
        } else if (dry_run) {
            std::fprintf(
                stderr,
                "EXCLUSIVE_HANDSHAKE_REPLAY_DRY_RUN controls=1,17,2\n");
            std::fflush(stderr);
        } else {
            bool replay_ok = true;
            for (std::size_t index = 0;
                 index < cached_initialization_frames.size();
                 ++index) {
                const auto& initialization =
                    cached_initialization_frames[index];
                const ssize_t sent = function(
                    socket,
                    initialization.data(),
                    initialization.size(),
                    flags,
                    destination,
                    destination_length);
                if (sent != static_cast<ssize_t>(initialization.size())) {
                    replay_ok = false;
                    break;
                }
                ::usleep(10000);
            }
            if (replay_ok) {
                std::fprintf(
                    stderr,
                    "EXCLUSIVE_HANDSHAKE_REPLAY controls=1,17,2 "
                    "after_motion_master_pause=1\n");
            } else {
                auto* units = reinterpret_cast<JointUnit*>(
                    rewritten.data() + kUnitOffset);
                for (std::size_t index = 0; index < kJointCount; ++index) {
                    make_passive(units[index]);
                }
                exclusive_handshake_replay_failed.store(
                    true, std::memory_order_release);
                std::fprintf(
                    stderr,
                    "EXCLUSIVE_HANDSHAKE_REPLAY_FAILED "
                    "reason=sendto active_frame=passive errno=%d\n",
                    errno);
            }
            std::fflush(stderr);
        }
    }
    if (exclusive_handshake_replay_failed.load(std::memory_order_acquire)) {
        // A one-shot initialization replay failure must latch for the life of
        // this vendor process.  Otherwise the next active frame would skip
        // replay (the attempt is already marked complete) and could move the
        // robot despite the failed handoff.  Keep every later frame passive.
        auto* units = reinterpret_cast<JointUnit*>(
            rewritten.data() + kUnitOffset);
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
    }
    if (reference_safety_interrupt_latched.load(
            std::memory_order_acquire)) {
        auto* units = reinterpret_cast<JointUnit*>(
            rewritten.data() + kUnitOffset);
        for (std::size_t index = 0; index < kJointCount; ++index) {
            make_passive(units[index]);
        }
    }
    write_u16(
        rewritten.data() + 22,
        byte_sum(rewritten.data() + kUnitOffset, kUnitSize * kJointCount));
    static const int active_command_burst =
        env_integer("CD1_ACTIVE_COMMAND_BURST", 1, 1, 20);
    const bool final_passive_frame =
        reference_safety_interrupt_latched.load(std::memory_order_acquire) ||
        normal_completion_pending.load(std::memory_order_acquire) ||
        exclusive_handshake_replay_failed.load(std::memory_order_acquire);
    const int burst_count =
        original_was_active && !final_passive_frame
            ? active_command_burst
            : 1;
    static std::atomic<bool> burst_announced{false};
    if (burst_count > 1 &&
        !burst_announced.exchange(true, std::memory_order_acq_rel)) {
        std::fprintf(
            stderr,
            "ISOLATOR_ACTIVE_COMMAND_BURST count=%d selected_only=1\n",
            burst_count);
        std::fflush(stderr);
    }
    ssize_t result = dry_run ? static_cast<ssize_t>(length) : -1;
    if (!dry_run) {
        for (int burst = 0; burst < burst_count; ++burst) {
            result = function(
                socket,
                rewritten.data(),
                length,
                flags,
                destination,
                destination_length);
            if (result != static_cast<ssize_t>(length)) {
                break;
            }
        }
    }
    if (exclusive_handshake_replay_failed.load(
            std::memory_order_acquire) &&
        !exclusive_handshake_failure_signalled.exchange(
            true, std::memory_order_acq_rel)) {
        std::fprintf(
            stderr,
            "EXCLUSIVE_HANDSHAKE_REPLAY_ABORT passive_frame_sent=%d "
            "signal=SIGINT\n",
            result == static_cast<ssize_t>(length) ? 1 : 0);
        std::fflush(stderr);
        // Signal only after attempting the passive frame.  If the vendor
        // catches SIGINT, the latched branch above still prevents all future
        // active output until the outer owned timeout cleans up.
        ::raise(SIGINT);
    }
    if (reference_safety_interrupt_pending.exchange(
            false, std::memory_order_acq_rel)) {
        std::fprintf(
            stderr,
            "REFERENCE_SAFETY_INTERRUPT passive_frame_sent=%d "
            "dry_run=%d signal=SIGINT\n",
            !dry_run && result == static_cast<ssize_t>(length) ? 1 : 0,
            dry_run ? 1 : 0);
        std::fflush(stderr);
        // Detailed failure markers were emitted by rewrite_active_frame().
        // Signal only after the rewritten all-passive frame was attempted.
        ::raise(SIGINT);
    }
    if (normal_completion_pending.exchange(
            false, std::memory_order_acq_rel)) {
        if (!dry_run && result == static_cast<ssize_t>(length)) {
            std::fprintf(
                stderr,
                "REFERENCE_NORMAL_COMPLETION_SIGNAL "
                "passive_frame_sent=1 signal=SIGINT\n");
        } else {
            std::fprintf(
                stderr,
                "REFERENCE_NORMAL_COMPLETION_FAILED "
                "passive_frame_sent=0 dry_run=%d errno=%d signal=SIGINT\n",
                dry_run ? 1 : 0,
                errno);
        }
        std::fflush(stderr);
        // The root launcher owns this exact process and will restore services,
        // stop the matching sniffer, remove tmpfs markers, and report its clean
        // postflight.  A handled SIGINT may return; the passive-only state then
        // remains in force until the outer bounded timeout.
        ::raise(SIGINT);
    }
    return result;
}

extern "C" ssize_t recvfrom(
    int socket,
    void* buffer,
    std::size_t length,
    int flags,
    sockaddr* source,
    socklen_t* source_length) {
    static std::atomic<bool> hook_announced{false};
    if (!hook_announced.exchange(true, std::memory_order_acq_rel)) {
        std::fprintf(
            stderr,
            "ISOLATOR_RECVFROM_HOOK pid=%ld first_capacity=%zu\n",
            static_cast<long>(::getpid()),
            length);
        std::fflush(stderr);
    }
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

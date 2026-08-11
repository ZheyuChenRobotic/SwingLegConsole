#include <dlfcn.h>
#include <signal.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace {

constexpr std::size_t kJointCount = 16;
constexpr std::size_t kCommandFrameSize = 408;
constexpr std::size_t kCommandUnitOffset = 24;
constexpr std::size_t kFeedbackDataOffset = 24;
constexpr std::size_t kFeedbackPrefixSize = 40;
constexpr std::size_t kJointUnitSize = 24;
constexpr std::size_t kFeedbackUnitOffset =
    kFeedbackDataOffset + kFeedbackPrefixSize;
constexpr std::size_t kMinimumFeedbackDataSize =
    kFeedbackPrefixSize + kJointCount * kJointUnitSize;
constexpr std::uint16_t kFeedbackCommand = 0x8921;
constexpr std::size_t kMaximumInspectionPhases = 64;
constexpr std::uint64_t kNanosecondsPerSecond = 1000000000ULL;

struct InspectionPhase {
    std::uint16_t active_mask;
    std::uint32_t duration_seconds;
};

struct InspectionSchedule {
    bool requested;
    bool valid;
    std::array<InspectionPhase, kMaximumInspectionPhases> phases;
    std::size_t count;
    std::uint64_t total_nanoseconds;
};

struct InspectionFrameState {
    bool enabled;
    bool valid;
    bool started;
    bool complete;
    std::uint16_t active_mask;
    std::size_t phase_index;
};

struct StageCommandContract {
    bool requested;
    bool valid;
    std::uint16_t active_mask;
};

#pragma pack(push, 1)
struct JointCommandUnit {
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

static_assert(
    sizeof(JointCommandUnit) == kJointUnitSize,
    "joint command layout mismatch");

using RecvFrom = ssize_t (*)(
    int,
    void*,
    std::size_t,
    int,
    sockaddr*,
    socklen_t*);
using SendTo = ssize_t (*)(
    int,
    const void*,
    std::size_t,
    int,
    const sockaddr*,
    socklen_t);

RecvFrom real_recvfrom() {
    static RecvFrom function =
        reinterpret_cast<RecvFrom>(::dlsym(RTLD_NEXT, "recvfrom"));
    return function;
}

SendTo real_sendto() {
    static SendTo function =
        reinterpret_cast<SendTo>(::dlsym(RTLD_NEXT, "sendto"));
    return function;
}

std::uint16_t read_u16(const std::uint8_t* bytes) {
    return static_cast<std::uint16_t>(bytes[0]) |
        (static_cast<std::uint16_t>(bytes[1]) << 8U);
}

std::uint16_t byte_sum(const std::uint8_t* bytes, std::size_t size) {
    std::uint32_t total = 0;
    for (std::size_t index = 0; index < size; ++index) {
        total += bytes[index];
    }
    return static_cast<std::uint16_t>(total & 0xffffU);
}

void write_u16(std::uint8_t* bytes, std::uint16_t value) {
    bytes[0] = static_cast<std::uint8_t>(value & 0xffU);
    bytes[1] = static_cast<std::uint8_t>((value >> 8U) & 0xffU);
}

std::uint16_t hard_fuse_mask() {
    static const std::uint16_t mask = [] {
        const char* raw = std::getenv("CD1_HARD_FUSE_MASK");
        if (raw == nullptr || *raw == '\0') {
            return static_cast<std::uint16_t>(0);
        }
        errno = 0;
        char* end = nullptr;
        const unsigned long parsed = std::strtoul(raw, &end, 0);
        if (errno != 0 || end == raw || *end != '\0' || parsed > 0xffffUL) {
            std::fprintf(
                stderr,
                "CD1_HARD_FUSE_INVALID value=%s action=all_passive\n",
                raw);
            std::fflush(stderr);
            return static_cast<std::uint16_t>(0xffffU);
        }
        return static_cast<std::uint16_t>(parsed);
    }();
    return mask;
}

const StageCommandContract& stage_command_contract() {
    static const StageCommandContract contract = [] {
        StageCommandContract result{};
        const char* raw = std::getenv("CD1_STAGE_EXPECTED_MASK");
        result.requested = raw != nullptr && *raw != '\0';
        if (!result.requested) {
            result.valid = true;
            return result;
        }
        errno = 0;
        char* end = nullptr;
        const unsigned long parsed = std::strtoul(raw, &end, 0);
        result.valid = errno == 0 && end != raw && *end == '\0' &&
            parsed > 0UL && parsed <= 0xffffUL;
        if (result.valid) {
            result.active_mask = static_cast<std::uint16_t>(parsed);
        }
        return result;
    }();
    return contract;
}

const InspectionSchedule& inspection_schedule() {
    static const InspectionSchedule schedule = [] {
        InspectionSchedule result{};
        const char* raw = std::getenv("CD1_INSPECTION_SCHEDULE");
        result.requested = raw != nullptr && *raw != '\0';
        if (!result.requested) {
            result.valid = true;
            return result;
        }
        const char* cursor = raw;
        while (*cursor != '\0') {
            if (result.count >= result.phases.size()) {
                return result;
            }
            errno = 0;
            char* mask_end = nullptr;
            const unsigned long mask = std::strtoul(cursor, &mask_end, 16);
            if (errno != 0 || mask_end == cursor || *mask_end != ':' ||
                mask == 0UL || mask > 0xffffUL) {
                return result;
            }
            cursor = mask_end + 1;
            errno = 0;
            char* duration_end = nullptr;
            const unsigned long duration = std::strtoul(cursor, &duration_end, 10);
            if (errno != 0 || duration_end == cursor || duration == 0UL ||
                duration > 21600UL ||
                (*duration_end != ',' && *duration_end != '\0')) {
                return result;
            }
            result.phases[result.count++] = InspectionPhase{
                static_cast<std::uint16_t>(mask),
                static_cast<std::uint32_t>(duration)};
            result.total_nanoseconds +=
                static_cast<std::uint64_t>(duration) * kNanosecondsPerSecond;
            cursor = *duration_end == ',' ? duration_end + 1 : duration_end;
            if (*duration_end == ',' && *cursor == '\0') {
                return result;
            }
        }
        result.valid = result.count > 0 && result.total_nanoseconds > 0;
        return result;
    }();
    return schedule;
}

bool inspection_gate_is_open() {
    const char* path = std::getenv("CD1_INSPECTION_GATE_FILE");
    return path == nullptr || *path == '\0' || ::access(path, F_OK) == 0;
}

bool external_feedback_collector_primary() {
    const char* raw = std::getenv("CD1_FEEDBACK_BROKER_PRIMARY");
    return raw != nullptr && std::strcmp(raw, "1") == 0;
}

bool valid_joint_command(const std::uint8_t* frame, std::size_t size) {
    return frame != nullptr && size == kCommandFrameSize &&
        frame[12] == 0x44 && frame[13] == 0x52 &&
        frame[14] == 0x44 && frame[15] == 0x52 &&
        frame[18] == 0x12 && frame[19] == 0x89 &&
        frame[20] == 0x80 && frame[21] == 0x01;
}

bool valid_joint_command_checksum(const std::uint8_t* frame) {
    return frame != nullptr && read_u16(frame + 22) ==
        byte_sum(
            frame + kCommandUnitOffset,
            kJointUnitSize * kJointCount);
}

void make_hard_passive(JointCommandUnit& unit) {
    // control=1 is the field-verified CD1 passive/disabled state.  Keeping the
    // vendor position bytes untouched avoids manufacturing a zero-position
    // target; zero gains mean that field is not an active position command.
    unit.velocity = 0.0F;
    unit.torque = 0.0F;
    unit.kp = 0;
    unit.kd = 0;
    unit.control = 1;
}

void make_all_passive(std::uint8_t* frame) {
    auto* units = reinterpret_cast<JointCommandUnit*>(
        frame + kCommandUnitOffset);
    for (std::size_t index = 0; index < kJointCount; ++index) {
        make_hard_passive(units[index]);
    }
}

bool fused_units_are_passive(
    const std::uint8_t* frame,
    std::uint16_t mask) {
    const auto* units = reinterpret_cast<const JointCommandUnit*>(
        frame + kCommandUnitOffset);
    for (std::size_t index = 0; index < kJointCount; ++index) {
        if ((mask & (1U << index)) == 0U) {
            continue;
        }
        const JointCommandUnit& unit = units[index];
        if (unit.velocity != 0.0F || unit.torque != 0.0F ||
            unit.kp != 0 || unit.kd != 0 || unit.control != 1U) {
            return false;
        }
    }
    return true;
}

bool active_units_are_driven(
    const std::uint8_t* frame,
    std::uint16_t mask) {
    if (mask == 0U) {
        return false;
    }
    const auto* units = reinterpret_cast<const JointCommandUnit*>(
        frame + kCommandUnitOffset);
    for (std::size_t index = 0; index < kJointCount; ++index) {
        if ((mask & (1U << index)) == 0U) {
            continue;
        }
        const JointCommandUnit& unit = units[index];
        if (unit.control == 1U ||
            (unit.kp == 0 && unit.kd == 0 && unit.velocity == 0.0F &&
             unit.torque == 0.0F)) {
            return false;
        }
    }
    return true;
}

std::uint64_t monotonic_nanoseconds() {
    timespec value{};
    if (::clock_gettime(CLOCK_MONOTONIC, &value) != 0) {
        return 0;
    }
    return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ULL +
        static_cast<std::uint64_t>(value.tv_nsec);
}

InspectionFrameState inspection_frame_state(std::uint64_t now) {
    const InspectionSchedule& schedule = inspection_schedule();
    if (!schedule.requested) {
        return InspectionFrameState{false, true, false, false, 0xffffU, 0};
    }
    if (!schedule.valid) {
        return InspectionFrameState{true, false, false, true, 0U, 0};
    }
    if (now == 0U) {
        // A broken monotonic clock would otherwise leave the schedule stuck
        // in its first phase forever.  Fail closed and let sendto emit one
        // passive frame before signalling this exact vendor process.
        return InspectionFrameState{true, false, false, true, 0U, 0};
    }

    struct RuntimeState {
        std::mutex mutex;
        bool started = false;
        std::uint64_t started_ns = 0;
        std::size_t announced_phase = kMaximumInspectionPhases;
        bool completion_announced = false;
    };
    static RuntimeState runtime;
    std::lock_guard<std::mutex> guard(runtime.mutex);
    if (!runtime.started) {
        if (!inspection_gate_is_open()) {
            // The vendor countdown may already be producing command frames.
            // Keep every joint passive until the wrapper has observed the
            // exact "测试开始" marker and opened the local gate.
            return InspectionFrameState{
                true, true, false, false, 0U, 0};
        }
        runtime.started = true;
        runtime.started_ns = now;
    }
    const std::uint64_t elapsed = now >= runtime.started_ns
        ? now - runtime.started_ns
        : 0;
    std::uint64_t boundary = 0;
    std::size_t phase_index = 0;
    while (phase_index < schedule.count) {
        boundary += static_cast<std::uint64_t>(
            schedule.phases[phase_index].duration_seconds) * kNanosecondsPerSecond;
        if (elapsed < boundary) {
            break;
        }
        ++phase_index;
    }
    if (phase_index >= schedule.count) {
        if (!runtime.completion_announced) {
            std::fprintf(
                stderr,
                "CD1_INSPECTION_COMPLETE count=%zu elapsed_ns=%llu\n",
                schedule.count,
                static_cast<unsigned long long>(elapsed));
            std::fflush(stderr);
            runtime.completion_announced = true;
        }
        return InspectionFrameState{true, true, true, true, 0U, schedule.count};
    }
    if (runtime.announced_phase != phase_index) {
        std::fprintf(
            stderr,
            "CD1_INSPECTION_PHASE index=%zu count=%zu mask=0x%04X elapsed_ns=%llu\n",
            phase_index + 1,
            schedule.count,
            static_cast<unsigned int>(schedule.phases[phase_index].active_mask),
            static_cast<unsigned long long>(elapsed));
        std::fflush(stderr);
        runtime.announced_phase = phase_index;
    }
    return InspectionFrameState{
        true,
        true,
        true,
        false,
        schedule.phases[phase_index].active_mask,
        phase_index};
}

float read_float(const std::uint8_t* bytes) {
    float value = 0.0F;
    std::memcpy(&value, bytes, sizeof(value));
    return value;
}

std::int16_t read_i16(const std::uint8_t* bytes) {
    std::int16_t value = 0;
    std::memcpy(&value, bytes, sizeof(value));
    return value;
}

bool valid_feedback(const std::uint8_t* frame, std::size_t size) {
    if (frame == nullptr ||
        size < kFeedbackUnitOffset + kJointCount * kJointUnitSize ||
        std::memcmp(frame + 12, "DRDR", 4) != 0 ||
        read_u16(frame + 18) != kFeedbackCommand) {
        return false;
    }
    const std::size_t data_size = read_u16(frame + 20);
    return data_size >= kMinimumFeedbackDataSize &&
        size >= kFeedbackDataOffset + data_size &&
        read_u16(frame + 22) ==
            byte_sum(frame + kFeedbackDataOffset, data_size);
}

void publish_temperature(const std::uint8_t* frame, std::size_t size) {
    if (!valid_feedback(frame, size)) {
        return;
    }
    const std::uint64_t now = monotonic_nanoseconds();
    static std::atomic<std::uint64_t> next_emit{0};
    std::uint64_t expected = next_emit.load(std::memory_order_relaxed);
    if (now < expected ||
        !next_emit.compare_exchange_strong(
            expected,
            now + 200000000ULL,
            std::memory_order_relaxed)) {
        return;
    }

    char line[4096]{};
    int used = std::snprintf(
        line,
        sizeof(line),
        "CD1_TEMPERATURE_V1 source_ns=%llu",
        static_cast<unsigned long long>(now));
    for (std::size_t index = 0;
         index < kJointCount && used > 0 &&
         static_cast<std::size_t>(used) < sizeof(line);
         ++index) {
        const std::uint8_t* unit =
            frame + kFeedbackUnitOffset + index * kJointUnitSize;
        const float position = read_float(unit + 4);
        const float velocity = read_float(unit + 8);
        const float torque = read_float(unit + 12);
        const double motor = static_cast<double>(read_i16(unit + 16)) * 0.01;
        const double driver = static_cast<double>(read_i16(unit + 18)) * 0.01;
        if (unit[0] != 0x79 ||
            !std::isfinite(position) || !std::isfinite(velocity) ||
            !std::isfinite(torque) || motor < -40.0 || motor > 200.0 ||
            driver < -40.0 || driver > 200.0) {
            return;
        }
        const int appended = std::snprintf(
            line + used,
            sizeof(line) - static_cast<std::size_t>(used),
            " L%zuJ%zu=%.7g,%.7g,%.7g,%.2f,%.2f,%u,%u",
            index / 4 + 1,
            index % 4 + 1,
            static_cast<double>(position),
            static_cast<double>(velocity),
            static_cast<double>(torque),
            motor,
            driver,
            static_cast<unsigned>(read_u16(unit + 20)),
            static_cast<unsigned>(read_u16(unit + 22)));
        if (appended < 0 ||
            static_cast<std::size_t>(appended) >=
                sizeof(line) - static_cast<std::size_t>(used)) {
            return;
        }
        used += appended;
    }
    if (used <= 0 || static_cast<std::size_t>(used + 1) >= sizeof(line)) {
        return;
    }
    line[used++] = '\n';
    const ssize_t written =
        ::write(STDERR_FILENO, line, static_cast<std::size_t>(used));
    (void)written;
}

}  // namespace

__attribute__((constructor)) void cd1_runtime7_safety_tap_loaded() {
    std::fprintf(
        stderr,
        "CD1_HARD_FUSE_READY mask=0x%04X "
        "mode=passive_zero_gain_control1\n",
        static_cast<unsigned int>(hard_fuse_mask()));
    std::fflush(stderr);
    const InspectionSchedule& schedule = inspection_schedule();
    const StageCommandContract& stage = stage_command_contract();
    if (stage.requested) {
        if (stage.valid && !schedule.requested) {
            std::fprintf(
                stderr,
                "CD1_STAGE_READY mask=0x%04X mode=process_per_stage\n",
                static_cast<unsigned int>(stage.active_mask));
        } else {
            std::fprintf(
                stderr,
                "CD1_STAGE_INVALID action=all_passive_and_sigint\n");
        }
        std::fflush(stderr);
    }
    if (schedule.requested) {
        if (schedule.valid) {
            std::fprintf(
                stderr,
                "CD1_INSPECTION_READY count=%zu total_seconds=%llu mode=frame_mask\n",
                schedule.count,
                static_cast<unsigned long long>(
                    schedule.total_nanoseconds / kNanosecondsPerSecond));
        } else {
            std::fprintf(
                stderr,
                "CD1_INSPECTION_INVALID action=all_passive_and_sigint\n");
        }
        std::fflush(stderr);
    }
}

extern "C" ssize_t sendto(
    int descriptor,
    const void* buffer,
    std::size_t size,
    int flags,
    const sockaddr* address,
    socklen_t address_size) {
    SendTo function = real_sendto();
    if (function == nullptr) {
        return -1;
    }
    const auto* original = static_cast<const std::uint8_t*>(buffer);
    if (!valid_joint_command(original, size)) {
        return function(
            descriptor,
            buffer,
            size,
            flags,
            address,
            address_size);
    }
    const std::uint16_t hard_mask = hard_fuse_mask();
    const StageCommandContract& stage = stage_command_contract();
    const InspectionFrameState inspection =
        inspection_frame_state(monotonic_nanoseconds());
    const std::uint16_t inspection_disabled_mask = inspection.enabled
        ? static_cast<std::uint16_t>(~inspection.active_mask)
        : static_cast<std::uint16_t>(0U);
    const std::uint16_t stage_disabled_mask = stage.requested && stage.valid
        ? static_cast<std::uint16_t>(~stage.active_mask)
        : static_cast<std::uint16_t>(0U);
    const std::uint16_t mask = static_cast<std::uint16_t>(
        hard_mask | inspection_disabled_mask | stage_disabled_mask);
    if (mask == 0U && !inspection.enabled && !stage.requested) {
        return function(
            descriptor,
            buffer,
            size,
            flags,
            address,
            address_size);
    }

    static std::atomic<bool> safety_failure_latched{false};
    static std::atomic<bool> safety_failure_signalled{false};
    static std::atomic<bool> first_verified_frame_announced{false};
    static std::atomic<bool> first_inspection_frame_announced{false};
    static std::atomic<bool> inspection_completion_signalled{false};
    static std::atomic<bool> first_stage_frame_announced{false};
    static std::atomic<std::uint64_t> stage_frame_count{0};
    static std::atomic<std::uint64_t> next_stage_heartbeat_ns{0};
    std::array<std::uint8_t, kCommandFrameSize> rewritten{};
    std::memcpy(rewritten.data(), original, rewritten.size());

    const bool runtime_contract_valid = inspection.valid && stage.valid &&
        !(inspection.enabled && stage.requested);
    if (!runtime_contract_valid || !valid_joint_command_checksum(original)) {
        safety_failure_latched.store(true, std::memory_order_release);
        make_all_passive(rewritten.data());
    } else if (safety_failure_latched.load(std::memory_order_acquire)) {
        make_all_passive(rewritten.data());
    } else {
        auto* units = reinterpret_cast<JointCommandUnit*>(
            rewritten.data() + kCommandUnitOffset);
        for (std::size_t index = 0; index < kJointCount; ++index) {
            if ((mask & (1U << index)) != 0U) {
                make_hard_passive(units[index]);
            }
        }
        // Startup/shutdown frames may legitimately keep every axis passive.
        // Only the inactive-axis isolation is a fail-closed invariant.  The
        // selected axes becoming actively driven is instead the positive
        // evidence used below to announce CD1_STAGE_FRAME; otherwise the PC
        // supervisor times out this stage without corrupting the process.
        if (!fused_units_are_passive(rewritten.data(), mask)) {
            safety_failure_latched.store(true, std::memory_order_release);
            make_all_passive(rewritten.data());
        }
    }

    write_u16(
        rewritten.data() + 22,
        byte_sum(
            rewritten.data() + kCommandUnitOffset,
            kJointUnitSize * kJointCount));
    const bool verified =
        !safety_failure_latched.load(std::memory_order_acquire) &&
        fused_units_are_passive(rewritten.data(), mask) &&
        (!stage.requested ||
         active_units_are_driven(rewritten.data(), stage.active_mask));
    const ssize_t sent = function(
        descriptor,
        rewritten.data(),
        rewritten.size(),
        flags,
        address,
        address_size);

    if (hard_mask != 0U && verified &&
        sent == static_cast<ssize_t>(rewritten.size()) &&
        !first_verified_frame_announced.exchange(
            true,
            std::memory_order_acq_rel)) {
        std::fprintf(
            stderr,
            "CD1_HARD_FUSE_FRAME mask=0x%04X verified=1\n",
            static_cast<unsigned int>(hard_mask));
        std::fflush(stderr);
    }
    if (inspection.enabled && inspection.started && verified &&
        sent == static_cast<ssize_t>(rewritten.size()) &&
        !first_inspection_frame_announced.exchange(
            true,
            std::memory_order_acq_rel)) {
        std::fprintf(
            stderr,
            "CD1_INSPECTION_FRAME verified=1 inactive_passive=1\n");
        std::fflush(stderr);
    }
    if (stage.requested && stage.valid && verified &&
        sent == static_cast<ssize_t>(rewritten.size())) {
        const std::uint64_t frames =
            stage_frame_count.fetch_add(1, std::memory_order_relaxed) + 1U;
        if (!first_stage_frame_announced.exchange(
                true,
                std::memory_order_acq_rel)) {
            std::fprintf(
                stderr,
                "CD1_STAGE_FRAME mask=0x%04X verified=1\n",
                static_cast<unsigned int>(stage.active_mask));
            std::fflush(stderr);
        }
        const std::uint64_t now = monotonic_nanoseconds();
        std::uint64_t expected =
            next_stage_heartbeat_ns.load(std::memory_order_relaxed);
        if (now >= expected &&
            next_stage_heartbeat_ns.compare_exchange_strong(
                expected,
                now + kNanosecondsPerSecond,
                std::memory_order_acq_rel,
                std::memory_order_relaxed)) {
            std::fprintf(
                stderr,
                "CD1_STAGE_HEARTBEAT mask=0x%04X frames=%llu monotonic_ns=%llu\n",
                static_cast<unsigned int>(stage.active_mask),
                static_cast<unsigned long long>(frames),
                static_cast<unsigned long long>(now));
            std::fflush(stderr);
        }
    }
    if (safety_failure_latched.load(std::memory_order_acquire) &&
        !safety_failure_signalled.exchange(
            true,
            std::memory_order_acq_rel)) {
        std::fprintf(
            stderr,
            "CD1_HARD_FUSE_FAIL_CLOSED mask=0x%04X "
            "all_passive_sent=%d signal=SIGINT\n",
            static_cast<unsigned int>(mask),
            sent == static_cast<ssize_t>(rewritten.size()) ? 1 : 0);
        std::fflush(stderr);
        // Deliver the all-passive frame before asking this exact vendor
        // process to stop.  The latch keeps every later frame passive if its
        // signal handler returns.
        ::raise(SIGINT);
    }
    if (inspection.enabled && inspection.valid && inspection.complete &&
        sent == static_cast<ssize_t>(rewritten.size()) &&
        !inspection_completion_signalled.exchange(
            true,
            std::memory_order_acq_rel)) {
        std::fprintf(
            stderr,
            "CD1_INSPECTION_STOP all_passive_sent=1 signal=SIGINT\n");
        std::fflush(stderr);
        ::raise(SIGINT);
    }
    return sent;
}

extern "C" ssize_t recvfrom(
    int descriptor,
    void* buffer,
    std::size_t size,
    int flags,
    sockaddr* address,
    socklen_t* address_size) {
    RecvFrom function = real_recvfrom();
    if (function == nullptr) {
        return -1;
    }
    const ssize_t received =
        function(descriptor, buffer, size, flags, address, address_size);
    // Collector B is the sole monitoring publisher in Runtime7.  Keep this
    // recvfrom interposer ABI-compatible for the vendor process, but do not
    // create a second temperature/angle stream when B is active.  The hard
    // fuse remains in the independent sendto path above.
    if (!external_feedback_collector_primary() && received > 0 &&
        static_cast<std::size_t>(received) <= size) {
        publish_temperature(
            static_cast<const std::uint8_t*>(buffer),
            static_cast<std::size_t>(received));
    }
    return received;
}

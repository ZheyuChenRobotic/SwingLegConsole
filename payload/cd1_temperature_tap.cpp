#include <dlfcn.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

constexpr std::size_t kJointCount = 16;
constexpr std::size_t kFeedbackDataOffset = 24;
constexpr std::size_t kFeedbackPrefixSize = 40;
constexpr std::size_t kJointUnitSize = 24;
constexpr std::size_t kFeedbackUnitOffset =
    kFeedbackDataOffset + kFeedbackPrefixSize;
constexpr std::size_t kMinimumFeedbackDataSize =
    kFeedbackPrefixSize + kJointCount * kJointUnitSize;
constexpr std::uint16_t kFeedbackCommand = 0x8921;

using RecvFrom = ssize_t (*)(
    int,
    void*,
    std::size_t,
    int,
    sockaddr*,
    socklen_t*);

RecvFrom real_recvfrom() {
    static RecvFrom function =
        reinterpret_cast<RecvFrom>(::dlsym(RTLD_NEXT, "recvfrom"));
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

std::uint64_t monotonic_nanoseconds() {
    timespec value{};
    if (::clock_gettime(CLOCK_MONOTONIC, &value) != 0) {
        return 0;
    }
    return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ULL +
        static_cast<std::uint64_t>(value.tv_nsec);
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
    if (received > 0 && static_cast<std::size_t>(received) <= size) {
        publish_temperature(
            static_cast<const std::uint8_t*>(buffer),
            static_cast<std::size_t>(received));
    }
    return received;
}

#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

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
constexpr std::size_t kJointUnitSize = 24;
constexpr std::size_t kInternalHeaderSize = 10;
constexpr std::size_t kFeedbackPrefixSize = 40;
constexpr std::uint16_t kJointCommand = 0x8912;
constexpr std::uint16_t kFeedbackCommand = 0x8921;
constexpr std::uint16_t kEtherTypeHost = 0x4452;
constexpr std::size_t kSharedFeedbackFrameCapacity = 2048;
constexpr const char* kSharedFeedbackPath =
    "/dev/shm/cd1_joint_feedback_v1";
constexpr std::array<std::uint8_t, 6> kDestinationMac{
    0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
};

std::atomic<bool> g_stop_requested{false};

struct alignas(8) SharedFeedbackFrame {
    std::uint64_t sequence;
    std::uint64_t monotonic_nanoseconds;
    std::uint32_t size;
    std::uint32_t reserved;
    std::array<std::uint8_t, kSharedFeedbackFrameCapacity> frame;
};

static_assert(
    alignof(SharedFeedbackFrame) >= alignof(std::uint64_t),
    "shared feedback sequence must be naturally aligned");

std::uint64_t monotonic_nanoseconds() {
    timespec value{};
    ::clock_gettime(CLOCK_MONOTONIC, &value);
    return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ULL +
           static_cast<std::uint64_t>(value.tv_nsec);
}

class SharedFeedbackPublisher {
public:
    SharedFeedbackPublisher() {
        descriptor_ = ::open(
            kSharedFeedbackPath,
            O_RDWR | O_CREAT | O_CLOEXEC,
            S_IRUSR | S_IWUSR);
        if (descriptor_ < 0) {
            throw std::runtime_error("open shared feedback frame failed");
        }
        if (::flock(descriptor_, LOCK_EX | LOCK_NB) < 0) {
            throw std::runtime_error(
                "another feedback publisher is already active");
        }
        if (::ftruncate(
                descriptor_,
                static_cast<off_t>(sizeof(SharedFeedbackFrame))) < 0) {
            throw std::runtime_error("resize shared feedback frame failed");
        }
        void* mapping = ::mmap(
            nullptr,
            sizeof(SharedFeedbackFrame),
            PROT_READ | PROT_WRITE,
            MAP_SHARED,
            descriptor_,
            0);
        if (mapping == MAP_FAILED) {
            throw std::runtime_error("map shared feedback frame failed");
        }
        shared_ = static_cast<SharedFeedbackFrame*>(mapping);
        std::memset(shared_, 0, sizeof(*shared_));
    }

    ~SharedFeedbackPublisher() {
        if (shared_ != nullptr) {
            ::munmap(shared_, sizeof(SharedFeedbackFrame));
        }
        if (descriptor_ >= 0) {
            ::close(descriptor_);
        }
    }

    SharedFeedbackPublisher(const SharedFeedbackPublisher&) = delete;
    SharedFeedbackPublisher& operator=(const SharedFeedbackPublisher&) = delete;

    void publish(const std::vector<std::uint8_t>& frame) {
        if (shared_ == nullptr || frame.empty() ||
            frame.size() > shared_->frame.size()) {
            return;
        }
        std::uint64_t sequence =
            __atomic_load_n(&shared_->sequence, __ATOMIC_RELAXED);
        if ((sequence & 1U) != 0U) {
            ++sequence;
        }
        __atomic_store_n(&shared_->sequence, sequence + 1U, __ATOMIC_RELEASE);
        shared_->monotonic_nanoseconds = monotonic_nanoseconds();
        shared_->size = static_cast<std::uint32_t>(frame.size());
        std::memcpy(shared_->frame.data(), frame.data(), frame.size());
        __atomic_store_n(&shared_->sequence, sequence + 2U, __ATOMIC_RELEASE);
    }

private:
    int descriptor_{-1};
    SharedFeedbackFrame* shared_{nullptr};
};

void request_stop(int) {
    g_stop_requested.store(true);
}

#pragma pack(push, 1)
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
#pragma pack(pop)

static_assert(sizeof(JointUnit) == kJointUnitSize, "JointUnit wire layout mismatch");

std::uint16_t read_u16(const std::uint8_t* bytes) {
    return static_cast<std::uint16_t>(bytes[0]) |
           (static_cast<std::uint16_t>(bytes[1]) << 8U);
}

void write_u16(std::uint8_t* bytes, std::uint16_t value) {
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFU);
    bytes[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
}

std::uint16_t byte_sum(const std::uint8_t* bytes, std::size_t size) {
    std::uint32_t total = 0;
    for (std::size_t index = 0; index < size; ++index) {
        total += bytes[index];
    }
    return static_cast<std::uint16_t>(total & 0xFFFFU);
}

class RawEcanSocket {
public:
    explicit RawEcanSocket(const std::string& interface_name) {
        fd_ = ::socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
        if (fd_ < 0) {
            throw std::runtime_error("socket(AF_PACKET) failed");
        }

        ifreq request{};
        std::strncpy(request.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
        if (::ioctl(fd_, SIOCGIFINDEX, &request) < 0) {
            throw std::runtime_error("SIOCGIFINDEX failed");
        }
        interface_index_ = request.ifr_ifindex;

        std::memset(&request, 0, sizeof(request));
        std::strncpy(request.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
        if (::ioctl(fd_, SIOCGIFHWADDR, &request) < 0) {
            throw std::runtime_error("SIOCGIFHWADDR failed");
        }
        std::memcpy(source_mac_.data(), request.ifr_hwaddr.sa_data, source_mac_.size());

        const int flags = ::fcntl(fd_, F_GETFL, 0);
        if (flags < 0 || ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
            throw std::runtime_error("failed to set nonblocking mode");
        }
    }

    ~RawEcanSocket() {
        if (fd_ >= 0) {
            ::close(fd_);
        }
    }

    RawEcanSocket(const RawEcanSocket&) = delete;
    RawEcanSocket& operator=(const RawEcanSocket&) = delete;

    const std::array<std::uint8_t, 6>& source_mac() const { return source_mac_; }

    void send_payload(const std::vector<std::uint8_t>& payload) const {
        std::vector<std::uint8_t> frame(14 + payload.size());
        std::memcpy(frame.data(), kDestinationMac.data(), kDestinationMac.size());
        std::memcpy(frame.data() + 6, source_mac_.data(), source_mac_.size());
        frame[12] = 0x44;
        frame[13] = 0x52;
        std::memcpy(frame.data() + 14, payload.data(), payload.size());

        sockaddr_ll address{};
        address.sll_family = AF_PACKET;
        address.sll_protocol = htons(ETH_P_ALL);
        address.sll_ifindex = interface_index_;
        // Match the vendor SocketRaw implementation exactly: the Ethernet
        // destination is already in the frame, while sockaddr_ll carries only
        // the interface.  Supplying sll_addr changes ECAN controller behaviour
        // on the CD1 image even though sendto itself succeeds.
        address.sll_halen = 0;
        constexpr int kVendorSendFlags = static_cast<int>(0x80000000U);
        const auto written = ::sendto(
            fd_,
            frame.data(),
            frame.size(),
            kVendorSendFlags,
            reinterpret_cast<sockaddr*>(&address),
            sizeof(address));
        if (written != static_cast<ssize_t>(frame.size())) {
            throw std::runtime_error("ECAN sendto failed");
        }
    }

    bool receive_frame(std::vector<std::uint8_t>& frame, int timeout_ms) const {
        pollfd descriptor{fd_, POLLIN, 0};
        const int result = ::poll(&descriptor, 1, timeout_ms);
        if (result < 0) {
            if (errno == EINTR) {
                return false;
            }
            throw std::runtime_error("ECAN poll failed");
        }
        if (result == 0 || (descriptor.revents & POLLIN) == 0) {
            return false;
        }
        std::array<std::uint8_t, 2048> buffer{};
        sockaddr_ll address{};
        address.sll_family = AF_PACKET;
        address.sll_ifindex = interface_index_;
        std::memcpy(address.sll_addr, source_mac_.data(), source_mac_.size());
        socklen_t address_size = sizeof(address);
        constexpr int kVendorReceiveFlags = static_cast<int>(0x80000000U);
        const auto received = ::recvfrom(
            fd_,
            buffer.data(),
            buffer.size(),
            kVendorReceiveFlags,
            reinterpret_cast<sockaddr*>(&address),
            &address_size);
        // MSG_CMSG_COMPAT on this CD1 kernel can report the original Ethernet
        // packet length even when an unrelated jumbo DDS frame was truncated
        // to our buffer.  Never use that reported length as an iterator unless
        // all bytes actually fit; the ECAN frames of interest are only 452 B.
        if (received <= 0 || static_cast<std::size_t>(received) > buffer.size()) {
            return false;
        }
        frame.assign(buffer.begin(), buffer.begin() + received);
        return true;
    }

private:
    int fd_{-1};
    int interface_index_{0};
    std::array<std::uint8_t, 6> source_mac_{};
};

std::vector<std::uint8_t> make_init_payload() {
    std::vector<std::uint8_t> payload(74, 0);
    payload[2] = 1;
    payload[4] = 0x11;
    payload[5] = 0xB2;
    payload[6] = 0x40;
    const std::array<std::uint8_t, 9> config{
        0x01, 0x01, 0x01, 0x08, 0x01, 0x02, 0x02, 0x01, 0x01,
    };
    std::copy(config.begin(), config.end(), payload.begin() + kInternalHeaderSize);
    write_u16(payload.data() + 8, byte_sum(payload.data() + kInternalHeaderSize, 64));
    return payload;
}

std::array<JointUnit, kJointCount> make_units(std::uint16_t control) {
    std::array<JointUnit, kJointCount> units{};
    for (std::size_t index = 0; index < units.size(); ++index) {
        units[index].channel = static_cast<std::uint8_t>(index / 4);
        units[index].motor_id = static_cast<std::uint8_t>(2 + index % 4);
        units[index].control = control;
    }
    return units;
}

std::vector<std::uint8_t> make_joint_payload(
    const std::array<JointUnit, kJointCount>& units,
    std::uint8_t sequence) {
    constexpr std::size_t data_size = sizeof(units);
    std::vector<std::uint8_t> payload(kInternalHeaderSize + data_size, 0);
    payload[0] = 0x44;
    payload[1] = 0x52;
    payload[2] = sequence;
    payload[3] = 1;
    write_u16(payload.data() + 4, kJointCommand);
    write_u16(payload.data() + 6, static_cast<std::uint16_t>(data_size));
    std::memcpy(payload.data() + kInternalHeaderSize, units.data(), data_size);
    write_u16(
        payload.data() + 8,
        byte_sum(payload.data() + kInternalHeaderSize, data_size));
    return payload;
}

bool parse_feedback(
    const std::vector<std::uint8_t>& frame,
    std::array<JointUnit, kJointCount>& joints) {
    constexpr std::size_t joints_offset = 14 + kInternalHeaderSize + kFeedbackPrefixSize;
    if (frame.size() < joints_offset + sizeof(joints)) {
        return false;
    }
    if (frame[12] != 0x44 || frame[13] != 0x52) {
        return false;
    }
    const auto* payload = frame.data() + 14;
    if (payload[0] != 0x44 || payload[1] != 0x52 ||
        read_u16(payload + 4) != kFeedbackCommand) {
        return false;
    }
    const std::size_t data_size = read_u16(payload + 6);
    if (data_size < kFeedbackPrefixSize + sizeof(joints) ||
        frame.size() < 14 + kInternalHeaderSize + data_size) {
        return false;
    }
    if (byte_sum(payload + kInternalHeaderSize, data_size) != read_u16(payload + 8)) {
        return false;
    }
    std::memcpy(joints.data(), frame.data() + joints_offset, sizeof(joints));
    return true;
}

std::string mac_text(const std::array<std::uint8_t, 6>& mac) {
    std::ostringstream stream;
    stream << std::hex << std::setfill('0');
    for (std::size_t index = 0; index < mac.size(); ++index) {
        if (index != 0) {
            stream << ':';
        }
        stream << std::setw(2) << static_cast<unsigned>(mac[index]);
    }
    return stream.str();
}

int read_only_main() {
    RawEcanSocket socket("eth1");
    std::cout << "READY interface=eth1 mac=" << mac_text(socket.source_mac()) << std::endl;
    socket.send_payload(make_init_payload());
    std::cout << "INIT_SENT" << std::endl;

    // The CD1 ECAN bridge does not publish joint feedback after the device-init
    // packet alone.  Reproduce the vendor program's non-motion handshake.  No
    // joint receives control=4 here, so this path cannot command position.
    std::uint8_t sequence = 1;
    for (const std::uint16_t control : {1U, 17U, 2U}) {
        socket.send_payload(make_joint_payload(make_units(control), sequence++));
        std::cout << "HANDSHAKE control=" << control << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    std::array<JointUnit, kJointCount> joints{};
    std::vector<std::uint8_t> frame;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    int valid_frames = 0;
    int ecan_frames = 0;
    int feedback_headers = 0;
    while (std::chrono::steady_clock::now() < deadline) {
        if (!socket.receive_frame(frame, 100)) {
            continue;
        }
        if (frame.size() >= 24 && frame[12] == 0x44 && frame[13] == 0x52) {
            ++ecan_frames;
            if (frame[14] == 0x44 && frame[15] == 0x52 &&
                read_u16(frame.data() + 18) == kFeedbackCommand) {
                ++feedback_headers;
            }
        }
        if (!parse_feedback(frame, joints)) {
            continue;
        }
        ++valid_frames;
        if (valid_frames >= 3) {
            break;
        }
    }
    if (valid_frames == 0) {
        std::cerr << "ERROR feedback_timeout ecan_frames=" << ecan_frames
                  << " feedback_headers=" << feedback_headers << std::endl;
        return 2;
    }

    std::cout << "FEEDBACK frames=" << valid_frames << std::fixed << std::setprecision(6)
              << std::endl;
    for (std::size_t index = 0; index < joints.size(); ++index) {
        const auto& joint = joints[index];
        std::cout << "JOINT index=" << index
                  << " leg=" << index / 4 + 1
                  << " joint=" << index % 4 + 1
                  << " channel=" << static_cast<unsigned>(joint.channel)
                  << " motor=" << static_cast<unsigned>(joint.motor_id)
                  << " position=" << joint.position
                  << " velocity=" << joint.velocity
                  << " torque=" << joint.torque
                  << " raw16=" << joint.kp << ',' << joint.kd << ','
                  << joint.control << ',' << joint.extra
                  << std::endl;
    }
    return 0;
}

int sniff_main(double duration) {
    RawEcanSocket socket("eth1");
    SharedFeedbackPublisher publisher;
    std::array<JointUnit, kJointCount> feedback{};
    std::array<float, kJointCount> min_position{};
    std::array<float, kJointCount> max_position{};
    std::array<float, kJointCount> max_abs_torque{};
    std::array<float, kJointCount> max_abs_velocity{};
    std::array<double, kJointCount> sum_velocity{};
    std::array<double, kJointCount> sum_abs_velocity{};
    std::array<double, kJointCount> sum_abs_velocity_under10{};
    std::array<int, kJointCount> velocity_samples{};
    std::array<int, kJointCount> velocity_samples_under10{};
    std::array<int, kJointCount> velocity_outliers_gt10{};
    min_position.fill(std::numeric_limits<float>::infinity());
    max_position.fill(-std::numeric_limits<float>::infinity());
    std::vector<std::uint8_t> frame;
    int frames = 0;
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(duration));
    while (std::chrono::steady_clock::now() < deadline && !g_stop_requested.load()) {
        if (!socket.receive_frame(frame, 50) || !parse_feedback(frame, feedback)) {
            continue;
        }
        publisher.publish(frame);
        ++frames;
        for (std::size_t index = 0; index < feedback.size(); ++index) {
            min_position[index] = std::min(min_position[index], feedback[index].position);
            max_position[index] = std::max(max_position[index], feedback[index].position);
            max_abs_torque[index] = std::max(
                max_abs_torque[index], std::abs(feedback[index].torque));
            max_abs_velocity[index] = std::max(
                max_abs_velocity[index], std::abs(feedback[index].velocity));
            const double velocity =
                static_cast<double>(feedback[index].velocity);
            if (std::isfinite(velocity)) {
                const double abs_velocity = std::abs(velocity);
                sum_velocity[index] += velocity;
                sum_abs_velocity[index] += abs_velocity;
                ++velocity_samples[index];
                if (abs_velocity <= 10.0) {
                    sum_abs_velocity_under10[index] += abs_velocity;
                    ++velocity_samples_under10[index];
                } else {
                    ++velocity_outliers_gt10[index];
                }
            }
        }
    }
    if (frames == 0) {
        std::cerr << "ERROR no_feedback_frames" << std::endl;
        return 2;
    }
    std::cout << "SNIFF frames=" << frames << " duration=" << duration << std::endl;
    for (std::size_t index = 0; index < feedback.size(); ++index) {
        std::cout << "SNIFF_RESULT leg=" << index / 4 + 1
                  << " joint=" << index % 4 + 1
                  << " min=" << std::fixed << std::setprecision(6) << min_position[index]
                  << " max=" << max_position[index]
                  << " range=" << max_position[index] - min_position[index]
                  << " torque_abs_max=" << max_abs_torque[index]
                  << " velocity_abs_max=" << max_abs_velocity[index]
                  << " velocity_signed_avg="
                  << (velocity_samples[index] > 0
                          ? sum_velocity[index] / velocity_samples[index]
                          : 0.0)
                  << " velocity_abs_avg="
                  << (velocity_samples[index] > 0
                          ? sum_abs_velocity[index] / velocity_samples[index]
                          : 0.0)
                  << " velocity_abs_avg_under10="
                  << (velocity_samples_under10[index] > 0
                          ? sum_abs_velocity_under10[index] /
                                velocity_samples_under10[index]
                          : 0.0)
                  << " velocity_outliers_gt10="
                  << velocity_outliers_gt10[index]
                  << " velocity_samples=" << velocity_samples[index]
                  << std::endl;
    }
    return 0;
}

struct MotionOptions {
    std::set<int> legs{1};
    std::set<int> joints{1};
    double amplitude{0.002};
    double frequency{0.05};
    double duration{5.0};
    int kp{20};
    int kd{1};
};

std::set<int> parse_number_set(const std::string& value, int minimum, int maximum) {
    std::set<int> result;
    std::istringstream stream(value);
    std::string item;
    while (std::getline(stream, item, ',')) {
        const int number = std::stoi(item);
        if (number < minimum || number > maximum) {
            throw std::runtime_error("selection out of range: " + item);
        }
        result.insert(number);
    }
    if (result.empty()) {
        throw std::runtime_error("empty selection");
    }
    return result;
}

MotionOptions parse_motion_options(int argc, char** argv) {
    MotionOptions options;
    for (int index = 2; index < argc; ++index) {
        const std::string name = argv[index];
        if (index + 1 >= argc) {
            throw std::runtime_error("missing value for " + name);
        }
        const std::string value = argv[++index];
        if (name == "--legs") {
            options.legs = parse_number_set(value, 1, 4);
        } else if (name == "--joints") {
            options.joints = parse_number_set(value, 1, 4);
        } else if (name == "--amplitude") {
            options.amplitude = std::stod(value);
        } else if (name == "--frequency") {
            options.frequency = std::stod(value);
        } else if (name == "--duration") {
            options.duration = std::stod(value);
        } else if (name == "--kp") {
            options.kp = std::stoi(value);
        } else if (name == "--kd") {
            options.kd = std::stoi(value);
        } else {
            throw std::runtime_error("unknown option: " + name);
        }
    }
    if (!(options.amplitude > 0.0 && options.amplitude <= 0.2)) {
        throw std::runtime_error("amplitude must be in (0, 0.2]");
    }
    if (!(options.frequency > 0.0 && options.frequency <= 1.0)) {
        throw std::runtime_error("frequency must be in (0, 1]");
    }
    if (!(options.duration > 0.0 && options.duration <= 120.0)) {
        throw std::runtime_error("duration must be in (0, 120]");
    }
    if (options.kp < 0 || options.kp > 1000 || options.kd < 0 || options.kd > 100) {
        throw std::runtime_error("gain out of range");
    }
    return options;
}

bool wait_for_feedback(
    RawEcanSocket& socket,
    std::array<JointUnit, kJointCount>& joints,
    int timeout_ms,
    int minimum_frames = 3) {
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(timeout_ms);
    std::vector<std::uint8_t> frame;
    int valid_frames = 0;
    while (std::chrono::steady_clock::now() < deadline && !g_stop_requested.load()) {
        if (socket.receive_frame(frame, 20) && parse_feedback(frame, joints)) {
            if (++valid_frames >= minimum_frames) {
                return true;
            }
        }
    }
    return false;
}

std::array<bool, kJointCount> make_selection(const MotionOptions& options) {
    std::array<bool, kJointCount> selected{};
    for (const int leg : options.legs) {
        for (const int joint : options.joints) {
            selected[static_cast<std::size_t>((leg - 1) * 4 + joint - 1)] = true;
        }
    }
    return selected;
}

void send_controls(
    RawEcanSocket& socket,
    const std::array<bool, kJointCount>& selected,
    std::uint16_t selected_control,
    std::uint8_t sequence) {
    auto units = make_units(1);
    for (std::size_t index = 0; index < units.size(); ++index) {
        if (selected[index]) {
            units[index].control = selected_control;
        }
    }
    socket.send_payload(make_joint_payload(units, sequence));
}

int motion_main(const MotionOptions& options) {
    RawEcanSocket socket("eth1");
    const auto selected = make_selection(options);
    constexpr std::uint8_t sequence = 1;
    std::cout << "READY interface=eth1 mac=" << mac_text(socket.source_mac()) << std::endl;
    socket.send_payload(make_init_payload());
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // The factory executable drains a complete ECAN feedback burst after
    // device-init and only then sends the 1 -> 17 -> 2 motor handshake.  Sending
    // the handshake before the bridge is ready is silently ignored.
    std::array<JointUnit, kJointCount> feedback{};
    if (!wait_for_feedback(socket, feedback, 1500)) {
        std::cerr << "ERROR init_feedback_timeout" << std::endl;
        return 2;
    }
    std::array<float, kJointCount> centers{};
    for (std::size_t index = 0; index < centers.size(); ++index) {
        centers[index] = feedback[index].position;
    }

    // Match the factory executable's all-joint motor handshake.
    const auto all_selected = [] {
        std::array<bool, kJointCount> value{};
        value.fill(true);
        return value;
    }();
    for (const std::uint16_t control : {1U, 17U, 2U}) {
        send_controls(socket, all_selected, control, sequence);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    std::ostringstream selection_text;
    bool first = true;
    for (std::size_t index = 0; index < selected.size(); ++index) {
        if (!selected[index]) {
            continue;
        }
        if (!first) {
            selection_text << ',';
        }
        first = false;
        selection_text << (index / 4 + 1) << ':' << (index % 4 + 1);
    }
    std::cout << "MOTION_START selected=" << selection_text.str()
              << " amplitude=" << options.amplitude
              << " frequency=" << options.frequency
              << " duration=" << options.duration
              << " kp=" << options.kp << " kd=" << options.kd << std::endl;
    for (std::size_t index = 0; index < selected.size(); ++index) {
        if (selected[index]) {
            std::cout << "CENTER leg=" << index / 4 + 1
                      << " joint=" << index % 4 + 1
                      << " position=" << std::fixed << std::setprecision(6)
                      << centers[index] << " torque=" << feedback[index].torque
                      << std::endl;
        }
    }

    const auto start = std::chrono::steady_clock::now();
    auto next_tick = start;
    auto next_log = start;
    std::array<float, kJointCount> min_position = centers;
    std::array<float, kJointCount> max_position = centers;
    std::array<float, kJointCount> max_abs_torque{};
    std::array<float, kJointCount> max_abs_velocity{};
    std::vector<std::uint8_t> frame;
    while (!g_stop_requested.load()) {
        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - start).count();
        if (elapsed >= options.duration) {
            break;
        }

        auto units = make_units(1);
        const double ramp = std::min(1.0, elapsed / 0.5);
        const double offset = ramp * options.amplitude *
            std::sin(2.0 * M_PI * options.frequency * elapsed);
        for (std::size_t index = 0; index < units.size(); ++index) {
            if (!selected[index]) {
                continue;
            }
            units[index].position = centers[index] + static_cast<float>(offset);
            units[index].velocity = 0.0F;
            units[index].torque = 0.0F;
            units[index].kp = static_cast<std::int16_t>(
                std::lround(ramp * static_cast<double>(options.kp)));
            units[index].kd = static_cast<std::int16_t>(options.kd);
            units[index].control = 4;
        }
        socket.send_payload(make_joint_payload(units, sequence));

        for (int receive_count = 0; receive_count < 32; ++receive_count) {
            if (!socket.receive_frame(frame, 0)) {
                break;
            }
            if (!parse_feedback(frame, feedback)) {
                continue;
            }
            for (std::size_t index = 0; index < selected.size(); ++index) {
                if (!selected[index]) {
                    continue;
                }
                min_position[index] = std::min(min_position[index], feedback[index].position);
                max_position[index] = std::max(max_position[index], feedback[index].position);
                max_abs_torque[index] = std::max(
                    max_abs_torque[index], std::abs(feedback[index].torque));
                max_abs_velocity[index] = std::max(
                    max_abs_velocity[index], std::abs(feedback[index].velocity));
            }
        }

        if (now >= next_log) {
            for (std::size_t index = 0; index < selected.size(); ++index) {
                if (selected[index]) {
                    std::cout << "LIVE t=" << std::fixed << std::setprecision(3) << elapsed
                              << " leg=" << index / 4 + 1
                              << " joint=" << index % 4 + 1
                              << " target=" << centers[index] + offset
                              << " actual=" << feedback[index].position
                              << " velocity=" << feedback[index].velocity
                              << " torque=" << feedback[index].torque << std::endl;
                }
            }
            next_log = now + std::chrono::milliseconds(250);
        }
        next_tick += std::chrono::milliseconds(5);
        std::this_thread::sleep_until(next_tick);
    }

    // One passive command is sufficient to remove position control; repeat it
    // to tolerate a dropped raw Ethernet packet.
    for (int repeat = 0; repeat < 3; ++repeat) {
        send_controls(socket, all_selected, 1, sequence);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    for (std::size_t index = 0; index < selected.size(); ++index) {
        if (selected[index]) {
            std::cout << "MOTION_RESULT leg=" << index / 4 + 1
                      << " joint=" << index % 4 + 1
                      << " min=" << std::fixed << std::setprecision(6) << min_position[index]
                      << " max=" << max_position[index]
                      << " range=" << max_position[index] - min_position[index]
                      << " torque_abs_max=" << max_abs_torque[index]
                      << " velocity_abs_max=" << max_abs_velocity[index] << std::endl;
        }
    }
    std::cout << "MOTION_DONE" << std::endl;
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        std::signal(SIGINT, request_stop);
        std::signal(SIGTERM, request_stop);
        if (argc == 1 || std::string(argv[1]) == "--read-only") {
            return read_only_main();
        }
        if (std::string(argv[1]) == "--move") {
            return motion_main(parse_motion_options(argc, argv));
        }
        if (std::string(argv[1]) == "--sniff") {
            const double duration = argc >= 3 ? std::stod(argv[2]) : 10.0;
            return sniff_main(duration);
        }
        std::cerr << "usage: cd1_direct_controller [--read-only | --move "
                     "--legs 1[,2] --joints 1[,2] --amplitude 0.002 "
                     "--frequency 0.05 --duration 5 --kp 20 --kd 1]"
                  << std::endl;
        return 64;
    } catch (const std::exception& error) {
        std::cerr << "ERROR " << error.what() << std::endl;
        return 1;
    }
}

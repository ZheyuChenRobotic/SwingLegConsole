#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

class BaseActor {
public:
    static void StartAllActors(void* argument);
    static void StopAllActors(void* argument);
};

namespace ecan {

struct JointUnit {
    std::uint8_t meta[4];
    float position;
    float velocity;
    float torque;
    // The vendor header names this union member ``motor_temp`` / ``driver_temp``
    // when it is feedback, and ``kp`` / ``kd`` only when it is a command.
    // This reader never calls SetJointsCMD, so report the received raw thermal
    // values explicitly instead of mislabelling them as controller gains.
    std::int16_t motor_temp_raw;
    std::int16_t driver_temp_raw;
    std::uint16_t control_word;
    std::uint16_t reserved;
};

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
    void GetJointsRawData(JointUnit (&joints)[32]);
};

static_assert(sizeof(Motor) == 160, "CD1 Motor ABI mismatch");

}  // namespace ecan

int main(int argc, char** argv) {
    using namespace std::chrono_literals;

    const std::string model = argc >= 2 ? argv[1] : "NULL";
    if (model != "NULL" && model != "CD1") {
        std::cerr << "usage: cd1_ecan_feedback_reader [NULL|CD1]" << std::endl;
        return 2;
    }
    std::cout << "READER_START interface=eth1 mode=listen-only model=" << model << std::endl;
    ecan::Motor motor("eth1", 96, 5, 1, 0UL);
    BaseActor::StartAllActors(nullptr);
    // This establishes only the SDK listener/model handshake.  The program
    // intentionally has no SetJointsCMD call, so no position/velocity/torque
    // target can be transmitted by this binary.
    motor.MotorEnable(model);
    std::this_thread::sleep_for(500ms);

    ecan::JointUnit joints[32]{};
    for (int sample = 0; sample < 20; ++sample) {
        std::memset(joints, 0, sizeof(joints));
        motor.GetJointsRawData(joints);
        std::cout << "SAMPLE " << sample << std::endl;
        for (std::size_t index = 0; index < std::size(joints); ++index) {
            const auto& joint = joints[index];
            const bool populated = joint.meta[0] != 0 || joint.meta[1] != 0 ||
                                   joint.meta[2] != 0 || joint.meta[3] != 0 ||
                                   joint.position != 0.0F || joint.velocity != 0.0F ||
                                   joint.torque != 0.0F || joint.control_word != 0;
            if (!populated) {
                continue;
            }
            std::cout << "J index=" << index
                      << " meta=" << static_cast<unsigned>(joint.meta[0]) << ','
                      << static_cast<unsigned>(joint.meta[1]) << ','
                      << static_cast<unsigned>(joint.meta[2]) << ','
                      << static_cast<unsigned>(joint.meta[3])
                      << std::fixed << std::setprecision(6)
                      << " position=" << joint.position
                      << " velocity=" << joint.velocity
                      << " torque=" << joint.torque
                      << " motor_temp_raw=" << joint.motor_temp_raw
                      << " driver_temp_raw=" << joint.driver_temp_raw
                      << " control=" << joint.control_word
                      << " reserved=" << joint.reserved
                      << std::endl;
        }
        std::this_thread::sleep_for(100ms);
    }

    std::cout << "READER_DONE" << std::endl;
    std::cout.flush();
    std::cerr.flush();
    std::_Exit(0);
}

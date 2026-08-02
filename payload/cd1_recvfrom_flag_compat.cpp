#define _GNU_SOURCE

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <dlfcn.h>
#include <sys/socket.h>

namespace {

using RecvFrom = ssize_t (*)(
    int,
    void*,
    std::size_t,
    int,
    sockaddr*,
    socklen_t*);

constexpr std::uint32_t kUnsupportedVendorFlag = 0x80000000U;
std::atomic<bool> announced{false};

RecvFrom real_recvfrom() {
    static RecvFrom function =
        reinterpret_cast<RecvFrom>(::dlsym(RTLD_NEXT, "recvfrom"));
    return function;
}

}  // namespace

extern "C" ssize_t recvfrom(
    int socket,
    void* buffer,
    std::size_t length,
    int flags,
    sockaddr* address,
    socklen_t* address_length) {
    RecvFrom function = real_recvfrom();
    if (function == nullptr) {
        errno = ENOSYS;
        return -1;
    }
    const std::uint32_t original = static_cast<std::uint32_t>(flags);
    const int compatible_flags =
        static_cast<int>(original & ~kUnsupportedVendorFlag);
    if (compatible_flags != flags &&
        !announced.exchange(true, std::memory_order_acq_rel)) {
        std::fprintf(
            stderr,
            "CD1_RECVFROM_COMPAT_ACTIVE original=0x%08x compatible=0x%08x\n",
            static_cast<unsigned int>(original),
            static_cast<unsigned int>(
                static_cast<std::uint32_t>(compatible_flags)));
        std::fflush(stderr);
    }
    return function(
        socket,
        buffer,
        length,
        compatible_flags,
        address,
        address_length);
}

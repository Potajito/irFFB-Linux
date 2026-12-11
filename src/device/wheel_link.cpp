#include "device/wheel_link.h"

#include "device/uinput_wheel.h"

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <fcntl.h>
#include <linux/input.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>

namespace irffb {
namespace {

constexpr uint64_t kActiveBit = 1ULL << 32;
constexpr uint32_t kEffectIdMask = 0xffffffffU;

constexpr int kScanIntervalMs = 500;
constexpr int kAttachedPollMs = 100;

constexpr uint16_t kEffectDirection = 0x4000;

int32_t deviceId(uint16_t vendor, uint16_t product) noexcept
{
    return (static_cast<int32_t>(vendor) << 16) | static_cast<int32_t>(product);
}

void sleepWhileRunning(const std::atomic<bool>& running, int ms)
{
    for (int waited = 0; waited < ms; waited += 50) {
        if (!running.load(std::memory_order_relaxed)) {
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

// Zeroes the constant-force effect and removes it. A device that was unplugged
// rejects all of this, which is fine.
void releaseEffect(int fd, int effect_id)
{
    ff_effect effect{};
    effect.type = FF_CONSTANT;
    effect.id = effect_id;
    effect.direction = kEffectDirection;
    ::ioctl(fd, EVIOCSFF, &effect);

    input_event stop{};
    stop.type = EV_FF;
    stop.code = static_cast<uint16_t>(effect_id);
    ::write(fd, &stop, sizeof(stop));
    ::ioctl(fd, EVIOCRMFF, effect_id);
}

} // namespace

WheelLink::~WheelLink()
{
    close();
}

bool WheelLink::reserve()
{
    close();
    fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    return fd_ >= 0;
}

bool WheelLink::open(const std::string& path)
{
    const int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        last_error_ = errno;
        return false;
    }

    auto fail = [this, fd](int err) {
        ::close(fd);
        last_error_ = err;
        return false;
    };

    std::string name = "Unknown";
    char name_buf[256] = "Unknown";
    if (::ioctl(fd, EVIOCGNAME(sizeof(name_buf)), name_buf) >= 0) {
        name = name_buf;
    }

    input_id id{};
    ::ioctl(fd, EVIOCGID, &id);

    AbsRange range;
    int32_t raw_x = 0;
    input_absinfo abs_info{};
    if (::ioctl(fd, EVIOCGABS(ABS_X), &abs_info) >= 0 && abs_info.maximum > abs_info.minimum) {
        range = AbsRange{abs_info.minimum, abs_info.maximum};
        raw_x = abs_info.value;
    }

    ff_effect effect{};
    effect.type = FF_CONSTANT;
    effect.id = -1;
    effect.direction = kEffectDirection;
    effect.replay.length = 0;
    effect.replay.delay = 0;
    effect.u.constant.level = 0;

    if (::ioctl(fd, EVIOCSFF, &effect) < 0) {
        return fail(errno);
    }

    input_event play{};
    play.type = EV_FF;
    play.code = static_cast<uint16_t>(effect.id);
    play.value = 1;
    if (::write(fd, &play, sizeof(play)) != static_cast<ssize_t>(sizeof(play))) {
        const int err = errno;
        ::ioctl(fd, EVIOCRMFF, effect.id);
        return fail(err);
    }

    // Publish everything the lock-free readers need before they can reach the
    // new device.
    abs_min_.store(range.min, std::memory_order_relaxed);
    abs_max_.store(range.max, std::memory_order_relaxed);
    position_norm_.store(EvdevWheel::normalizeAxis(raw_x, range.min, range.max), std::memory_order_relaxed);

    if (::dup3(fd, fd_, O_CLOEXEC) < 0) {
        const int err = errno;
        ::ioctl(fd, EVIOCRMFF, effect.id);
        return fail(err);
    }
    ::close(fd);

    path_ = path;
    name_ = name;
    attached_id_ = deviceId(id.vendor, id.product);
    effect_id_ = static_cast<int>(effect.id);
    return true;
}

void WheelLink::activate() noexcept
{
    slot_.store(kActiveBit | static_cast<uint64_t>(effect_id_), std::memory_order_release);
}

void WheelLink::close()
{
    if (fd_ < 0) {
        return;
    }
    const uint64_t slot = slot_.exchange(0);
    if (slot & kActiveBit) {
        releaseEffect(fd_, static_cast<int>(slot & kEffectIdMask));
    }
    ::close(fd_);
    fd_ = -1;
    path_.clear();
    name_.clear();
    attached_id_ = -1;
    effect_id_ = 0;
}

bool WheelLink::setForceDi(int32_t force_di) noexcept
{
    const uint64_t slot = slot_.load(std::memory_order_relaxed);
    if ((slot & kActiveBit) == 0) {
        return false;
    }

    ff_effect effect{};
    effect.type = FF_CONSTANT;
    effect.id = static_cast<int>(slot & kEffectIdMask);
    effect.direction = kEffectDirection;
    effect.u.constant.level = EvdevWheel::diToEvdev(force_di);
    return ::ioctl(fd_, EVIOCSFF, &effect) == 0;
}

WheelLink::AbsRange WheelLink::absRange() const noexcept
{
    return AbsRange{abs_min_.load(std::memory_order_relaxed), abs_max_.load(std::memory_order_relaxed)};
}

void runWheelForwardingLoop(WheelLink& link, UinputWheel& uinput, const std::atomic<bool>& running)
{
    constexpr size_t kMaxEvents = 32;
    struct input_event src_events[kMaxEvents];
    struct input_event out_events[kMaxEvents];

    while (running.load(std::memory_order_relaxed)) {
        if (!link.isConnected()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }

        struct pollfd pfd {};
        pfd.fd = link.fd();
        pfd.events = POLLIN;

        const int pr = ::poll(&pfd, 1, 20);
        if (pr < 0) {
            if (errno == EINTR) {
                continue;
            }
            // Neither spin on it nor give up for good: hand the wheel back to
            // the supervisor, which reattaches it from a clean state.
            link.markDisconnected();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        if (pr == 0) {
            continue;
        }

        // An unplugged device is always "ready", so poll() would return
        // immediately forever. Hand the wheel back to the supervisor instead of
        // retrying.
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            link.markDisconnected();
            continue;
        }
        if (!(pfd.revents & POLLIN)) {
            continue;
        }

        const ssize_t n = ::read(link.fd(), src_events, sizeof(src_events));
        if (n <= 0) {
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
                continue;
            }
            link.markDisconnected();
            continue;
        }

        const WheelLink::AbsRange range = link.absRange();

        const size_t count = static_cast<size_t>(n) / sizeof(struct input_event);
        size_t out_count = 0;

        for (size_t i = 0; i < count; ++i) {
            const auto& ev = src_events[i];
            if (ev.type == EV_ABS && ev.code == ABS_X) {
                const int32_t normalized = EvdevWheel::normalizeAxis(ev.value, range.min, range.max);
                link.updatePositionNormalized(normalized);
                out_events[out_count] = ev;
                out_events[out_count].value = normalized;
                ++out_count;
            } else if (ev.type == EV_ABS || ev.type == EV_KEY || ev.type == EV_SYN) {
                out_events[out_count] = ev;
                ++out_count;
            }
        }

        if (out_count > 0 && uinput.isOpen()) {
            uinput.sendEvents(out_events, out_count);
        }
    }
}

std::vector<std::string> rankWheelCandidates(const std::vector<EvdevDeviceInfo>& devs,
                                             const std::string& preferred_path,
                                             int32_t last_id)
{
    std::vector<std::string> ranked;
    std::vector<std::string> with_steering;
    std::vector<std::string> other;

    for (const auto& d : devs) {
        if (d.name.find("irFFB") != std::string::npos) {
            continue; // our own virtual wheel
        }
        if (!preferred_path.empty() && d.path == preferred_path) {
            return {d.path};
        }
        if (last_id >= 0 && deviceId(d.vendor, d.product) == last_id) {
            ranked.push_back(d.path);
        } else if (d.has_abs_x) {
            with_steering.push_back(d.path);
        } else {
            other.push_back(d.path);
        }
    }

    ranked.insert(ranked.end(), with_steering.begin(), with_steering.end());
    ranked.insert(ranked.end(), other.begin(), other.end());
    return ranked;
}

void runWheelSupervisorLoop(WheelLink& link, const WheelSupervisorConfig& config)
{
    const std::atomic<bool>& running = *config.running;
    bool was_connected = link.isConnected();

    while (running.load(std::memory_order_relaxed)) {
        const bool connected = link.isConnected();
        if (connected != was_connected) {
            was_connected = connected;
            if (!connected) {
                std::printf("[irffbd] Physical wheel disconnected; waiting for it to reappear\n");
            }
            if (config.on_change) {
                config.on_change();
            }
        }
        if (connected) {
            sleepWhileRunning(running, kAttachedPollMs);
            continue;
        }

        const std::vector<EvdevDeviceInfo> devs = config.enumerate();
        for (const std::string& path : rankWheelCandidates(devs, config.preferred_path, link.attachedId())) {
            if (!link.open(path)) {
                continue;
            }
            if (config.before_activate) {
                config.before_activate();
            }
            if (!running.load(std::memory_order_relaxed)) {
                break; // shutting down; close() will release the uploaded effect
            }
            link.activate();
            std::printf("[irffbd] Physical wheel ready: %s (%s)\n", link.path().c_str(), link.name().c_str());
            was_connected = true;
            if (config.on_change) {
                config.on_change();
            }
            break;
        }

        sleepWhileRunning(running, kScanIntervalMs);
    }
}

} // namespace irffb

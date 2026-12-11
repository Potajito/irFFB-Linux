#pragma once

#include "device/evdev_wheel.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace irffb {

class UinputWheel;

// The daemon's single, permanent descriptor for the physical wheel.
//
// Three kinds of users:
//   - supervisor thread: reserve() / open() / activate() / close() (slow syscalls)
//   - FFB thread:        setForceDi() / positionNormalized() (lock-free, never blocks)
//   - input thread:      fd() for poll()/read(), markDisconnected()
//
// The FFB and input threads only ever see the descriptor number reserved by
// reserve(); open() swaps what is behind it with dup3(), so they can never
// observe a closed or recycled descriptor number.
class WheelLink
{
public:
    WheelLink() = default;
    ~WheelLink();

    WheelLink(const WheelLink&) = delete;
    WheelLink& operator=(const WheelLink&) = delete;

    // Reserves the permanent descriptor. Until a wheel is attached it refers to
    // an eventfd that never becomes readable, so poll() on it just times out.
    bool reserve();

    // Opens `path`, uploads and starts a constant-force effect and makes that
    // handle the wheel. The other threads do not see it until activate().
    // Only call while no wheel is active. Returns false, leaving the previous
    // state untouched, if the device cannot be used as a wheel.
    bool open(const std::string& path);
    void activate() noexcept;

    // Stops the effect and releases the descriptor. Only once the other
    // threads have stopped.
    void close();

    bool isConnected() const noexcept { return slot_.load(std::memory_order_relaxed) != 0; }
    int fd() const noexcept { return fd_; }

    // Device open() attached last. Supervisor thread only.
    const std::string& path() const noexcept { return path_; }
    const std::string& name() const noexcept { return name_; }
    // vendor << 16 | product of that device, or -1 if there never was one.
    int32_t attachedId() const noexcept { return attached_id_; }
    // errno from the last open() that failed.
    int lastError() const noexcept { return last_error_; }

    // FFB thread: sets constant force in DI units [-10000, 10000]. No-op
    // without a wheel.
    bool setForceDi(int32_t force_di) noexcept;

    // FFB thread: last wheel position, normalized to [-32768, 32767].
    // 0 until a wheel has been seen.
    int32_t positionNormalized() const noexcept
    {
        return position_norm_.load(std::memory_order_relaxed);
    }

    // Steering axis range of the attached wheel. Valid from activate() until
    // markDisconnected().
    struct AbsRange {
        int32_t min = -32768;
        int32_t max = 32767;
    };
    AbsRange absRange() const noexcept;

    void updatePositionNormalized(int32_t normalized) noexcept
    {
        position_norm_.store(normalized, std::memory_order_relaxed);
    }

    // Input thread: the device behind fd() is gone. The FFB thread stops
    // writing and the supervisor thread starts looking for a wheel again.
    void markDisconnected() noexcept { slot_.store(0, std::memory_order_release); }

private:
    int fd_ = -1; // permanent; -1 only before reserve() / after close()
    std::string path_;
    std::string name_;
    int32_t attached_id_ = -1;
    int effect_id_ = 0; // of the device pending activate()
    int last_error_ = 0;

    // Bit 32 set = wheel active; low 32 bits = id of its constant-force effect.
    std::atomic<uint64_t> slot_{0};
    std::atomic<int32_t> abs_min_{-32768};
    std::atomic<int32_t> abs_max_{32767};
    std::atomic<int32_t> position_norm_{0};
};

// Forwards steering, buttons and pedals from the physical wheel to the virtual
// wheel until `running` is cleared. When the physical device disappears the link
// is marked disconnected and the loop idles until the supervisor attaches a new one.
void runWheelForwardingLoop(WheelLink& link, UinputWheel& uinput, const std::atomic<bool>& running);

// Orders FF-capable devices by how likely they are to be the wheel we want: the
// configured path, then the same model as the last wheel, then devices with a
// steering axis, then anything else. The daemon's own virtual wheel is excluded.
std::vector<std::string> rankWheelCandidates(const std::vector<EvdevDeviceInfo>& devs,
                                             const std::string& preferred_path,
                                             int32_t last_id);

struct WheelSupervisorConfig
{
    std::string preferred_path;
    const std::atomic<bool>* running = nullptr;
    // Runs with the wheel opened but not yet activated: nothing is forwarding
    // input at that point, so the virtual wheel can be rebuilt from it.
    std::function<void()> before_activate;
    // Runs on the supervisor thread whenever a wheel is attached or lost.
    std::function<void()> on_change;
    std::function<std::vector<EvdevDeviceInfo>()> enumerate = &EvdevWheel::enumerateFfDevices;
};

// Keeps a wheel attached to `link`: waits while one is connected, and scans for
// one every 500 ms while none is. The forwarding loop is what reports a loss.
void runWheelSupervisorLoop(WheelLink& link, const WheelSupervisorConfig& config);

} // namespace irffb

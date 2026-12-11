#pragma once

#include <atomic>
#include <cstdint>
#include <linux/input.h>
#include <string>
#include <vector>

namespace irffb {

struct EvdevDeviceInfo
{
    int event_num = -1;
    std::string path;
    std::string name;
    uint16_t vendor = 0;
    uint16_t product = 0;
    uint16_t version = 0;
    int max_effects = 0;
    bool has_constant = false;
    bool has_gain = false;
    bool has_abs_x = false; // exposes a steering axis
};

class EvdevWheel
{
public:
    EvdevWheel() = default;
    ~EvdevWheel();

    EvdevWheel(const EvdevWheel&) = delete;
    EvdevWheel& operator=(const EvdevWheel&) = delete;

    static std::vector<EvdevDeviceInfo> enumerateFfDevices();

    bool open(const std::string& path);
    void close();

    bool isOpen() const noexcept { return fd_ >= 0; }
    int fd() const noexcept { return fd_; }
    const std::string& path() const noexcept { return path_; }
    const std::string& name() const noexcept { return name_; }

    // Sets constant force in DI units [-10000, 10000] (scaled to [-32767, 32767]).
    bool setForceDi(int32_t force_di);

    // Sets constant force directly in Linux evdev units [-32767, 32767].
    bool setForceRaw(int16_t level);

    // Drains pending EV_ABS/ABS_X events and returns the latest wheel position
    // normalized to [-32768, 32767].
    int32_t pollPositionNormalized();

    // Returns normalized position from cached atomic value (0 syscalls/locks).
    int32_t getPositionNormalized() const noexcept { return normalizeAbsX(last_abs_x_.load(std::memory_order_relaxed)); }

    // Updates cached raw abs value and normalizes raw abs value.
    void updateAbsX(int32_t raw) noexcept { last_abs_x_.store(raw, std::memory_order_relaxed); }
    int32_t normalizeAbsX(int32_t raw) const noexcept;

    // Maps an axis value from [min, max] onto the virtual wheel's [-32768, 32767].
    static int32_t normalizeAxis(int32_t raw, int32_t min, int32_t max) noexcept;

    static int16_t diToEvdev(int32_t force_di) noexcept;
    static int32_t evdevToDi(int32_t force_evdev) noexcept;

private:
    bool playEffect(int value);

    int fd_ = -1;
    std::string path_;
    std::string name_;
    ff_effect effect_{};
    bool effect_uploaded_ = false;
    int32_t abs_min_ = -32768;
    int32_t abs_max_ = 32767;
    std::atomic<int32_t> last_abs_x_{0};
    int16_t last_level_ = 0;
};

} // namespace irffb

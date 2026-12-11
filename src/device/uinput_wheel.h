#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

struct input_event;

namespace irffb {

struct FfPacket
{
    uint16_t effect_id = 0;
    uint16_t type = 0;
    int16_t level = 0;
    uint16_t direction = 0;
    bool playing = false;
    int32_t signed_force = 0;
    uint64_t timestamp_ns = 0;
};

class UinputWheel
{
public:
    struct Axis
    {
        uint16_t code = 0;
        int32_t min = 0;
        int32_t max = 0;
    };

    struct Config
    {
        std::string name = "irFFB Virtual Wheel";
        uint16_t vendor_id = 0x1209;
        uint16_t product_id = 0xffb0;
        uint16_t version = 0x0100;
        int32_t abs_min = -32768;
        int32_t abs_max = 32767;
        uint32_t ff_effects_max = 16;
        std::vector<Axis> extra_axes;
    };

    using PacketCallback = std::function<void(const FfPacket&)>;
    using GainCallback = std::function<void(uint16_t gain)>;

    UinputWheel() = default;
    ~UinputWheel();

    UinputWheel(const UinputWheel&) = delete;
    UinputWheel& operator=(const UinputWheel&) = delete;

    bool create();
    bool create(const Config& config, int source_fd = -1);
    void destroy();

    bool isOpen() const { return fd_ >= 0; }
    int fd() const { return fd_; }
    const std::string& sysname() const { return sysname_; }
    const std::string& eventDevicePath() const { return event_path_; }

    bool sendSteering(int32_t value);
    bool sendEvent(uint16_t type, uint16_t code, int32_t value);
    bool sendEvents(const struct input_event* events, size_t count);
    bool sendSyn();

    int pollEvents(int timeout_ms,
                   const PacketCallback& on_packet = nullptr,
                   const GainCallback& on_gain = nullptr);

    int32_t currentForce() const { return current_force_; }
    uint16_t currentGain() const { return gain_; }

private:
    static uint64_t monotonicNowNs();
    static int32_t computeSignedForce(int16_t level, uint16_t direction);
    static std::string resolveEventPath(const std::string& sysname);

    void handleUpload(uint32_t request_id, const PacketCallback& on_packet);
    void handleErase(uint32_t request_id, const PacketCallback& on_packet);
    void recomputeCurrentForce();

    struct EffectSlot
    {
        bool allocated = false;
        bool playing = false;
        uint16_t type = 0;
        int16_t level = 0;
        uint16_t direction = 0;
    };

    static constexpr size_t kMaxEffects = 64;

    int fd_ = -1;
    std::string sysname_;
    std::string event_path_;
    uint32_t ff_effects_max_ = 16;
    EffectSlot slots_[kMaxEffects]{};
    int32_t current_force_ = 0;
    uint16_t gain_ = 0xFFFF;
    mutable std::mutex write_mtx_;
};

} // namespace irffb

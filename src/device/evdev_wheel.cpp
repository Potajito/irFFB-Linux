#include "device/evdev_wheel.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace irffb {
namespace {

constexpr bool testBit(unsigned long bit, const unsigned long* array) noexcept
{
    const size_t bits_per_long = sizeof(unsigned long) * 8;
    return (array[bit / bits_per_long] >> (bit % bits_per_long)) & 1UL;
}

template <size_t MaxBit>
using BitArray = unsigned long[(MaxBit / (sizeof(unsigned long) * 8)) + 1];

int parseEventNumber(const char* name) noexcept
{
    if (std::strncmp(name, "event", 5) != 0) {
        return -1;
    }
    char* end = nullptr;
    const long val = std::strtol(name + 5, &end, 10);
    if (end == name + 5 || *end != '\0' || val < 0) {
        return -1;
    }
    return static_cast<int>(val);
}

} // namespace

EvdevWheel::~EvdevWheel()
{
    close();
}

std::vector<EvdevDeviceInfo> EvdevWheel::enumerateFfDevices()
{
    std::vector<EvdevDeviceInfo> devices;
    DIR* dir = ::opendir("/dev/input");
    if (!dir) {
        return devices;
    }

    struct Entry {
        int num;
        std::string path;
    };
    std::vector<Entry> entries;

    while (const dirent* ent = ::readdir(dir)) {
        const int num = parseEventNumber(ent->d_name);
        if (num >= 0) {
            entries.push_back({num, std::string("/dev/input/") + ent->d_name});
        }
    }
    ::closedir(dir);

    std::sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) {
        return a.num < b.num;
    });

    for (const auto& entry : entries) {
        const int fd = ::open(entry.path.c_str(), O_RDONLY | O_NONBLOCK);
        if (fd < 0) {
            continue;
        }

        BitArray<EV_MAX> ev_bits{};
        BitArray<FF_MAX> ff_bits{};
        BitArray<ABS_MAX> abs_bits{};
        if (::ioctl(fd, EVIOCGBIT(0, sizeof(ev_bits)), ev_bits) >= 0 &&
            testBit(EV_FF, ev_bits) &&
            ::ioctl(fd, EVIOCGBIT(EV_FF, sizeof(ff_bits)), ff_bits) >= 0 &&
            testBit(FF_CONSTANT, ff_bits)) {

            EvdevDeviceInfo info;
            info.event_num = entry.num;
            info.path = entry.path;
            info.has_abs_x =
                ::ioctl(fd, EVIOCGBIT(EV_ABS, sizeof(abs_bits)), abs_bits) >= 0 &&
                testBit(ABS_X, abs_bits);

            char name_buf[256] = "Unknown";
            if (::ioctl(fd, EVIOCGNAME(sizeof(name_buf)), name_buf) >= 0) {
                info.name = name_buf;
            } else {
                info.name = "Unknown";
            }

            input_id id{};
            if (::ioctl(fd, EVIOCGID, &id) >= 0) {
                info.vendor = id.vendor;
                info.product = id.product;
                info.version = id.version;
            }

            int max_fx = 0;
            if (::ioctl(fd, EVIOCGEFFECTS, &max_fx) >= 0) {
                info.max_effects = max_fx;
            }

            info.has_constant = testBit(FF_CONSTANT, ff_bits);
            info.has_gain = testBit(FF_GAIN, ff_bits);
            devices.push_back(std::move(info));
        }

        ::close(fd);
    }

    return devices;
}

bool EvdevWheel::open(const std::string& path)
{
    close();

    fd_ = ::open(path.c_str(), O_RDWR | O_NONBLOCK);
    if (fd_ < 0) {
        return false;
    }

    path_ = path;

    char name_buf[256] = "Unknown";
    if (::ioctl(fd_, EVIOCGNAME(sizeof(name_buf)), name_buf) >= 0) {
        name_ = name_buf;
    } else {
        name_ = "Unknown";
    }

    input_absinfo abs_info{};
    if (::ioctl(fd_, EVIOCGABS(ABS_X), &abs_info) >= 0 && abs_info.maximum > abs_info.minimum) {
        abs_min_ = abs_info.minimum;
        abs_max_ = abs_info.maximum;
        last_abs_x_.store(abs_info.value, std::memory_order_relaxed);
    } else {
        abs_min_ = -32768;
        abs_max_ = 32767;
        last_abs_x_.store(0, std::memory_order_relaxed);
    }

    effect_ = ff_effect{};
    effect_.type = FF_CONSTANT;
    effect_.id = -1;
    effect_.direction = 0x4000;
    effect_.trigger.button = 0;
    effect_.trigger.interval = 0;
    effect_.replay.length = 0;
    effect_.replay.delay = 0;
    effect_.u.constant.level = 0;

    if (::ioctl(fd_, EVIOCSFF, &effect_) < 0) {
        std::perror("EvdevWheel: initial EVIOCSFF failed");
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    effect_uploaded_ = true;

    if (!playEffect(1)) {
        close();
        return false;
    }

    last_level_ = 0;
    return true;
}

void EvdevWheel::close()
{
    if (fd_ >= 0) {
        if (effect_uploaded_) {
            setForceRaw(0);
            playEffect(0);
            ::ioctl(fd_, EVIOCRMFF, effect_.id);
            effect_uploaded_ = false;
        }
        ::close(fd_);
        fd_ = -1;
    }
    path_.clear();
    name_.clear();
    last_level_ = 0;
    last_abs_x_.store(0, std::memory_order_relaxed);
}

bool EvdevWheel::playEffect(int value)
{
    if (fd_ < 0 || !effect_uploaded_) {
        return false;
    }
    input_event ev{};
    ev.type = EV_FF;
    ev.code = static_cast<uint16_t>(effect_.id);
    ev.value = value;
    return ::write(fd_, &ev, sizeof(ev)) == static_cast<ssize_t>(sizeof(ev));
}

bool EvdevWheel::setForceDi(int32_t force_di)
{
    return setForceRaw(diToEvdev(force_di));
}

bool EvdevWheel::setForceRaw(int16_t level)
{
    if (fd_ < 0 || !effect_uploaded_) {
        return false;
    }
    effect_.u.constant.level = level;
    if (::ioctl(fd_, EVIOCSFF, &effect_) < 0) {
        return false;
    }
    last_level_ = level;
    return true;
}

int32_t EvdevWheel::pollPositionNormalized()
{
    if (fd_ < 0) {
        return 0;
    }

    input_event ev{};
    while (::read(fd_, &ev, sizeof(ev)) == static_cast<ssize_t>(sizeof(ev))) {
        if (ev.type == EV_ABS && ev.code == ABS_X) {
            last_abs_x_.store(ev.value, std::memory_order_relaxed);
        }
    }

    return normalizeAbsX(last_abs_x_.load(std::memory_order_relaxed));
}

int32_t EvdevWheel::normalizeAbsX(int32_t raw) const noexcept
{
    return normalizeAxis(raw, abs_min_, abs_max_);
}

int32_t EvdevWheel::normalizeAxis(int32_t raw, int32_t min, int32_t max) noexcept
{
    const int64_t span = static_cast<int64_t>(max) - static_cast<int64_t>(min);
    if (span <= 0) {
        return 0;
    }
    const double norm = static_cast<double>(raw - min) / static_cast<double>(span);
    const int32_t scaled = static_cast<int32_t>(std::lround(norm * 65535.0)) - 32768;
    return std::clamp(scaled, -32768, 32767);
}

int16_t EvdevWheel::diToEvdev(int32_t force_di) noexcept
{
    const int32_t clamped = std::clamp(force_di, -10000, 10000);
    return static_cast<int16_t>(std::clamp<int32_t>(
        static_cast<int32_t>(std::lround(static_cast<double>(clamped) * (32767.0 / 10000.0))),
        -32767, 32767));
}

int32_t EvdevWheel::evdevToDi(int32_t force_evdev) noexcept
{
    const int32_t clamped = std::clamp(force_evdev, -32767, 32767);
    return std::clamp<int32_t>(
        static_cast<int32_t>(std::lround(static_cast<double>(clamped) * (10000.0 / 32767.0))),
        -10000, 10000);
}

} // namespace irffb

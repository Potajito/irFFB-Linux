#include "device/uinput_wheel.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <linux/input.h>
#include <linux/uinput.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

namespace irffb {

UinputWheel::~UinputWheel()
{
    destroy();
}

uint64_t UinputWheel::monotonicNowNs()
{
    struct timespec ts {};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

int32_t UinputWheel::computeSignedForce(int16_t level, uint16_t direction)
{
    constexpr double kPi = 3.14159265358979323846;
    const double angle = (static_cast<double>(direction) * 2.0 * kPi) / 65536.0;
    const double proj = std::sin(angle);
    if (std::abs(proj) < 1e-4) {
        return static_cast<int32_t>(level);
    }
    return static_cast<int32_t>(std::lround(static_cast<double>(level) * proj));
}

std::string UinputWheel::resolveEventPath(const std::string& sysname)
{
    if (sysname.empty()) {
        return {};
    }

    const std::string sys_dir = "/sys/devices/virtual/input/" + sysname;
    DIR* dir = ::opendir(sys_dir.c_str());
    if (!dir) {
        return {};
    }

    std::string result;
    while (const dirent* ent = ::readdir(dir)) {
        if (std::strncmp(ent->d_name, "event", 5) == 0) {
            result = std::string("/dev/input/") + ent->d_name;
            break;
        }
    }
    ::closedir(dir);
    return result;
}

bool UinputWheel::create()
{
    return create(Config{}, -1);
}

bool UinputWheel::create(const Config& config, int source_fd)
{
    destroy();

    fd_ = ::open("/dev/uinput", O_RDWR | O_NONBLOCK);
    if (fd_ < 0) {
        std::perror("open(/dev/uinput)");
        return false;
    }

    ff_effects_max_ = std::clamp<uint32_t>(config.ff_effects_max, 1, static_cast<uint32_t>(kMaxEffects));

    auto fail = [this](const char* what) {
        std::perror(what);
        destroy();
        return false;
    };

    // Event types: ABS (steering), KEY (so udev/SDL2/Wine classifies as joystick), FF
    if (::ioctl(fd_, UI_SET_EVBIT, EV_ABS) < 0) return fail("UI_SET_EVBIT(EV_ABS)");
    if (::ioctl(fd_, UI_SET_EVBIT, EV_KEY) < 0) return fail("UI_SET_EVBIT(EV_KEY)");
    if (::ioctl(fd_, UI_SET_EVBIT, EV_FF) < 0) return fail("UI_SET_EVBIT(EV_FF)");

    // Steering axis (ABS_X)
    if (::ioctl(fd_, UI_SET_ABSBIT, ABS_X) < 0) return fail("UI_SET_ABSBIT(ABS_X)");

    // D-Pad Hat axes
    if (::ioctl(fd_, UI_SET_ABSBIT, ABS_HAT0X) < 0) return fail("UI_SET_ABSBIT(ABS_HAT0X)");
    if (::ioctl(fd_, UI_SET_ABSBIT, ABS_HAT0Y) < 0) return fail("UI_SET_ABSBIT(ABS_HAT0Y)");

    // Clone button bits from source physical device if provided
    if (source_fd >= 0) {
        uint8_t key_bits[(KEY_MAX + 7) / 8]{};
        if (::ioctl(source_fd, EVIOCGBIT(EV_KEY, sizeof(key_bits)), key_bits) >= 0) {
            for (int code = 0; code <= KEY_MAX; ++code) {
                // IMPORTANT: NEVER register BTN_GAMEPAD (0x130..0x13f / BTN_SOUTH..BTN_THUMBR) on a steering wheel!
                // Wine's winebus.sys and Steam-runtime use BTN_GAMEPAD to classify devices as
                // XInput gamepads (WINEXINPUT), which strips DirectInput steering wheel support!
                if (code >= BTN_GAMEPAD && code <= BTN_THUMBR) {
                    continue;
                }
                if ((key_bits[code / 8] >> (code % 8)) & 1) {
                    ::ioctl(fd_, UI_SET_KEYBIT, code);
                }
            }
        }
    }

    // Always ensure standard joystick and wheel buttons are registered (never gamepad buttons)
    for (int code = BTN_JOYSTICK; code <= BTN_JOYSTICK + 15; ++code) {
        ::ioctl(fd_, UI_SET_KEYBIT, code);
    }
    ::ioctl(fd_, UI_SET_KEYBIT, BTN_GEAR_DOWN);
    ::ioctl(fd_, UI_SET_KEYBIT, BTN_GEAR_UP);
    for (int code = BTN_TRIGGER_HAPPY1; code <= BTN_TRIGGER_HAPPY16; ++code) {
        ::ioctl(fd_, UI_SET_KEYBIT, code);
    }

    // Force feedback capabilities
    if (::ioctl(fd_, UI_SET_FFBIT, FF_CONSTANT) < 0) return fail("UI_SET_FFBIT(FF_CONSTANT)");
    if (::ioctl(fd_, UI_SET_FFBIT, FF_GAIN) < 0) return fail("UI_SET_FFBIT(FF_GAIN)");

    struct uinput_abs_setup abs_setup {};
    abs_setup.code = ABS_X;
    abs_setup.absinfo.value = 0;
    abs_setup.absinfo.minimum = config.abs_min;
    abs_setup.absinfo.maximum = config.abs_max;
    abs_setup.absinfo.fuzz = 0;
    abs_setup.absinfo.flat = 0;
    abs_setup.absinfo.resolution = 0;
    if (::ioctl(fd_, UI_ABS_SETUP, &abs_setup) < 0) return fail("UI_ABS_SETUP(ABS_X)");

    struct uinput_abs_setup hat_setup {};
    hat_setup.absinfo.minimum = -1;
    hat_setup.absinfo.maximum = 1;
    hat_setup.absinfo.fuzz = 0;
    hat_setup.absinfo.flat = 0;
    hat_setup.absinfo.resolution = 0;

    hat_setup.code = ABS_HAT0X;
    if (::ioctl(fd_, UI_ABS_SETUP, &hat_setup) < 0) return fail("UI_ABS_SETUP(ABS_HAT0X)");
    hat_setup.code = ABS_HAT0Y;
    if (::ioctl(fd_, UI_ABS_SETUP, &hat_setup) < 0) return fail("UI_ABS_SETUP(ABS_HAT0Y)");

    for (const Axis& axis : config.extra_axes) {
        if (::ioctl(fd_, UI_SET_ABSBIT, axis.code) < 0) return fail("UI_SET_ABSBIT(extra)");
        struct uinput_abs_setup extra {};
        extra.code = axis.code;
        extra.absinfo.minimum = axis.min;
        extra.absinfo.maximum = axis.max;
        if (::ioctl(fd_, UI_ABS_SETUP, &extra) < 0) return fail("UI_ABS_SETUP(extra)");
    }

    // Clone additional ABS axes (e.g. throttle, brake, clutch) from source device if provided
    if (source_fd >= 0) {
        uint8_t abs_bits[(ABS_MAX + 7) / 8]{};
        if (::ioctl(source_fd, EVIOCGBIT(EV_ABS, sizeof(abs_bits)), abs_bits) >= 0) {
            for (int code = 0; code <= ABS_MAX; ++code) {
                if (code == ABS_X || code == ABS_HAT0X || code == ABS_HAT0Y) {
                    continue; // Already configured with custom ranges above
                }
                if ((abs_bits[code / 8] >> (code % 8)) & 1) {
                    struct input_absinfo src_info {};
                    if (::ioctl(source_fd, EVIOCGABS(code), &src_info) >= 0) {
                        if (::ioctl(fd_, UI_SET_ABSBIT, code) >= 0) {
                            struct uinput_abs_setup extra_abs {};
                            extra_abs.code = static_cast<uint16_t>(code);
                            extra_abs.absinfo = src_info;
                            ::ioctl(fd_, UI_ABS_SETUP, &extra_abs);
                        }
                    }
                }
            }
        }
    }

    struct uinput_setup setup {};
    setup.id.bustype = BUS_USB;
    setup.id.vendor = config.vendor_id;
    setup.id.product = config.product_id;
    setup.id.version = config.version;
    setup.ff_effects_max = ff_effects_max_;
    std::snprintf(setup.name, UINPUT_MAX_NAME_SIZE, "%s", config.name.c_str());

    if (::ioctl(fd_, UI_DEV_SETUP, &setup) < 0) return fail("UI_DEV_SETUP");
    if (::ioctl(fd_, UI_DEV_CREATE) < 0) return fail("UI_DEV_CREATE");

    char sys_buf[64]{};
    if (::ioctl(fd_, UI_GET_SYSNAME(sizeof(sys_buf)), sys_buf) >= 0) {
        sysname_ = sys_buf;
        event_path_ = resolveEventPath(sysname_);
    }

    return true;
}

void UinputWheel::destroy()
{
    if (fd_ >= 0) {
        ::ioctl(fd_, UI_DEV_DESTROY);
        ::close(fd_);
        fd_ = -1;
    }
    sysname_.clear();
    event_path_.clear();
    current_force_ = 0;
    gain_ = 0xFFFF;
    for (auto& slot : slots_) {
        slot = EffectSlot{};
    }
}

bool UinputWheel::sendEvents(const struct input_event* events, size_t count)
{
    if (fd_ < 0 || !events || count == 0) {
        return false;
    }
    std::lock_guard<std::mutex> lk(write_mtx_);
    const size_t total_bytes = count * sizeof(struct input_event);
    const ssize_t n = ::write(fd_, events, total_bytes);
    return n == static_cast<ssize_t>(total_bytes);
}

bool UinputWheel::sendEvent(uint16_t type, uint16_t code, int32_t value)
{
    struct input_event ev{};
    ev.type = type;
    ev.code = code;
    ev.value = value;
    return sendEvents(&ev, 1);
}

bool UinputWheel::sendSyn()
{
    return sendEvent(EV_SYN, SYN_REPORT, 0);
}

bool UinputWheel::sendSteering(int32_t value)
{
    struct input_event events[2]{};
    events[0].type = EV_ABS;
    events[0].code = ABS_X;
    events[0].value = value;

    events[1].type = EV_SYN;
    events[1].code = SYN_REPORT;
    events[1].value = 0;

    return sendEvents(events, 2);
}

void UinputWheel::recomputeCurrentForce()
{
    int32_t total = 0;
    for (uint32_t i = 0; i < ff_effects_max_; ++i) {
        const auto& s = slots_[i];
        if (s.allocated && s.playing && s.type == FF_CONSTANT) {
            total += computeSignedForce(s.level, s.direction);
        }
    }
    current_force_ = std::clamp<int32_t>(total, -32767, 32767);
}

void UinputWheel::handleUpload(uint32_t request_id, const PacketCallback& on_packet)
{
    struct uinput_ff_upload upload {};
    upload.request_id = request_id;
    if (::ioctl(fd_, UI_BEGIN_FF_UPLOAD, &upload) < 0) {
        std::perror("UI_BEGIN_FF_UPLOAD");
        return;
    }

    const int32_t id = upload.effect.id;
    if (id >= 0 && static_cast<uint32_t>(id) < ff_effects_max_) {
        auto& slot = slots_[id];
        slot.allocated = true;
        slot.type = upload.effect.type;
        slot.direction = upload.effect.direction;
        if (upload.effect.type == FF_CONSTANT) {
            slot.level = upload.effect.u.constant.level;
        }
        recomputeCurrentForce();

        if (on_packet) {
            FfPacket pkt{};
            pkt.effect_id = static_cast<uint16_t>(id);
            pkt.type = slot.type;
            pkt.level = slot.level;
            pkt.direction = slot.direction;
            pkt.playing = slot.playing;
            pkt.signed_force = computeSignedForce(slot.level, slot.direction);
            pkt.timestamp_ns = monotonicNowNs();
            on_packet(pkt);
        }
        upload.retval = 0;
    } else {
        upload.retval = -EINVAL;
    }

    if (::ioctl(fd_, UI_END_FF_UPLOAD, &upload) < 0) {
        std::perror("UI_END_FF_UPLOAD");
    }
}

void UinputWheel::handleErase(uint32_t request_id, const PacketCallback& on_packet)
{
    struct uinput_ff_erase erase {};
    erase.request_id = request_id;
    if (::ioctl(fd_, UI_BEGIN_FF_ERASE, &erase) < 0) {
        std::perror("UI_BEGIN_FF_ERASE");
        return;
    }

    if (erase.effect_id < ff_effects_max_) {
        auto& slot = slots_[erase.effect_id];
        slot = EffectSlot{};
        recomputeCurrentForce();

        if (on_packet) {
            FfPacket pkt{};
            pkt.effect_id = static_cast<uint16_t>(erase.effect_id);
            pkt.type = FF_CONSTANT;
            pkt.playing = false;
            pkt.signed_force = 0;
            pkt.timestamp_ns = monotonicNowNs();
            on_packet(pkt);
        }
        erase.retval = 0;
    } else {
        erase.retval = -EINVAL;
    }

    if (::ioctl(fd_, UI_END_FF_ERASE, &erase) < 0) {
        std::perror("UI_END_FF_ERASE");
    }
}

int UinputWheel::pollEvents(int timeout_ms,
                            const PacketCallback& on_packet,
                            const GainCallback& on_gain)
{
    if (fd_ < 0) {
        return -1;
    }

    struct pollfd pfd {};
    pfd.fd = fd_;
    pfd.events = POLLIN;

    const int pr = ::poll(&pfd, 1, timeout_ms);
    if (pr < 0) {
        if (errno == EINTR) {
            return 0;
        }
        std::perror("poll(/dev/uinput)");
        return -1;
    }
    if (pr == 0) {
        return 0;
    }

    int count = 0;
    struct input_event ev {};
    while (true) {
        const ssize_t n = ::read(fd_, &ev, sizeof(ev));
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            if (errno == EINTR) {
                continue;
            }
            std::perror("read(/dev/uinput)");
            return -1;
        }
        if (n != static_cast<ssize_t>(sizeof(ev))) {
            break;
        }

        ++count;

        if (ev.type == EV_UINPUT) {
            if (ev.code == UI_FF_UPLOAD) {
                handleUpload(static_cast<uint32_t>(ev.value), on_packet);
            } else if (ev.code == UI_FF_ERASE) {
                handleErase(static_cast<uint32_t>(ev.value), on_packet);
            }
        } else if (ev.type == EV_FF) {
            if (ev.code == FF_GAIN) {
                gain_ = static_cast<uint16_t>(std::clamp<int32_t>(ev.value, 0, 0xFFFF));
                if (on_gain) {
                    on_gain(gain_);
                }
            } else if (ev.code < ff_effects_max_) {
                auto& slot = slots_[ev.code];
                slot.playing = (ev.value > 0);
                recomputeCurrentForce();

                if (on_packet) {
                    FfPacket pkt{};
                    pkt.effect_id = ev.code;
                    pkt.type = slot.type;
                    pkt.level = slot.level;
                    pkt.direction = slot.direction;
                    pkt.playing = slot.playing;
                    pkt.signed_force = slot.playing
                        ? computeSignedForce(slot.level, slot.direction)
                        : 0;
                    pkt.timestamp_ns = monotonicNowNs();
                    on_packet(pkt);
                }
            }
        }
    }

    return count;
}

} // namespace irffb

#include "config/settings.h"
#include "daemon/ipc_server.h"
#include "device/uinput_wheel.h"
#include "device/wheel_link.h"
#include "dsp/car_profiles.h"
#include "dsp/ffb_engine.h"
#include "telemetry/irsdk_linux.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <mutex>
#include <pthread.h>
#include <sched.h>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

using namespace irffb;

std::atomic<bool> g_running{true};

void handleSignal(int)
{
    g_running.store(false, std::memory_order_relaxed);
}

// Lock-free seqlock for DspSettings: writer is serialized by config_mutex,
// reader is the 720 Hz RT thread (never blocks).
struct SharedDspConfig
{
    std::atomic<uint64_t> seq{0};
    DspSettings data{};

    void store(const DspSettings& s) noexcept
    {
        const uint64_t cur = seq.load(std::memory_order_relaxed);
        seq.store(cur + 1, std::memory_order_release); // odd = writing
        data = s;
        seq.store(cur + 2, std::memory_order_release); // even = committed
    }

    DspSettings load() const noexcept
    {
        for (;;) {
            const uint64_t s1 = seq.load(std::memory_order_acquire);
            if (s1 & 1ULL) {
                continue;
            }
            const DspSettings copy = data;
            std::atomic_thread_fence(std::memory_order_acquire);
            const uint64_t s2 = seq.load(std::memory_order_relaxed);
            if (s1 == s2) {
                return copy;
            }
        }
    }
};

struct TelemetrySlot
{
    TelemetryFrame frame{};
    const UndersteerCoefs* us_coefs = nullptr;
    const EmpiricalCalibrationProfile* empirical_profile = nullptr;
};

// Single-producer (telemetry thread) / single-consumer (RT FFB thread) double buffer.
struct SharedTelemetryInput
{
    std::array<TelemetrySlot, 2> slots{};
    std::atomic<uint64_t> version{0};

    void publish(const TelemetryFrame& frame,
                 const UndersteerCoefs* coefs,
                 const EmpiricalCalibrationProfile* empirical_profile = nullptr) noexcept
    {
        const uint64_t next_ver = version.load(std::memory_order_relaxed) + 1;
        TelemetrySlot& dst = slots[next_ver & 1ULL];
        dst.frame = frame;
        dst.us_coefs = coefs;
        dst.empirical_profile = empirical_profile;
        version.store(next_ver, std::memory_order_release);
    }

    bool consumeIfNew(uint64_t& last_ver, TelemetrySlot& out) noexcept
    {
        const uint64_t cur = version.load(std::memory_order_acquire);
        if (cur == last_ver) {
            return false;
        }
        out = slots[cur & 1ULL];
        last_ver = cur;
        return true;
    }
};

// Hand-off to the FFB thread, which owns the virtual wheel. It services the
// request at the top of its loop, between packets, and always answers: with a
// result, or by clearing it on the way out.
struct VirtualWheelRebuild
{
    std::atomic<int> source_fd{-1}; // fd to clone pedals/buttons from
    std::atomic<bool> done{false};
    std::atomic<bool> ok{false};
};

struct SharedRtMetrics
{
    std::atomic<int32_t> raw_di{0};
    std::atomic<int32_t> out_di{0};
    std::atomic<bool> clipped{false};
    std::atomic<uint64_t> clip_count{0};
    std::atomic<uint64_t> sample_count{0};
    std::atomic<bool> reset_clip_req{false};

    // Phase 4 metrics
    std::atomic<float> yaw_rate_norm{0.0f};
    std::atomic<float> expected_yaw_rate{0.0f};
    std::atomic<float> delta_yaw_rate{0.0f};
    std::atomic<float> understeer_pct{0.0f};
    std::atomic<bool> crash_active{false};
    std::atomic<bool> curb_active{false};
    std::atomic<float> protection_scale{1.0f};
    std::atomic<float> lead_ms{0.0f};
};

struct SharedDisplayTelemetry
{
    std::mutex mtx;
    bool connected = false;
    bool on_track = false;
    std::string car;
    float rpm = 0.0f;
    float redline = 0.0f;
    float speed = 0.0f;
    bool calibrated = false;
    std::string calibration_profile;
};

struct VarSlot
{
    int offset = -1;
    int count = 0;
};

VarSlot findVar(const IrsdkMirror& mirror, const char* name)
{
    VarSlot slot;
    const int idx = mirror.varNameToIndex(name);
    if (idx < 0) {
        return slot;
    }
    const irsdk_varHeader* vh = mirror.getVarHeaderEntry(idx);
    if (!vh) {
        return slot;
    }
    slot.offset = vh->offset;
    slot.count = vh->count;
    return slot;
}

float readFloat(const std::vector<char>& buf, const VarSlot& slot, float fallback = 0.0f)
{
    if (slot.offset < 0 || static_cast<size_t>(slot.offset) + sizeof(float) > buf.size()) {
        return fallback;
    }
    float v = fallback;
    std::memcpy(&v, buf.data() + slot.offset, sizeof(float));
    return v;
}

bool readBool(const std::vector<char>& buf, const VarSlot& slot, bool fallback = false)
{
    if (slot.offset < 0 || static_cast<size_t>(slot.offset) + 1 > buf.size()) {
        return fallback;
    }
    return buf[static_cast<size_t>(slot.offset)] != 0;
}

bool readFloatArray(const std::vector<char>& buf,
                    const VarSlot& slot,
                    std::array<float, kDirectInterpSamples>& dst)
{
    if (slot.offset < 0 || slot.count < static_cast<int>(kDirectInterpSamples)) {
        return false;
    }
    const size_t bytes = kDirectInterpSamples * sizeof(float);
    if (static_cast<size_t>(slot.offset) + bytes > buf.size()) {
        return false;
    }
    std::memcpy(dst.data(), buf.data() + slot.offset, bytes);
    return true;
}

bool readShockArray(const std::vector<char>& buf,
                    const VarSlot& slot,
                    std::array<float, kDirectInterpSamples>& dst)
{
    return readFloatArray(buf, slot, dst);
}

void tryEnableRealtimePriority()
{
    sched_param param{};
    param.sched_priority = 50;
    const int rc = ::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &param);
    if (rc == 0) {
        std::printf("[irffbd] FFB thread running with SCHED_FIFO priority %d\n", param.sched_priority);
    } else {
        std::printf("[irffbd] SCHED_FIFO unavailable (%s); continuing with standard scheduling\n",
                    std::strerror(rc));
    }
}

void printUsage(const char* prog)
{
    std::printf(
        "Usage: %s [options]\n"
        "  -d, --device <path>   Physical evdev wheel path (auto-detected if omitted)\n"
        "  -s, --socket <path>   UNIX domain socket path (default: %s)\n"
        "  -c, --config <path>   Profiles INI path (default: %s)\n"
        "      --shm <path>      Winecarte shared memory path (default: %s)\n"
        "      --no-evdev        Run without opening a physical wheel device\n"
        "      --list-devices    List available FF evdev devices and exit\n"
        "  -h, --help            Show this help\n",
        prog,
        kDefaultIpcSocketPath,
        SettingsManager::defaultProfilesPath().c_str(),
        IRSDK_MIRROR_PATH);
}

void listDevices()
{
    const auto devs = EvdevWheel::enumerateFfDevices();
    if (devs.empty()) {
        std::printf("No FF_CONSTANT evdev devices found.\n");
        return;
    }
    for (const auto& d : devs) {
        std::printf("%s  [%04x:%04x]  %s (effects=%d, gain=%s)\n",
                    d.path.c_str(),
                    d.vendor,
                    d.product,
                    d.name.c_str(),
                    d.max_effects,
                    d.has_gain ? "yes" : "no");
    }
}

std::string autoSelectPhysicalDevice(const std::string& preferred)
{
    if (!preferred.empty()) {
        return preferred;
    }
    const auto devs = EvdevWheel::enumerateFfDevices();
    for (const auto& d : devs) {
        if (d.name.find("irFFB") != std::string::npos) {
            continue;
        }
        return d.path;
    }
    return {};
}

} // namespace

int main(int argc, char** argv)
{
    std::string device_arg;
    std::string socket_path = kDefaultIpcSocketPath;
    std::string config_path = SettingsManager::defaultProfilesPath();
    std::string shm_path = IRSDK_MIRROR_PATH;
    bool no_evdev = false;

    for (int i = 1; i < argc; ++i) {
        if ((std::strcmp(argv[i], "-d") == 0 || std::strcmp(argv[i], "--device") == 0) && i + 1 < argc) {
            device_arg = argv[++i];
        } else if ((std::strcmp(argv[i], "-s") == 0 || std::strcmp(argv[i], "--socket") == 0) && i + 1 < argc) {
            socket_path = argv[++i];
        } else if ((std::strcmp(argv[i], "-c") == 0 || std::strcmp(argv[i], "--config") == 0) && i + 1 < argc) {
            config_path = argv[++i];
        } else if (std::strcmp(argv[i], "--shm") == 0 && i + 1 < argc) {
            shm_path = argv[++i];
        } else if (std::strcmp(argv[i], "--no-evdev") == 0) {
            no_evdev = true;
        } else if (std::strcmp(argv[i], "--list-devices") == 0) {
            listDevices();
            return 0;
        } else if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            printUsage(argv[0]);
            return 0;
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            printUsage(argv[0]);
            return 1;
        }
    }

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);
    std::signal(SIGHUP, handleSignal);

    std::mutex config_mutex;
    SettingsManager settings_mgr;
    if (settings_mgr.load(config_path)) {
        std::printf("[irffbd] Loaded profiles from %s\n", config_path.c_str());
    } else {
        std::printf("[irffbd] No existing profiles at %s; using defaults\n", config_path.c_str());
        settings_mgr.save(config_path);
    }

    SharedDspConfig shared_config;
    shared_config.store(settings_mgr.defaultProfile());

    SharedTelemetryInput shared_telem_in;
    SharedRtMetrics rt_metrics;
    SharedDisplayTelemetry display_telem;

    std::atomic<bool> settings_dirty{false};
    std::atomic<bool> broadcast_settings_req{false};
    std::chrono::steady_clock::time_point last_settings_change{};

    // Physical wheel (evdev). WheelLink holds one permanent descriptor and a
    // supervisor thread (re)attaches the wheel to it, so the daemon also picks
    // up a wheel that is powered on after startup.
    WheelLink wheel_link;
    const std::string preferred_device = !device_arg.empty() ? device_arg : settings_mgr.devicePath();
    if (!no_evdev) {
        if (!wheel_link.reserve()) {
            std::fprintf(stderr, "[irffbd] Failed to reserve the physical wheel descriptor\n");
            return 1;
        }

        const std::string chosen = autoSelectPhysicalDevice(preferred_device);
        if (chosen.empty()) {
            std::printf("[irffbd] No physical FF wheel found; waiting for one to appear\n");
        } else if (wheel_link.open(chosen)) {
            wheel_link.activate();
            std::printf("[irffbd] Physical wheel ready: %s (%s)\n",
                        wheel_link.path().c_str(), wheel_link.name().c_str());
        } else {
            std::fprintf(stderr, "[irffbd] Warning: could not open physical wheel %s; waiting for one to appear\n",
                         chosen.c_str());
        }
    }

    // Initialize virtual wheel (/dev/uinput), cloning capabilities from physical wheel if open
    UinputWheel uinput_wheel;
    UinputWheel::Config uinput_config{};
    bool virtual_wheel_cloned = wheel_link.isConnected(); // supervisor thread only, once it runs
    if (!uinput_wheel.create(uinput_config, virtual_wheel_cloned ? wheel_link.fd() : -1)) {
        std::fprintf(stderr, "[irffbd] Failed to create virtual wheel via /dev/uinput\n");
        return 1;
    }
    std::printf("[irffbd] Virtual wheel ready: %s\n", uinput_wheel.eventDevicePath().c_str());

    // Sync initial physical wheel steering position to virtual wheel
    if (wheel_link.isConnected()) {
        uinput_wheel.sendSteering(wheel_link.positionNormalized());
    }

    // Start UNIX socket IPC server
    IpcServer ipc;
    if (!ipc.start(socket_path)) {
        std::fprintf(stderr, "[irffbd] Failed to start IPC server on %s\n", socket_path.c_str());
        return 1;
    }
    std::printf("[irffbd] IPC listening on %s\n", ipc.socketPath().c_str());

    // Wheel status for the GUI. The strings are written by the supervisor
    // thread only; evdev_ready is read live so a lost wheel shows at once.
    std::mutex wheel_status_mutex;
    IpcStatusState wheel_status{
        uinput_wheel.isOpen(),
        uinput_wheel.eventDevicePath(),
        wheel_link.isConnected(),
        wheel_link.path(),
        wheel_link.name()
    };
    std::atomic<bool> status_dirty{true};
    VirtualWheelRebuild virtual_rebuild;

    auto publishWheelStatus = [&]() {
        {
            std::lock_guard<std::mutex> lk(wheel_status_mutex);
            wheel_status.uinput_ready = uinput_wheel.isOpen();
            wheel_status.uinput_path = uinput_wheel.eventDevicePath();
            wheel_status.evdev_path = wheel_link.path();
            wheel_status.evdev_name = wheel_link.name();
        }
        status_dirty.store(true, std::memory_order_relaxed);
    };

    auto snapshotStatus = [&]() {
        IpcStatusState st;
        {
            std::lock_guard<std::mutex> lk(wheel_status_mutex);
            st = wheel_status;
        }
        st.evdev_ready = wheel_link.isConnected();
        return st;
    };

    // Thread 1: Real-Time 720 Hz FFB DSP Thread (no locks, no disk I/O, no socket I/O)
    std::thread ffb_thread([&]() {
        tryEnableRealtimePriority();

        FfbEngine engine;
        uint64_t last_telem_ver = 0;
        TelemetrySlot telem_slot{};

        auto emit_force = [&](int32_t final_force_di, bool clipped) {
            wheel_link.setForceDi(final_force_di);
            rt_metrics.out_di.store(final_force_di, std::memory_order_relaxed);
            rt_metrics.clipped.store(clipped, std::memory_order_relaxed);
            rt_metrics.sample_count.fetch_add(1, std::memory_order_relaxed);
            if (clipped) {
                rt_metrics.clip_count.fetch_add(1, std::memory_order_relaxed);
            }
        };

        auto read_wheel_x = [&]() -> int32_t {
            return wheel_link.positionNormalized();
        };

        while (g_running.load(std::memory_order_relaxed)) {
            // A wheel appeared after startup, so the virtual wheel was built
            // without its pedals and buttons: rebuild it from the new wheel.
            // Only safe here, between packets and before anything is forwarded.
            const int rebuild_source = virtual_rebuild.source_fd.exchange(-1);
            if (rebuild_source >= 0) {
                uinput_wheel.destroy();
                virtual_rebuild.ok.store(uinput_wheel.create(uinput_config, rebuild_source));
                virtual_rebuild.done.store(true, std::memory_order_release);
            }

            if (rt_metrics.reset_clip_req.exchange(false, std::memory_order_relaxed)) {
                rt_metrics.clip_count.store(0, std::memory_order_relaxed);
                engine.resetStats();
            }

            const DspSettings cur_settings = shared_config.load();
            const bool new_telem = shared_telem_in.consumeIfNew(last_telem_ver, telem_slot);
            if (new_telem) {
                engine.effects().processTelemetry(telem_slot.frame, cur_settings, telem_slot.us_coefs, telem_slot.empirical_profile);
                rt_metrics.yaw_rate_norm.store(engine.effects().lastNormalizedYawRate(), std::memory_order_relaxed);
                rt_metrics.expected_yaw_rate.store(engine.effects().lastExpectedYawRate(), std::memory_order_relaxed);
                rt_metrics.delta_yaw_rate.store(engine.effects().lastDeltaYawRate(), std::memory_order_relaxed);
                rt_metrics.understeer_pct.store(engine.effects().lastUndersteerEffect() * 100.0f, std::memory_order_relaxed);
                rt_metrics.crash_active.store(engine.effects().isCrashActive(), std::memory_order_relaxed);
                rt_metrics.curb_active.store(engine.effects().isCurbActive(), std::memory_order_relaxed);
                rt_metrics.protection_scale.store(engine.effects().protectionScale(), std::memory_order_relaxed);
            }

            float lead = 0.0f;
            if (cur_settings.isPredictive()) {
                lead = static_cast<float>(cur_settings.prediction_horizon) * (1000.0f / 360.0f);
            } else if (cur_settings.prediction_60hz) {
                lead = static_cast<float>(cur_settings.prediction_60hz_horizon) * (1000.0f / 60.0f);
            }
            rt_metrics.lead_ms.store(lead, std::memory_order_relaxed);

            if (cur_settings.isPredictive()) {
                // Mode 2: Predictive 360 Hz / 720 Hz Mode (Direct physics telemetry FFB)
                // Drain any virtual uinput events non-blocking
                uinput_wheel.pollEvents(0, nullptr, nullptr);

                if (new_telem) {
                    if (telem_slot.frame.is_on_track) {
                        const float raw_torque = telem_slot.frame.has_sw_torque_st
                            ? telem_slot.frame.sw_torque_st[kDirectInterpSamples - 1]
                            : telem_slot.frame.sw_torque;
                        const int32_t raw_di = engine.effects().scaleTorque(raw_torque, cur_settings);
                        rt_metrics.raw_di.store(raw_di, std::memory_order_relaxed);
                        engine.processTelemetryFrameRealtime(telem_slot.frame, cur_settings, emit_force, read_wheel_x, &g_running);
                    } else {
                        emit_force(0, false);
                        std::this_thread::sleep_for(std::chrono::milliseconds(2));
                    }
                } else {
                    std::this_thread::sleep_for(std::chrono::microseconds(500));
                }
            } else {
                // Mode 1: Direct Filter Mode (Intercepts Proton 60 Hz DirectInput FFB)
                bool got_packet = false;
                int32_t latest_evdev_force = 0;

                uinput_wheel.pollEvents(
                    10,
                    [&](const FfPacket& pkt) {
                        if (pkt.type == FF_CONSTANT) {
                            got_packet = true;
                            latest_evdev_force = pkt.playing ? pkt.signed_force : 0;
                        }
                    },
                    nullptr);

                if (got_packet) {
                    const int32_t raw_di = EvdevWheel::evdevToDi(latest_evdev_force);
                    rt_metrics.raw_di.store(raw_di, std::memory_order_relaxed);
                    engine.processPacketRealtime(raw_di, cur_settings, emit_force, read_wheel_x, &g_running);
                }
            }
        }

        // Never leave the supervisor waiting on a request we will not service.
        virtual_rebuild.source_fd.store(-1);
        virtual_rebuild.done.store(true, std::memory_order_release);

        wheel_link.setForceDi(0);
    });

    CalibrationDatabase cal_db;
    if (cal_db.autoLoad()) {
        std::printf("[irffbd] Loaded %zu car empirical calibration profiles\n", cal_db.profileCount());
    } else {
        std::printf("[irffbd] No car calibration database found; using analytical fallback\n");
    }

    // Thread 2: Telemetry Ingestion Thread (/dev/shm/irsdk_mirror)
    std::thread telemetry_thread([&]() {
        IrsdkMirror mirror;
        std::vector<char> row_buf;
        int32_t last_session_update = -1;
        bool vars_resolved = false;

        VarSlot s_speed, s_vx, s_vy, s_yaw_rate, s_lat_accel, s_long_accel;
        VarSlot s_steer, s_steer_max, s_sw_torque, s_on_track, s_rpm;
        VarSlot s_lf_st, s_rf_st, s_cf_st;
        VarSlot s_lf_vel_st, s_rf_vel_st, s_cf_vel_st;
        VarSlot s_sw_torque_st, s_pitch_rate_st, s_pitch_rate, s_sw_vel;

        std::string active_car;
        float car_redline = 0.0f;
        const UndersteerCoefs* active_us_coefs = nullptr;
        const EmpiricalCalibrationProfile* active_empirical_profile = nullptr;
        bool was_connected = false;
        auto last_valid_tick_time = std::chrono::steady_clock::time_point{};
        float last_steer_angle = 0.0f;
        float last_pitch_rate = 0.0f;

        while (g_running.load(std::memory_order_relaxed)) {
            if (!mirror.isOpen()) {
                if (!mirror.open(shm_path.c_str())) {
                    if (was_connected) {
                        was_connected = false;
                        vars_resolved = false;
                        last_session_update = -1;
                        active_car.clear();
                        active_us_coefs = nullptr;
                        active_empirical_profile = nullptr;
                        last_steer_angle = 0.0f;
                        last_pitch_rate = 0.0f;
                        {
                            std::lock_guard<std::mutex> lk(display_telem.mtx);
                            display_telem.connected = false;
                            display_telem.on_track = false;
                            display_telem.rpm = 0.0f;
                            display_telem.speed = 0.0f;
                            display_telem.car.clear();
                            display_telem.calibrated = false;
                            display_telem.calibration_profile.clear();
                        }
                        TelemetryFrame zero_frame{};
                        shared_telem_in.publish(zero_frame, nullptr, nullptr);
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(200));
                    continue;
                }
            }

            int32_t tick = -1;
            if (mirror.pollNewData(row_buf, &tick)) {
                last_valid_tick_time = std::chrono::steady_clock::now();

                if (!was_connected) {
                    was_connected = true;
                    vars_resolved = false;
                    last_session_update = -1;
                    std::printf("[irffbd] iRacing telemetry connected (live ticks detected)\n");
                }

                const irsdk_header* hdr = mirror.getHeader();
                if (hdr && hdr->sessionInfoUpdate != last_session_update) {
                    last_session_update = hdr->sessionInfoUpdate;
                    std::string parsed_car;
                    if (mirror.parseCarPath(parsed_car) && parsed_car != active_car) {
                        active_car = parsed_car;
                        active_us_coefs = findUndersteerCoefs(active_car);
                        DspSettings prof{};
                        {
                            std::lock_guard<std::mutex> lk(config_mutex);
                            prof = settings_mgr.getProfile(active_car);
                            shared_config.store(prof);
                        }

                        if (!prof.calibrationProfile().empty()) {
                            active_empirical_profile = cal_db.findProfile(prof.calibrationProfile());
                        }
                        if (!active_empirical_profile) {
                            std::string screen_name;
                            if (mirror.parseCarScreenName(screen_name) && !screen_name.empty()) {
                                active_empirical_profile = cal_db.findProfile(screen_name);
                            }
                        }
                        if (!active_empirical_profile) {
                            active_empirical_profile = cal_db.findProfile(active_car);
                        }
                        {
                            std::lock_guard<std::mutex> lk(display_telem.mtx);
                            display_telem.calibrated = (active_empirical_profile != nullptr);
                            display_telem.calibration_profile = active_empirical_profile ? active_empirical_profile->car_name : "";
                        }
                        broadcast_settings_req.store(true, std::memory_order_relaxed);
                        std::printf("[irffbd] Active car: %s (calibration: %s, legacy understeer: %s)\n",
                                    active_car.c_str(),
                                    active_empirical_profile ? active_empirical_profile->car_name.c_str() : "analytical fallback",
                                    active_us_coefs ? "matched" : "default");
                    }
                    if (!mirror.parseCarRedline(car_redline)) {
                        car_redline = 0.0f;
                    }
                }

                if (!vars_resolved) {
                    s_speed = findVar(mirror, "Speed");
                    s_vx = findVar(mirror, "VelocityX");
                    s_vy = findVar(mirror, "VelocityY");
                    s_yaw_rate = findVar(mirror, "YawRate");
                    s_lat_accel = findVar(mirror, "LatAccel");
                    s_long_accel = findVar(mirror, "LongAccel");
                    s_steer = findVar(mirror, "SteeringWheelAngle");
                    s_steer_max = findVar(mirror, "SteeringWheelAngleMax");
                    s_sw_torque = findVar(mirror, "SteeringWheelTorque");
                    s_on_track = findVar(mirror, "IsOnTrack");
                    s_rpm = findVar(mirror, "RPM");
                    s_lf_st = findVar(mirror, "LFshockDefl_ST");
                    s_rf_st = findVar(mirror, "RFshockDefl_ST");
                    s_cf_st = findVar(mirror, "CFshockDefl_ST");
                    s_lf_vel_st = findVar(mirror, "LFshockVel_ST");
                    s_rf_vel_st = findVar(mirror, "RFshockVel_ST");
                    s_cf_vel_st = findVar(mirror, "CFshockVel_ST");
                    s_sw_torque_st = findVar(mirror, "SteeringWheelTorque_ST");
                    s_pitch_rate_st = findVar(mirror, "PitchRate_ST");
                    s_pitch_rate = findVar(mirror, "PitchRate");
                    s_sw_vel = findVar(mirror, "SteeringWheelVelocity");
                    vars_resolved = true;
                }

                TelemetryFrame frame;
                frame.speed = readFloat(row_buf, s_speed);
                frame.v_x = readFloat(row_buf, s_vx);
                frame.v_y = readFloat(row_buf, s_vy);
                frame.yaw_rate = readFloat(row_buf, s_yaw_rate);
                frame.lat_accel = readFloat(row_buf, s_lat_accel);
                frame.long_accel = readFloat(row_buf, s_long_accel);
                frame.steer = readFloat(row_buf, s_steer);
                frame.steer_max = readFloat(row_buf, s_steer_max);
                frame.sw_torque = readFloat(row_buf, s_sw_torque);
                frame.is_on_track = readBool(row_buf, s_on_track);

                frame.has_sw_torque_st = readFloatArray(row_buf, s_sw_torque_st, frame.sw_torque_st);
                if (!frame.has_sw_torque_st) {
                    frame.sw_torque_st.fill(frame.sw_torque);
                }

                std::array<float, kDirectInterpSamples> pitch_rate_st{};
                if (readFloatArray(row_buf, s_pitch_rate_st, pitch_rate_st)) {
                    frame.pitch_rate = pitch_rate_st[kDirectInterpSamples - 1]; // Newest sample
                } else {
                    frame.pitch_rate = readFloat(row_buf, s_pitch_rate);
                }

                const float half_lock = (frame.steer_max > 0.0f) ? frame.steer_max : 1.0f;
                frame.wheel_position = frame.steer / half_lock;

                float steer_vel = 0.0f;
                if (s_sw_vel.offset >= 0) {
                    steer_vel = readFloat(row_buf, s_sw_vel);
                } else {
                    steer_vel = (frame.steer - last_steer_angle) * 60.0f;
                }
                last_steer_angle = frame.steer;
                frame.steer_vel = steer_vel;
                frame.wheel_velocity = steer_vel / half_lock;

                frame.pitch_accel = (frame.pitch_rate - last_pitch_rate) * 60.0f;
                last_pitch_rate = frame.pitch_rate;

                frame.has_lf_rf_st =
                    readShockArray(row_buf, s_lf_st, frame.lf_shock_defl_st) &&
                    readShockArray(row_buf, s_rf_st, frame.rf_shock_defl_st);
                if (!frame.has_lf_rf_st) {
                    frame.has_cf_st = readShockArray(row_buf, s_cf_st, frame.cf_shock_defl_st);
                }
                frame.has_shock_vel =
                    readShockArray(row_buf, s_lf_vel_st, frame.lf_shock_vel_st) &&
                    readShockArray(row_buf, s_rf_vel_st, frame.rf_shock_vel_st);
                if (frame.has_shock_vel) {
                    float max_sv = 0.0f;
                    for (size_t i = 0; i < kDirectInterpSamples; ++i) {
                        max_sv = std::max({max_sv, std::abs(frame.lf_shock_vel_st[i]), std::abs(frame.rf_shock_vel_st[i])});
                    }
                    frame.max_shock_velocity = max_sv;
                }

                shared_telem_in.publish(frame, active_us_coefs, active_empirical_profile);

                const float rpm = readFloat(row_buf, s_rpm);
                {
                    std::lock_guard<std::mutex> lk(display_telem.mtx);
                    display_telem.connected = true;
                    display_telem.on_track = frame.is_on_track;
                    display_telem.car = active_car;
                    display_telem.rpm = rpm;
                    display_telem.redline = car_redline;
                    display_telem.speed = frame.speed;
                }
            } else {
                if (was_connected) {
                    const auto now = std::chrono::steady_clock::now();
                    constexpr auto kTimeout = std::chrono::milliseconds(2000);
                    if (last_valid_tick_time != std::chrono::steady_clock::time_point{} &&
                        (now - last_valid_tick_time) > kTimeout) {
                        was_connected = false;
                        vars_resolved = false;
                        last_session_update = -1;
                        active_car.clear();
                        active_us_coefs = nullptr;
                        active_empirical_profile = nullptr;
                        last_steer_angle = 0.0f;
                        last_pitch_rate = 0.0f;

                        {
                            std::lock_guard<std::mutex> lk(display_telem.mtx);
                            display_telem.connected = false;
                            display_telem.on_track = false;
                            display_telem.rpm = 0.0f;
                            display_telem.speed = 0.0f;
                            display_telem.car.clear();
                            display_telem.calibrated = false;
                            display_telem.calibration_profile.clear();
                        }

                        TelemetryFrame zero_frame{};
                        shared_telem_in.publish(zero_frame, nullptr, nullptr);

                        std::printf("[irffbd] iRacing telemetry disconnected (timeout > 2.0s)\n");
                    }
                }
                std::this_thread::sleep_for(std::chrono::microseconds(500));
            }
        }
    });

    // Thread 3: Physical Input Forwarding Thread (physical evdev -> virtual uinput)
    std::thread input_thread([&]() {
        if (no_evdev) {
            return;
        }
        runWheelForwardingLoop(wheel_link, uinput_wheel, g_running);
    });

    // Thread 4: Automatic Wine Telemetry Bridge Supervisor
    std::thread bridge_thread([&]() {
        pid_t bridge_child_pid = -1;
        pid_t last_game_pid = -1;

        auto findSimPid = []() -> pid_t {
            DIR* proc_dir = ::opendir("/proc");
            if (!proc_dir) return -1;
            pid_t found_pid = -1;
            while (const dirent* ent = ::readdir(proc_dir)) {
                if (ent->d_name[0] < '0' || ent->d_name[0] > '9') continue;
                char* end = nullptr;
                const long pid = std::strtol(ent->d_name, &end, 10);
                if (*end != '\0' || pid <= 0) continue;

                char comm_path[64];
                std::snprintf(comm_path, sizeof(comm_path), "/proc/%ld/comm", pid);
                FILE* f = std::fopen(comm_path, "r");
                if (f) {
                    char comm[64]{};
                    if (std::fgets(comm, sizeof(comm), f)) {
                        if (std::strstr(comm, "iRacingSim64DX1")) {
                            found_pid = static_cast<pid_t>(pid);
                            std::fclose(f);
                            break;
                        }
                    }
                    std::fclose(f);
                }
            }
            ::closedir(proc_dir);
            return found_pid;
        };

        auto readEnvVar = [](pid_t pid, const std::string& key) -> std::string {
            char env_path[64];
            std::snprintf(env_path, sizeof(env_path), "/proc/%d/environ", pid);
            int fd = ::open(env_path, O_RDONLY);
            if (fd < 0) return {};
            std::string content;
            char buf[1024];
            ssize_t n;
            while ((n = ::read(fd, buf, sizeof(buf))) > 0) {
                content.append(buf, n);
            }
            ::close(fd);

            size_t pos = 0;
            const std::string prefix = key + "=";
            while (pos < content.size()) {
                size_t next_nul = content.find('\0', pos);
                if (next_nul == std::string::npos) next_nul = content.size();
                std::string entry = content.substr(pos, next_nul - pos);
                if (entry.rfind(prefix, 0) == 0) {
                    return entry.substr(prefix.size());
                }
                pos = next_nul + 1;
            }
            return {};
        };

        while (g_running.load(std::memory_order_relaxed)) {
            if (bridge_child_pid > 0) {
                int status = 0;
                pid_t r = ::waitpid(bridge_child_pid, &status, WNOHANG);
                if (r != 0) {
                    bridge_child_pid = -1;
                    last_game_pid = -1;
                } else if (last_game_pid > 0 && ::kill(last_game_pid, 0) != 0) {
                    ::kill(bridge_child_pid, SIGTERM);
                    ::waitpid(bridge_child_pid, &status, 0);
                    bridge_child_pid = -1;
                    last_game_pid = -1;
                    std::printf("[irffbd] Sim process exited; stopped telemetry bridge\n");
                }
            }

            if (bridge_child_pid <= 0) {
                pid_t sim_pid = findSimPid();
                if (sim_pid > 0) {
                    std::string tool_paths = readEnvVar(sim_pid, "STEAM_COMPAT_TOOL_PATHS");
                    std::string wine_prefix = readEnvVar(sim_pid, "WINEPREFIX");
                    std::string wine_dll_path = readEnvVar(sim_pid, "WINEDLLPATH");
                    std::string wine_exe;

                    if (!tool_paths.empty()) {
                        size_t colon = tool_paths.find(':');
                        std::string base = (colon != std::string::npos) ? tool_paths.substr(0, colon) : tool_paths;
                        wine_exe = base + "/files/bin/wine";
                        if (::access(wine_exe.c_str(), X_OK) != 0) {
                            wine_exe = base + "/bin/wine";
                        }
                    }

                    const char* w2l_path = "/home/pablo/.local/bin/wine2linux.exe";
                    if (!wine_exe.empty() && ::access(wine_exe.c_str(), X_OK) == 0 &&
                        ::access(w2l_path, R_OK) == 0) {
                        pid_t fork_pid = ::fork();
                        if (fork_pid == 0) {
                            int null_fd = ::open("/dev/null", O_RDWR);
                            if (null_fd >= 0) {
                                ::dup2(null_fd, STDIN_FILENO);
                                ::dup2(null_fd, STDOUT_FILENO);
                                ::dup2(null_fd, STDERR_FILENO);
                                ::close(null_fd);
                            }
                            char pid_str[32];
                            std::snprintf(pid_str, sizeof(pid_str), "%d", sim_pid);
                            std::string path_env = (wine_exe.substr(0, wine_exe.rfind('/')) + ":/usr/bin:/bin");

                            std::string env_pfx = "WINEPREFIX=" + wine_prefix;
                            std::string env_dll = "WINEDLLPATH=" + wine_dll_path;
                            std::string env_pth = "PATH=" + path_env;

                            const char* args[] = {
                                "nsenter",
                                "--preserve-credentials",
                                "-U",
                                "-m",
                                "-t",
                                pid_str,
                                "--",
                                "env",
                                "-i",
                                "HOME=/home/pablo",
                                env_pfx.c_str(),
                                env_dll.c_str(),
                                env_pth.c_str(),
                                wine_exe.c_str(),
                                w2l_path,
                                "--from-wine",
                                "Local\\IRSDKMemMapFileName|irsdk_mirror|1191936",
                                "--event",
                                "Local\\IRSDKDataValidEvent",
                                nullptr
                            };

                            ::execvp("nsenter", const_cast<char**>(args));
                            ::_exit(127);
                        } else if (fork_pid > 0) {
                            bridge_child_pid = fork_pid;
                            last_game_pid = sim_pid;
                            std::printf("[irffbd] Automatically spawned wine2linux telemetry bridge (PID %d) for sim PID %d\n",
                                        bridge_child_pid, sim_pid);
                        }
                    }
                }
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }

        if (bridge_child_pid > 0) {
            ::kill(bridge_child_pid, SIGTERM);
            int status = 0;
            ::waitpid(bridge_child_pid, &status, 0);
        }
    });

    // Thread 5: Physical Wheel Supervisor. Reattaches the wheel when it is
    // plugged back in, or powered on after the daemon started.
    std::thread wheel_thread;
    if (!no_evdev) {
        WheelSupervisorConfig wheel_config;
        wheel_config.preferred_path = preferred_device;
        wheel_config.running = &g_running;
        wheel_config.before_activate = [&]() {
            // The virtual wheel copies the physical wheel's pedals and buttons,
            // which is impossible until the first wheel shows up. Later
            // reconnects must not rebuild it: a running game would lose the wheel.
            if (virtual_wheel_cloned) {
                return;
            }
            virtual_rebuild.done.store(false, std::memory_order_relaxed);
            virtual_rebuild.source_fd.store(wheel_link.fd(), std::memory_order_release);
            while (!virtual_rebuild.done.load(std::memory_order_acquire) &&
                   g_running.load(std::memory_order_relaxed)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            if (!virtual_rebuild.ok.load(std::memory_order_relaxed)) {
                if (g_running.load(std::memory_order_relaxed)) {
                    std::fprintf(stderr, "[irffbd] Warning: could not rebuild the virtual wheel for the connected wheel\n");
                }
                return;
            }
            virtual_wheel_cloned = true;
            std::printf("[irffbd] Rebuilt virtual wheel with the connected wheel's pedals and buttons: %s\n",
                        uinput_wheel.eventDevicePath().c_str());
        };
        wheel_config.on_change = [&]() { publishWheelStatus(); };
        // The config is block-scoped, so the thread must own its copy.
        wheel_thread = std::thread(
            [wheel_config, &wheel_link]() { runWheelSupervisorLoop(wheel_link, wheel_config); });
    }

    // Main Thread: IPC Server & Profile Persistence Loop (~25-30 Hz telemetry stream)
    auto snapshotTelemetry = [&]() -> IpcTelemetryState {
        IpcTelemetryState st;
        {
            std::lock_guard<std::mutex> lk(display_telem.mtx);
            st.connected = display_telem.connected;
            st.on_track = display_telem.on_track;
            st.car = display_telem.car;
            st.rpm = display_telem.rpm;
            st.redline = display_telem.redline;
            st.speed = display_telem.speed;
            st.calibrated = display_telem.calibrated;
            st.calibration_profile = display_telem.calibration_profile;
        }
        st.raw_di = rt_metrics.raw_di.load(std::memory_order_relaxed);
        st.out_di = rt_metrics.out_di.load(std::memory_order_relaxed);
        st.force_pct = (static_cast<float>(std::abs(st.out_di)) / static_cast<float>(kDiMax)) * 100.0f;
        st.clipped = rt_metrics.clipped.load(std::memory_order_relaxed);
        st.clip_count = rt_metrics.clip_count.load(std::memory_order_relaxed);
        st.sample_count = rt_metrics.sample_count.load(std::memory_order_relaxed);
        st.yaw_rate_norm = rt_metrics.yaw_rate_norm.load(std::memory_order_relaxed);
        st.expected_yaw_rate = rt_metrics.expected_yaw_rate.load(std::memory_order_relaxed);
        st.delta_yaw_rate = rt_metrics.delta_yaw_rate.load(std::memory_order_relaxed);
        st.understeer_pct = rt_metrics.understeer_pct.load(std::memory_order_relaxed);
        st.crash_active = rt_metrics.crash_active.load(std::memory_order_relaxed);
        st.curb_active = rt_metrics.curb_active.load(std::memory_order_relaxed);
        st.protection_scale = rt_metrics.protection_scale.load(std::memory_order_relaxed);
        st.lead_ms = rt_metrics.lead_ms.load(std::memory_order_relaxed);
        return st;
    };

    auto snapshotCar = [&]() -> std::string {
        std::lock_guard<std::mutex> lk(display_telem.mtx);
        return display_telem.car;
    };

    IpcCallbacks callbacks;
    callbacks.get_current_settings = [&]() -> DspSettings {
        return shared_config.load();
    };
    callbacks.on_client_connected = [&](int client_fd) {
        ipc.sendStatus(client_fd, snapshotStatus());
        ipc.sendSettings(client_fd, snapshotCar(), shared_config.load());
        ipc.sendTelemetry(client_fd, snapshotTelemetry());
        ipc.sendCalibrations(client_fd, cal_db.profileNames());
    };
    callbacks.on_get_state = [&](int client_fd) {
        ipc.sendStatus(client_fd, snapshotStatus());
        ipc.sendSettings(client_fd, snapshotCar(), shared_config.load());
        ipc.sendTelemetry(client_fd, snapshotTelemetry());
        ipc.sendCalibrations(client_fd, cal_db.profileNames());
    };
    callbacks.on_get_calibrations = [&](int client_fd) {
        ipc.sendCalibrations(client_fd, cal_db.profileNames());
    };
    callbacks.on_reload_calibrations = [&](int client_fd) {
        (void)client_fd;
        cal_db.autoLoad();
        std::printf("[irffbd] Reloaded %zu car empirical calibration profiles\n", cal_db.profileCount());
        ipc.broadcastCalibrations(cal_db.profileNames());
    };
    callbacks.on_set_settings = [&](const DspSettings& updated) {
        const std::string car = snapshotCar();
        {
            std::lock_guard<std::mutex> lk(config_mutex);
            settings_mgr.setProfile(car, updated);
            shared_config.store(updated);
        }
        last_settings_change = std::chrono::steady_clock::now();
        settings_dirty.store(true, std::memory_order_relaxed);
        ipc.broadcastSettings(car, updated);
    };
    callbacks.on_reset_clip = [&]() {
        rt_metrics.reset_clip_req.store(true, std::memory_order_relaxed);
    };

    auto last_telem_broadcast = std::chrono::steady_clock::now();
    constexpr auto kTelemInterval = std::chrono::milliseconds(33); // ~30 Hz
    constexpr auto kSaveDebounce = std::chrono::milliseconds(500);

    while (g_running.load(std::memory_order_relaxed)) {
        ipc.poll(15, callbacks);

        const auto now = std::chrono::steady_clock::now();

        if (broadcast_settings_req.exchange(false, std::memory_order_relaxed)) {
            ipc.broadcastSettings(snapshotCar(), shared_config.load());
        }

        if (status_dirty.exchange(false, std::memory_order_relaxed)) {
            ipc.broadcastStatus(snapshotStatus());
        }

        if (now - last_telem_broadcast >= kTelemInterval) {
            ipc.broadcastTelemetry(snapshotTelemetry());
            last_telem_broadcast = now;
        }

        if (settings_dirty.load(std::memory_order_relaxed) &&
            (now - last_settings_change >= kSaveDebounce)) {
            std::lock_guard<std::mutex> lk(config_mutex);
            settings_mgr.save(config_path);
            settings_dirty.store(false, std::memory_order_relaxed);
        }
    }

    std::printf("\n[irffbd] Shutting down...\n");
    if (settings_dirty.load(std::memory_order_relaxed)) {
        std::lock_guard<std::mutex> lk(config_mutex);
        settings_mgr.save(config_path);
    }

    ipc.stop();
    if (telemetry_thread.joinable()) {
        telemetry_thread.join();
    }
    if (ffb_thread.joinable()) {
        ffb_thread.join();
    }
    if (input_thread.joinable()) {
        input_thread.join();
    }
    if (bridge_thread.joinable()) {
        bridge_thread.join();
    }
    if (wheel_thread.joinable()) {
        wheel_thread.join();
    }
    uinput_wheel.destroy();
    wheel_link.close();

    return 0;
}

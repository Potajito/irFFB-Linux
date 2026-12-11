// Exercises WheelLink, the input forwarding loop and the wheel supervisor with
// virtual uinput devices: attach, force output, unplug (nothing spins), and
// reconnect to the same wheel at a new event node with a different range.
//
// Needs write access to /dev/uinput and read access to the event nodes it creates.

#include "device/uinput_wheel.h"
#include "device/wheel_link.h"

#include <fcntl.h>
#include <linux/input.h>
#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <time.h>
#include <vector>

namespace {

using namespace irffb;
using Clock = std::chrono::steady_clock;

int g_failures = 0;

void check(bool cond, const char* msg)
{
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    } else {
        std::printf("  [PASS] %s\n", msg);
    }
}

template <typename Pred>
bool waitFor(Pred pred, int timeout_ms, int step_ms = 5)
{
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (Clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(step_ms));
    }
    return pred();
}

double processCpuMs()
{
    timespec ts{};
    ::clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
    return static_cast<double>(ts.tv_sec) * 1e3 + static_cast<double>(ts.tv_nsec) / 1e6;
}

// A virtual "physical" wheel. Its uinput side must keep answering the daemon's
// force-feedback requests, hence the pump thread; stop it before touching the device.
class FakeWheel
{
public:
    static constexpr uint16_t kVendor = 0x1209;
    static constexpr uint16_t kProduct = 0x7e57;
    static constexpr const char* kName = "Test Rig Wheel Pro";

    ~FakeWheel()
    {
        stopPump();
    }

    bool create(int32_t abs_min, int32_t abs_max)
    {
        UinputWheel::Config cfg;
        cfg.name = kName;
        cfg.vendor_id = kVendor;
        cfg.product_id = kProduct;
        cfg.abs_min = abs_min;
        cfg.abs_max = abs_max;
        if (!device_.create(cfg)) {
            std::fprintf(stderr, "Could not create the fake wheel via /dev/uinput\n");
            return false;
        }
        return true;
    }

    void destroy()
    {
        device_.destroy();
    }

    std::string path() const { return device_.eventDevicePath(); }
    UinputWheel& device() { return device_; }

    void startPump()
    {
        pumping_.store(true);
        pump_ = std::thread([this]() {
            while (pumping_.load(std::memory_order_relaxed)) {
                if (device_.isOpen()) {
                    device_.pollEvents(20, [&](const FfPacket& pkt) {
                        std::lock_guard<std::mutex> lk(mtx_);
                        packets_.push_back(pkt);
                    });
                } else {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
            }
        });
    }

    void stopPump()
    {
        pumping_.store(false);
        if (pump_.joinable()) {
            pump_.join();
        }
    }

    bool hasPlayingForce(int16_t level) const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        for (const FfPacket& pkt : packets_) {
            if (pkt.type == FF_CONSTANT && pkt.playing && pkt.level == level) {
                return true;
            }
        }
        return false;
    }

private:
    UinputWheel device_;
    std::thread pump_;
    std::atomic<bool> pumping_{false};
    mutable std::mutex mtx_;
    std::vector<FfPacket> packets_;
};

// Reads what the virtual wheel sends to the game.
class EventTap
{
public:
    explicit EventTap(const std::string& path)
    {
        fd_ = ::open(path.c_str(), O_RDONLY | O_NONBLOCK);
    }
    ~EventTap()
    {
        if (fd_ >= 0) {
            ::close(fd_);
        }
    }

    EventTap(const EventTap&) = delete;
    EventTap& operator=(const EventTap&) = delete;

    bool isOpen() const { return fd_ >= 0; }

    std::optional<int32_t> latestAbsX()
    {
        std::optional<int32_t> last;
        input_event ev{};
        while (::read(fd_, &ev, sizeof(ev)) == static_cast<ssize_t>(sizeof(ev))) {
            if (ev.type == EV_ABS && ev.code == ABS_X) {
                last = ev.value;
            }
        }
        return last;
    }

private:
    int fd_ = -1;
};

void testCandidateRanking()
{
    std::printf("--- Candidate ranking ---\n");
    auto make = [](const char* path, const char* name, uint16_t vendor, uint16_t product, bool steering) {
        EvdevDeviceInfo d;
        d.path = path;
        d.name = name;
        d.vendor = vendor;
        d.product = product;
        d.has_abs_x = steering;
        return d;
    };

    const std::vector<EvdevDeviceInfo> devs{
        make("/dev/input/event3", "Rumble Pad", 0x1111, 0x2222, false),
        make("/dev/input/event5", "irFFB Virtual Wheel", 0x1209, 0xffb0, true),
        make("/dev/input/event7", "Other Wheel", 0x3333, 0x4444, true),
        make("/dev/input/event9", "Rumble Pad", 0x1111, 0x2222, false),
    };
    const int32_t pad_id = (int32_t{0x1111} << 16) | int32_t{0x2222};

    check(rankWheelCandidates(devs, "", -1) ==
              std::vector<std::string>{"/dev/input/event7", "/dev/input/event3", "/dev/input/event9"},
          "Without a previous wheel, devices with a steering axis come first");
    check(rankWheelCandidates(devs, "", pad_id) ==
              std::vector<std::string>{"/dev/input/event3", "/dev/input/event9", "/dev/input/event7"},
          "The previous wheel's model is preferred");
    check(rankWheelCandidates(devs, "/dev/input/event9", -1) ==
              std::vector<std::string>{"/dev/input/event9"},
          "The configured path wins outright");
    check(rankWheelCandidates(devs, "", 0x1209ffb0) ==
              std::vector<std::string>{"/dev/input/event7", "/dev/input/event3", "/dev/input/event9"},
          "The daemon's own virtual wheel is never a candidate");
}

int runDeviceTests()
{
    std::printf("--- Attach, force and steering ---\n");
    FakeWheel fake;
    if (!fake.create(-1080, 1080)) {
        return 1;
    }
    fake.startPump();

    WheelLink link;
    check(link.reserve(), "reserve() pins a descriptor");
    check(link.fd() >= 0, "The descriptor is valid before any wheel is attached");

    struct pollfd idle {};
    idle.fd = link.fd();
    idle.events = POLLIN;
    check(::poll(&idle, 1, 30) == 0, "The idle descriptor is never readable, so poll() waits");

    check(!link.isConnected(), "Not connected before a wheel is attached");
    check(!link.setForceDi(1000), "Force output is a no-op without a wheel");

    check(waitFor([&] { return link.open(fake.path()); }, 5000), "open() attaches the wheel");
    check(!link.isConnected(), "The wheel stays invisible to the other threads until activate()");
    link.activate();
    check(link.isConnected() && link.name() == FakeWheel::kName, "activate() publishes the wheel");
    check(link.attachedId() == ((int32_t{FakeWheel::kVendor} << 16) | FakeWheel::kProduct),
          "The device identity is kept for reconnect matching");

    const int16_t half_force = EvdevWheel::diToEvdev(5000);
    check(link.setForceDi(5000), "A force update is accepted");
    check(waitFor([&] { return fake.hasPlayingForce(half_force); }, 2000), "The force update reaches the wheel");

    std::printf("--- Forwarding, unplug and reconnect ---\n");
    UinputWheel virtual_wheel;
    if (!virtual_wheel.create()) {
        std::fprintf(stderr, "Could not create the virtual wheel via /dev/uinput\n");
        return 1;
    }
    if (!waitFor([&] { return EventTap(virtual_wheel.eventDevicePath()).isOpen(); }, 5000, 20)) {
        std::fprintf(stderr, "Could not open the virtual wheel's event node\n");
        return 1;
    }
    EventTap tap(virtual_wheel.eventDevicePath());

    // What the supervisor is allowed to see: only our own fake wheel.
    std::mutex plug_mtx;
    bool plugged = true;
    std::string plug_path = fake.path();
    std::atomic<int> scans{0};
    auto enumerate = [&]() {
        scans.fetch_add(1);
        std::vector<EvdevDeviceInfo> devs;
        std::lock_guard<std::mutex> lk(plug_mtx);
        if (plugged && !plug_path.empty()) {
            EvdevDeviceInfo d;
            d.path = plug_path;
            d.name = FakeWheel::kName;
            d.vendor = FakeWheel::kVendor;
            d.product = FakeWheel::kProduct;
            d.has_abs_x = true;
            devs.push_back(d);
        }
        return devs;
    };

    std::atomic<bool> running{true};
    std::atomic<bool> activated_too_early{false};
    std::atomic<int> changes{0};

    WheelSupervisorConfig config;
    config.running = &running;
    config.enumerate = enumerate;
    config.before_activate = [&]() {
        if (link.isConnected()) {
            activated_too_early.store(true);
        }
    };
    config.on_change = [&]() { changes.fetch_add(1); };

    std::thread forwarder([&]() { runWheelForwardingLoop(link, virtual_wheel, running); });
    std::thread supervisor([&]() { runWheelSupervisorLoop(link, config); });

    check(fake.device().sendSteering(540), "Inject steering into the wheel");
    const int32_t rescaled = EvdevWheel::normalizeAxis(540, -1080, 1080);
    check(waitFor([&] { const auto x = tap.latestAbsX(); return x && *x == rescaled; }, 2000),
          "Steering is forwarded, rescaled to the virtual wheel's range");
    check(rescaled > 16000 && link.positionNormalized() == rescaled,
          "The FFB side reads the same normalized position");

    // Unplug.
    fake.stopPump();
    fake.destroy();
    {
        std::lock_guard<std::mutex> lk(plug_mtx);
        plugged = false;
    }
    check(waitFor([&] { return !link.isConnected(); }, 2000), "Unplugging the wheel is detected");
    check(waitFor([&] { return changes.load() >= 1; }, 2000), "The loss is reported");
    check(!link.setForceDi(1000), "Force output stops when the wheel is gone");

    const double cpu_before = processCpuMs();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    const double cpu_ms = processCpuMs() - cpu_before;
    std::printf("  CPU used by the idle loops over 300 ms: %.1f ms\n", cpu_ms);
    check(cpu_ms < 30.0, "Nothing spins while the wheel is missing");

    // Plug the same wheel back in: new event node, different steering range.
    if (!fake.create(-32768, 32767)) {
        running.store(false);
        forwarder.join();
        supervisor.join();
        return 1;
    }
    {
        std::lock_guard<std::mutex> lk(plug_mtx);
        plug_path = fake.path();
        plugged = true;
    }
    fake.startPump();

    // Generous: udev may need a moment to grant access to the new event node.
    const bool reattached = waitFor([&] { return link.isConnected(); }, 10000);
    if (!reattached) {
        std::fprintf(stderr, "  reattach failed: last_error=%s (%d), node accessible=%d, plugged path=%s, scans=%d\n",
                     std::strerror(link.lastError()), link.lastError(),
                     ::access(fake.path().c_str(), R_OK | W_OK), fake.path().c_str(), scans.load());
    }
    check(reattached, "The supervisor attaches the wheel when it reappears");
    check(!activated_too_early.load(), "The wheel is not active while before_activate runs");
    check(waitFor([&] { return changes.load() >= 2; }, 2000), "The reconnect is reported");
    check(link.attachedId() == ((int32_t{FakeWheel::kVendor} << 16) | FakeWheel::kProduct),
          "It went back to the same model");

    check(link.setForceDi(-2500), "A force update is accepted again");
    check(waitFor([&] { return fake.hasPlayingForce(EvdevWheel::diToEvdev(-2500)); }, 2000),
          "Force output resumes on the reconnected wheel");

    check(fake.device().sendSteering(-16384), "Inject steering into the reconnected wheel");
    const int32_t rescaled_again = EvdevWheel::normalizeAxis(-16384, -32768, 32767);
    check(waitFor([&] { const auto x = tap.latestAbsX(); return x && *x == rescaled_again; }, 2000),
          "Steering is scaled with the reconnected wheel's range");
    check(rescaled_again > -32768, "...which is not the range it had before");

    running.store(false);
    forwarder.join();
    supervisor.join();

    // Close while the fake wheel still answers: a uinput wheel stalls force
    // requests that nobody services.
    link.close();
    check(!link.isConnected() && link.fd() < 0, "close() releases the descriptor");
    virtual_wheel.destroy();
    fake.stopPump();
    return 0;
}

} // namespace

int main()
{
    std::printf("Running wheel link / reconnect tests...\n");
    testCandidateRanking();

    const int rc = runDeviceTests();
    if (rc != 0) {
        return rc;
    }

    if (g_failures == 0) {
        std::printf("ALL WHEEL LINK TESTS PASSED!\n");
        return 0;
    }
    std::fprintf(stderr, "%d test(s) FAILED.\n", g_failures);
    return 1;
}

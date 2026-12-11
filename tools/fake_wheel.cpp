// Stand-in for a physical wheel, for the daemon end-to-end test: a uinput
// device with force feedback and a pedal axis.
//
// Prints one line per event:
//   READY <event path>                       device created
//   FF <type> <id> <play> <force>            force-feedback packet from the daemon
// Reads commands from stdin, one per line: "destroy" (unplug), "create" (plug
// back in), "quit".

#include "device/uinput_wheel.h"

#include <linux/input.h>
#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <string>
#include <thread>

namespace {

std::atomic<bool> g_running{true};

void handleSignal(int)
{
    g_running.store(false, std::memory_order_relaxed);
}

} // namespace

int main()
{
    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    irffb::UinputWheel::Config cfg;
    cfg.name = "Test Rig Wheel Pro";
    cfg.vendor_id = 0x1209;
    cfg.product_id = 0x7e57;
    cfg.abs_min = -1080;
    cfg.abs_max = 1080;
    cfg.extra_axes.push_back(irffb::UinputWheel::Axis{ABS_Y, 0, 4095});

    irffb::UinputWheel wheel;

    auto create = [&]() {
        if (!wheel.create(cfg)) {
            std::printf("ERROR create\n");
            std::fflush(stdout);
            return false;
        }
        std::printf("READY %s\n", wheel.eventDevicePath().c_str());
        std::fflush(stdout);
        return true;
    };

    auto on_packet = [](const irffb::FfPacket& pkt) {
        std::printf("FF %u %u %d %d\n",
                    pkt.type, pkt.effect_id, pkt.playing ? 1 : 0, pkt.signed_force);
        std::fflush(stdout);
    };

    if (!create()) {
        return 1;
    }

    while (g_running.load(std::memory_order_relaxed)) {
        struct pollfd pfd {};
        pfd.fd = STDIN_FILENO;
        pfd.events = POLLIN;

        if (::poll(&pfd, 1, 0) > 0 && (pfd.revents & (POLLIN | POLLHUP | POLLERR))) {
            std::string line;
            if (!std::getline(std::cin, line) || line == "quit") {
                break;
            }
            if (line == "destroy") {
                wheel.destroy();
            } else if (line == "create") {
                if (!create()) {
                    break;
                }
            }
            continue;
        }

        if (wheel.isOpen()) {
            wheel.pollEvents(50, on_packet);
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    return 0;
}

# Agent Guidelines: irFFB Native Linux Port

This document provides context, architectural principles, and execution guidelines for AI agents working on this repository.

---

## 1. Project Overview & Scope
- **Mission:** Port `irFFB` to native Linux for sim racers running iRacing under Proton/Wine.
- **Single Mode Focus:** **Direct Filter Mode** is the **ONLY** mode implemented. Pure 360 Hz telemetry mode is intentionally omitted due to its inherent 16–30 ms latency.
- **Key Pipeline:**
  1. Proton / Wine exposes a virtual FFB steering wheel created via Linux `/dev/uinput`.
  2. iRacing sends native 60 Hz DirectInput FFB commands to this virtual wheel.
  3. `irffbd` intercepts the 60 Hz force stream with zero delay.
  4. An internal 12-tap FIR filter upsamples the force curve to **720 Hz** (1,380 µs cadence).
  5. Telemetry from Winecarte (`/dev/shm/irsdk_mirror`) injects Seat-of-Pants (SOP) oversteer cues, understeer grip attenuation, and suspension bump textures (`use360`).
  6. The enhanced 720 Hz torque is streamed to the physical wheel via Linux kernel `evdev` (`ioctl(EVIOCSFF)` / `EV_FF`).

---

## 2. Development Environment & Tooling

### Primary Development Container: Distrobox `lapr-debian13`
- Development and builds should be executed within the Debian distrobox container **`lapr-debian13`**:
  ```bash
  distrobox enter lapr-debian13 -- <command>
  ```
- **Fallback Rule:** If `lapr-debian13` lacks required toolchains, packages, or permissions (or otherwise "doesn't cut it" for C++20, CMake, Linux input headers, or PySide6), we will create a new dedicated container (e.g., `distrobox create -n irffb-dev -i debian:13`).

---

## 3. Technology Stack & Component Separation

```
[PySide6 GUI] <---(UNIX Socket: /tmp/irffb.sock)---> [C++20 Daemon: irffbd]
                                                              |
                                           +------------------+------------------+
                                           |                                     |
                                  [/dev/shm/irsdk_mirror]                 [/dev/uinput]
                                    (Winecarte Telemetry)              (Proton 60Hz FFB In)
                                           |                                     |
                                           +------------------+------------------+
                                                              |
                                                              v
                                              [/dev/input/eventX (Physical Wheel)]
                                                     (evdev 720Hz Output)
```

1. **Core Real-Time Daemon (`irffbd`):**
   - **Language:** Modern C++20.
   - **Strict Real-Time Rule:** The 720 Hz loop runs at a 1,380 µs cadence using `CLOCK_MONOTONIC` sleep-spin timing. Never introduce locks, disk I/O, or Python runtime inside the FFB output thread.
   - **Physical Wheel Ownership:** The physical wheel is reached only through `WheelLink` (`src/device/wheel_link.{h,cpp}`): one permanent descriptor whose contents a supervisor thread swaps with `dup3()`, which is how an unplugged wheel is reattached without locks. The FFB thread must stick to the lock-free accessors (`setForceDi()`, `positionNormalized()`); opening and closing devices happens on the supervisor thread. `UinputWheel` is owned by the FFB thread and may only be rebuilt through the `VirtualWheelRebuild` hand-off at the top of its loop.
   - **No Legacy MSVC Assembly:** Replace any 32-bit `__asm` blocks with clean C++20 / SSE intrinsics.
2. **Desktop GUI (`irffb-gui`):**
   - **Framework:** Python 3 + PySide6 (Qt 6).
   - **Role:** Tuning sliders (Max Force, Min Force, Damping, Bumps, SOP, Understeer), live clipping & force meters, car profile management.
   - **Communication:** Communicates with `irffbd` asynchronously over `/tmp/irffb.sock`. The daemon must stay fully functional even when the GUI is closed.

---

## 4. AppImage Release Automation and Versioning
- A push or merge to `main` builds the x86_64 AppImage and publishes a GitHub release for that commit.
- The release version follows [.antigravity/rules/versioning.md](.antigravity/rules/versioning.md): baseline is `0.1` (`v0.1`), and every merge/release to `main` automatically bumps the minor version (e.g. `0.1` -> `0.2` -> `0.3`) unless told otherwise.
- Overrides include commit message directives (`[version: X.Y]`, `[bump: major]`, `[bump: patch]`, `[skip release]`), pre-existing git tags on HEAD, or manual `workflow_dispatch` inputs.
- The workflow uses the repository's `GITHUB_TOKEN` with `contents: write`. Tag format is `v<MAJOR>.<MINOR>` and release title is `irFFB Linux v<MAJOR>.<MINOR>`.
- Version determination logic is implemented in `gui/versioning.py` and wrapped by `tools/determine_release_version.py`.
- Before every release, update `RELEASE_NOTES.md` with brief user-facing notes summarizing the fixes and additions; the GitHub release publishes this file as its notes.

---

## 5. Key References
- Implementation Plan: [LINUX_PORT_PLAN.md](LINUX_PORT_PLAN.md)
- Original Windows Implementation: [irFFB/irFFB.cpp](irFFB/irFFB.cpp)
- Winecarte Telemetry Bridge: `/var/mnt/crucial/winecarte/`
- Release Versioning Rules: [.antigravity/rules/versioning.md](.antigravity/rules/versioning.md)

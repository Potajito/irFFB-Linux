## irFFB Linux 0.4

- Fixed `irffbd` using a full CPU core after the wheel was unplugged or powered off.
- The daemon now picks the wheel up again by itself when it is plugged back in or powered on, including a wheel base powered on after the daemon started. No restart needed.
- When a wheel connects later, the virtual wheel is rebuilt so the game still gets its pedals and buttons. A game that was already running needs a restart to see it.
- The GUI's wheel status now follows the physical wheel live.

"""End-to-end integration test: synthetic irsdk_mirror -> irffbd -> PySide6 MainWindow."""

from __future__ import annotations

import fcntl
import mmap
import os
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

REPO_ROOT = Path(__file__).resolve().parents[2]
GUI_DIR = REPO_ROOT / "gui"
if str(GUI_DIR) not in sys.path:
    sys.path.insert(0, str(GUI_DIR))

from PySide6.QtCore import QCoreApplication, QElapsedTimer
from PySide6.QtWidgets import QApplication

from ipc_client import IpcClient
from ui.main_window import MainWindow

# linux/input.h constants used to inspect evdev nodes
EV_ABS = 0x03
EV_FF = 0x15
ABS_Y = 0x01
FF_CONSTANT = 0x4C

# irsdk_defines.h constants & struct layouts
IRSDK_VER = 2
IRSDK_ST_CONNECTED = 1
IRSDK_MAX_BUFS = 4
IRSDK_HEADER_FMT = "<10i8x"  # 10 int32 + 8 bytes pad1 -> 48 bytes
IRSDK_VARBUF_FMT = "<2i8x"  # tickCount, bufOffset, pad[2] -> 16 bytes
IRSDK_HEADER_SIZE = 112
IRSDK_VARHEADER_FMT = "<3i?3x32s64s32s"  # 144 bytes
IRSDK_VARHEADER_SIZE = 144

# irsdk_VarType
IRSDK_BOOL = 1
IRSDK_FLOAT = 4


class MockIrsdkMirror:
    """Writes a valid iRacing shared memory mirror file for offline E2E testing."""

    SESSION_OFFSET = IRSDK_HEADER_SIZE
    SESSION_MAX_LEN = 2048
    VAR_HEADER_OFFSET = SESSION_OFFSET + SESSION_MAX_LEN

    VARS = [
        ("Speed", IRSDK_FLOAT, 0, 1),
        ("VelocityX", IRSDK_FLOAT, 4, 1),
        ("VelocityY", IRSDK_FLOAT, 8, 1),
        ("YawRate", IRSDK_FLOAT, 12, 1),
        ("LatAccel", IRSDK_FLOAT, 16, 1),
        ("SteeringWheelAngle", IRSDK_FLOAT, 20, 1),
        ("SteeringWheelAngleMax", IRSDK_FLOAT, 24, 1),
        ("SteeringWheelTorque", IRSDK_FLOAT, 28, 1),
        ("RPM", IRSDK_FLOAT, 32, 1),
        ("IsOnTrack", IRSDK_BOOL, 36, 1),
        ("LFshockDefl_ST", IRSDK_FLOAT, 40, 6),
        ("RFshockDefl_ST", IRSDK_FLOAT, 64, 6),
    ]
    BUF_LEN = 96
    BUF0_OFFSET = VAR_HEADER_OFFSET + len(VARS) * IRSDK_VARHEADER_SIZE
    BUF1_OFFSET = BUF0_OFFSET + BUF_LEN
    TOTAL_SIZE = BUF1_OFFSET + BUF_LEN

    def __init__(self, path: Path) -> None:
        self.path = path
        self._fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_TRUNC, 0o600)
        os.ftruncate(self._fd, self.TOTAL_SIZE)
        self._mm = mmap.mmap(self._fd, self.TOTAL_SIZE)
        self._tick = 0
        self._session_update = 0
        self._write_var_headers()
        self._write_header()

    def close(self) -> None:
        self._mm.close()
        os.close(self._fd)

    def _write_var_headers(self) -> None:
        for i, (name, vtype, offset, count) in enumerate(self.VARS):
            pos = self.VAR_HEADER_OFFSET + i * IRSDK_VARHEADER_SIZE
            packed = struct.pack(
                IRSDK_VARHEADER_FMT,
                vtype,
                offset,
                count,
                False,
                name.encode("ascii"),
                b"",
                b"",
            )
            self._mm[pos : pos + IRSDK_VARHEADER_SIZE] = packed

    def _write_header(self, session_len: int = 0) -> None:
        hdr = struct.pack(
            IRSDK_HEADER_FMT,
            IRSDK_VER,
            IRSDK_ST_CONNECTED,
            60,
            self._session_update,
            session_len,
            self.SESSION_OFFSET,
            len(self.VARS),
            self.VAR_HEADER_OFFSET,
            2,
            self.BUF_LEN,
        )
        self._mm[0:48] = hdr
        buf0 = struct.pack(IRSDK_VARBUF_FMT, self._tick, self.BUF0_OFFSET)
        buf1 = struct.pack(IRSDK_VARBUF_FMT, max(0, self._tick - 1), self.BUF1_OFFSET)
        zero = struct.pack(IRSDK_VARBUF_FMT, 0, 0)
        self._mm[48:64] = buf0
        self._mm[64:80] = buf1
        self._mm[80:96] = zero
        self._mm[96:112] = zero

    def set_session(self, car_path: str, redline: float) -> None:
        yaml = (
            "---\n"
            "DriverInfo:\n"
            " DriverCarIdx: 0\n"
            f" DriverCarRedLine: {redline:.1f}\n"
            " Drivers:\n"
            " - CarIdx: 0\n"
            f"   CarPath: {car_path}\n"
            "...\n"
        ).encode("ascii")
        assert len(yaml) < self.SESSION_MAX_LEN
        self._mm[self.SESSION_OFFSET : self.SESSION_OFFSET + self.SESSION_MAX_LEN] = (
            b"\x00" * self.SESSION_MAX_LEN
        )
        self._mm[self.SESSION_OFFSET : self.SESSION_OFFSET + len(yaml)] = yaml
        self._session_update += 1
        self._write_header(session_len=len(yaml))

    def push_frame(
        self,
        *,
        speed: float,
        rpm: float,
        on_track: bool = True,
        steer: float = 0.05,
        yaw_rate: float = 0.1,
        lat_accel: float = 5.0,
    ) -> None:
        self._tick += 1
        buf_idx = self._tick & 1
        base = self.BUF0_OFFSET if buf_idx == 0 else self.BUF1_OFFSET

        row = bytearray(self.BUF_LEN)
        struct.pack_into(
            "<9f?",
            row,
            0,
            speed,
            speed,
            0.2,
            yaw_rate,
            lat_accel,
            steer,
            1.5,
            8.0,
            rpm,
            on_track,
        )
        for i in range(6):
            struct.pack_into("<f", row, 40 + i * 4, 0.01 + i * 0.001)
            struct.pack_into("<f", row, 64 + i * 4, 0.012 + i * 0.001)

        self._mm[base : base + self.BUF_LEN] = row
        vb_pos = 48 + buf_idx * 16
        self._mm[vb_pos : vb_pos + 16] = struct.pack(IRSDK_VARBUF_FMT, self._tick, base)


def _find_irffbd() -> Path:
    env_bin = os.environ.get("IRFFBD_BIN")
    if env_bin:
        return Path(env_bin)
    return REPO_ROOT / "build" / "irffbd"


def _wait_until(predicate, timeout_s: float = 4.0) -> bool:
    timer = QElapsedTimer()
    timer.start()
    while timer.elapsed() < int(timeout_s * 1000):
        QCoreApplication.processEvents()
        if predicate():
            return True
        time.sleep(0.015)
    return False


@pytest.fixture(scope="session")
def qapp() -> QApplication:
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


def test_e2e_daemon_telemetry_profile_switch_and_gui(qapp: QApplication) -> None:
    irffbd_bin = _find_irffbd()
    if not irffbd_bin.exists():
        pytest.skip(f"irffbd binary not found at {irffbd_bin}")
    if not os.access("/dev/uinput", os.R_OK | os.W_OK):
        pytest.skip("/dev/uinput not accessible for virtual wheel creation")

    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)
        shm_path = tmp / "irsdk_mirror"
        sock_path = tmp / "irffb.sock"
        ini_path = tmp / "profiles.ini"

        mock = MockIrsdkMirror(shm_path)
        mock.set_session("mx5 mx52016", 7500.0)
        mock.push_frame(speed=35.0, rpm=5200.0, on_track=True)

        proc = subprocess.Popen(
            [
                str(irffbd_bin),
                "--no-evdev",
                "--shm",
                str(shm_path),
                "--socket",
                str(sock_path),
                "--config",
                str(ini_path),
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )

        client = None
        win = None
        try:
            assert _wait_until(lambda: sock_path.exists(), timeout_s=4.0), (
                f"irffbd failed to create socket; stderr={proc.stderr.read() if proc.poll() is not None else ''}"
            )
            assert proc.poll() is None

            client = IpcClient(socket_path=str(sock_path), reconnect_interval_ms=100)
            win = MainWindow(client)
            client.start()

            assert _wait_until(lambda: "Connected" in win._daemon_pill.text(), timeout_s=3.0)
            assert _wait_until(lambda: "mx5 mx52016" in win._car_label.text(), timeout_s=3.0)

            # Push another frame so telemetry panel shows live RPM & speed
            mock.push_frame(speed=35.0, rpm=5200.0, on_track=True)
            assert _wait_until(
                lambda: "5,200 / 7,500" in win._telemetry_panel._rpm_label.text(),
                timeout_s=3.0,
            )
            assert "126.0 km/h" in win._telemetry_panel._speed_label.text()
            assert win._track_pill.text() == "On Track"

            # Adjust slider via GUI -> triggers set_settings to daemon
            win._sliders["max_force"]._slider.setValue(38)
            _wait_until(lambda: False, timeout_s=0.15)

            # Switch car in shared memory -> daemon auto-switches profile & notifies GUI
            mock.set_session("dallarap217", 8500.0)
            mock.push_frame(speed=50.0, rpm=7250.0, on_track=True)
            assert _wait_until(lambda: "dallarap217" in win._car_label.text(), timeout_s=3.0)
            assert _wait_until(
                lambda: "7,250 / 8,500" in win._telemetry_panel._rpm_label.text(),
                timeout_s=3.0,
            )
            assert "180.0 km/h" in win._telemetry_panel._speed_label.text()

            # Clean shutdown flushes profiles.ini
            proc.send_signal(signal.SIGTERM)
            proc.wait(timeout=5)
            assert proc.returncode == 0

            ini_text = ini_path.read_text(encoding="utf-8")
            assert "[mx5 mx52016]" in ini_text
            assert "max_force" in ini_text
        finally:
            if win is not None:
                win.close()
            if client is not None:
                client.stop()
            if proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=3)
            mock.close()


def _ioc_read(kind: str, nr: int, size: int) -> int:
    return (2 << 30) | (ord(kind) << 8) | nr | (size << 16)


def _has_bit(bits: bytes, bit: int) -> bool:
    return bool(bits[bit // 8] & (1 << (bit % 8)))


def _open_node(path: str) -> int | None:
    try:
        return os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    except OSError:
        return None


def _other_ff_wheels() -> list[str]:
    """Names of force-feedback devices other than irFFB's own virtual wheel."""
    names = []
    for node in sorted(Path("/dev/input").glob("event*")):
        fd = _open_node(str(node))
        if fd is None:
            continue
        try:
            ev_bits = bytearray(8)
            fcntl.ioctl(fd, _ioc_read("E", 0x20, len(ev_bits)), ev_bits)
            if not _has_bit(ev_bits, EV_FF):
                continue
            ff_bits = bytearray(16)
            fcntl.ioctl(fd, _ioc_read("E", 0x20 + EV_FF, len(ff_bits)), ff_bits)
            if not _has_bit(ff_bits, FF_CONSTANT):
                continue
            name = bytearray(256)
            fcntl.ioctl(fd, _ioc_read("E", 0x06, len(name)), name)
            decoded = name.split(b"\0", 1)[0].decode("utf-8", "replace")
            if "irFFB" not in decoded:
                names.append(decoded)
        finally:
            os.close(fd)
    return names


def _exposes_axis(path: str, code: int) -> bool:
    fd = _open_node(path)
    if fd is None:
        return False
    try:
        bits = bytearray(8)
        fcntl.ioctl(fd, _ioc_read("E", 0x20 + EV_ABS, len(bits)), bits)
    finally:
        os.close(fd)
    return _has_bit(bits, code)


def _device_id(event_path: str) -> str:
    """Kernel identity behind an event node. Changes when the device is recreated,
    even if the kernel hands the new device the same event number."""
    return os.path.realpath(f"/sys/class/input/{Path(event_path).name}")


def _cpu_seconds(pid: int) -> float:
    with open(f"/proc/{pid}/stat", "rb") as f:
        # After "comm": state is field 3, utime is 14 and stime is 15.
        fields = f.read().rsplit(b")", 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / os.sysconf("SC_CLK_TCK")


class FakeWheel:
    """Drives the fake_wheel helper: a virtual wheel that can be unplugged and plugged back in."""

    def __init__(self, binary: Path) -> None:
        self.lines: list[str] = []
        self._proc = subprocess.Popen(
            [str(binary)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self) -> None:
        assert self._proc.stdout is not None
        for line in self._proc.stdout:
            self.lines.append(line.rstrip("\n"))

    def command(self, text: str) -> None:
        assert self._proc.stdin is not None
        self._proc.stdin.write(text + "\n")
        self._proc.stdin.flush()

    def find(self, prefix: str, start: int = 0) -> tuple[int, str] | None:
        for index in range(start, len(self.lines)):
            if self.lines[index].startswith(prefix):
                return index, self.lines[index]
        return None

    def close(self) -> None:
        self._proc.terminate()
        try:
            self._proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self._proc.kill()
            self._proc.wait(timeout=3)


def test_e2e_daemon_wheel_reconnect(qapp: QApplication) -> None:
    """A wheel that disappears must not spin the daemon, and must be picked up again."""
    irffbd_bin = _find_irffbd()
    if not irffbd_bin.exists():
        pytest.skip(f"irffbd binary not found at {irffbd_bin}")
    if not os.access("/dev/uinput", os.R_OK | os.W_OK):
        pytest.skip("/dev/uinput not accessible for virtual wheel creation")
    if _other_ff_wheels():
        pytest.skip("a physical force-feedback device is attached; this test drives whatever wheel appears")
    fake_wheel_bin = Path(os.environ.get("IRFFB_FAKE_WHEEL_BIN", REPO_ROOT / "build" / "fake_wheel"))
    if not fake_wheel_bin.exists():
        pytest.skip(f"fake_wheel helper not found at {fake_wheel_bin}")

    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)
        sock_path = tmp / "irffb.sock"
        proc = subprocess.Popen(
            [
                str(irffbd_bin),
                "--shm",
                str(tmp / "irsdk_mirror"),
                "--socket",
                str(sock_path),
                "--config",
                str(tmp / "profiles.ini"),
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )

        statuses: list[dict] = []
        client = None
        fake = None
        try:
            assert _wait_until(lambda: sock_path.exists(), timeout_s=4.0), (
                f"irffbd failed to create socket; stderr={proc.stderr.read() if proc.poll() is not None else ''}"
            )
            assert proc.poll() is None

            client = IpcClient(socket_path=str(sock_path), reconnect_interval_ms=100)
            client.statusReceived.connect(statuses.append)
            client.start()
            assert _wait_until(lambda: bool(statuses), timeout_s=3.0)

            initial = statuses[0]
            assert initial["uinput_ready"] is True
            assert initial["evdev_ready"] is False
            virtual_before = str(initial["uinput_path"])
            virtual_id_before = _device_id(virtual_before)
            assert not _exposes_axis(virtual_before, ABS_Y)

            # The wheel is powered on after the daemon: it must be picked up...
            fake = FakeWheel(fake_wheel_bin)
            assert _wait_until(lambda: fake.find("READY") is not None, timeout_s=5.0)
            assert _wait_until(lambda: any(s.get("evdev_ready") for s in statuses), timeout_s=8.0), (
                "daemon did not attach to the wheel that appeared after startup"
            )
            attached = [s for s in statuses if s.get("evdev_ready")][-1]
            assert attached["evdev_name"] == "Test Rig Wheel Pro"
            assert _wait_until(lambda: fake.find("FF") is not None, timeout_s=3.0), (
                "daemon did not upload a force effect to the wheel"
            )

            # ...and the virtual wheel rebuilt from it, so the game can see the pedals.
            rebuilt: list[dict] = []

            def _rebuilt() -> bool:
                rebuilt[:] = [
                    s
                    for s in statuses
                    if s.get("evdev_ready") and _exposes_axis(str(s["uinput_path"]), ABS_Y)
                ]
                return bool(rebuilt)

            assert _wait_until(_rebuilt, timeout_s=5.0), "virtual wheel was not rebuilt from the new wheel"
            virtual_id_after = _device_id(str(rebuilt[0]["uinput_path"]))
            assert virtual_id_after != virtual_id_before

            # Unplug: the daemon must notice and stay idle.
            fake.command("destroy")
            assert _wait_until(
                lambda: sum(1 for s in statuses if not s.get("evdev_ready")) >= 2, timeout_s=8.0
            ), "daemon did not report the wheel as disconnected"
            cpu_before = _cpu_seconds(proc.pid)
            time.sleep(1.0)
            cpu_used = _cpu_seconds(proc.pid) - cpu_before
            assert cpu_used < 0.15, f"daemon used {cpu_used:.2f}s of CPU in 1s without a wheel"

            # Plug it back in: it is attached again, without a second rebuild.
            uploaded = fake.find("FF")
            assert uploaded is not None
            fake.command("create")
            assert _wait_until(lambda: fake.find("READY", uploaded[0] + 1) is not None, timeout_s=5.0)
            assert _wait_until(
                lambda: sum(1 for s in statuses if s.get("evdev_ready")) >= 2
                and fake.find("FF", uploaded[0] + 1) is not None,
                timeout_s=8.0,
            ), "daemon did not reattach to the wheel"
            reattached = [s for s in statuses if s.get("evdev_ready")][-1]
            assert reattached["evdev_name"] == "Test Rig Wheel Pro"
            assert _device_id(str(reattached["uinput_path"])) == virtual_id_after

            proc.send_signal(signal.SIGTERM)
            proc.wait(timeout=5)
            assert proc.returncode == 0
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=3)
            if client is not None:
                client.stop()
            if fake is not None:
                fake.close()

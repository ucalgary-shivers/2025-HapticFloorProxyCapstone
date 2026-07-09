"""
PROTOTYPE — throwaway latency measurement tool.
Question: where does the >1s closed-loop position-change latency come from?

Run with:
    python latency_test.py --config haptic_config.json

Requires the motor_latency_prototype firmware (v3) flashed to each ESP32.
"""

import argparse
import json
import math
import statistics
import struct
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import hid 

BOLD = "\x1b[1m"
DIM = "\x1b[2m"
RESET = "\x1b[0m"
CLEAR = "\x1b[2J\x1b[H"

DEFAULT_VID = 0x303A
DEFAULT_PID = 0x8123

TELEMETRY_REPORT_ID = 1
COMMAND_REPORT_ID = 2
MODE_REPORT_ID = 3
PID_REPORT_ID = 4
 
TELEMETRY_FMT = "<fffIIII"          # pos, vel, torque, telem_ms, cmd_recv_ms, cmd_dequeue_ms, seq
TELEMETRY_LEN = struct.calcsize(TELEMETRY_FMT)  # 28 bytes

COMMAND_FMT = "<If"                  # seq, value
PID_FMT = "<ffff"  


@dataclass
class CommandEvent:
    seq: int
    value: float
    send_time: float


@dataclass
class TelemetryEvent:
    position: float
    velocity: float
    torque: float
    telem_millis: int
    cmd_recv_millis: int
    cmd_dequeue_millis: int
    seq: int
    recv_time: float


class LatencyTracker:
    def __init__(self, motor_id, window_size=2000):
        self.motor_id = motor_id
        self.last_command = None
        self.last_telem = None
        self._rtts = []
        self._rtts_all = []
        self._esp_lats = []
        self._window_size = window_size
        self._seen_seq = set()
        self._recent_commands = {}      # seq -> send_time
        self._recent_order = []          # FIFO eviction order
        self._max_recent = 10

    def record_command(self, seq, value, send_time):
        self.last_command = CommandEvent(seq, value, send_time)
        self._recent_commands[seq] = send_time
        self._recent_order.append(seq)
        if len(self._recent_order) > self._max_recent:
            old_seq = self._recent_order.pop(0)
            self._recent_commands.pop(old_seq, None)

    def record_telemetry(self, position, velocity, torque, telem_millis,
                         cmd_recv_millis, cmd_dequeue_millis, seq, recv_time):
        self.last_telem = TelemetryEvent(
            position, velocity, torque, telem_millis,
            cmd_recv_millis, cmd_dequeue_millis, seq, recv_time,
        )

        if self.last_command is None:
            return

        if seq == 0:
            return

        # all telemetry — match seq against recent command window
        cmd_send_time = self._recent_commands.get(seq)
        if cmd_send_time is not None:
            rtt_all = (recv_time - cmd_send_time) * 1000.0
            self._rtts_all.append(rtt_all)
            if len(self._rtts_all) > self._window_size:
                self._rtts_all = self._rtts_all[-self._window_size:]

        # filtered — latest command + deduplicate
        if seq != self.last_command.seq:
            return

        if seq in self._seen_seq:
            return

        self._seen_seq.add(seq)

        rtt = (recv_time - self.last_command.send_time) * 1000.0
        self._rtts.append(rtt)
        if len(self._rtts) > self._window_size:
            self._rtts = self._rtts[-self._window_size:]

        esp_lat = telem_millis - cmd_recv_millis
        if esp_lat >= 0:
            self._esp_lats.append(float(esp_lat))
            if len(self._esp_lats) > self._window_size:
                self._esp_lats = self._esp_lats[-self._window_size:]

        if len(self._seen_seq) > self._window_size * 4:
            self._seen_seq = set(
                sorted(self._seen_seq)[-self._window_size * 2:]
            )

    def rtt_stats(self):
        return _compute_stats(self._rtts)

    def rtt_all_stats(self):
        return _compute_stats(self._rtts_all)

    def esp_lat_stats(self):
        return _compute_stats(self._esp_lats)

    def reset(self):
        self._rtts = []
        self._rtts_all = []
        self._esp_lats = []
        self._seen_seq = set()
        self._recent_commands = {}
        self._recent_order = []


def _compute_stats(samples):
    if len(samples) < 2:
        return None
    s = sorted(samples)
    n = len(s)
    return {
        "n": n,
        "min": s[0],
        "max": s[-1],
        "avg": statistics.mean(s),
        "p50": s[n // 2],
        "p95": s[int(n * 0.95)],
        "p99": s[min(int(n * 0.99), n - 1)],
    }



def format_latency(ms):
    if ms < 10:
        return f"{ms:5.1f}ms"
    if ms < 100:
        return f"{ms:5.0f}ms"
    if ms < 1000:
        return f"{BOLD}{ms:5.0f}ms{RESET}"
    return f"{BOLD}\x1b[31m{ms:5.0f}ms{RESET}"


def format_stats_row(label, stats):
    if stats is None:
        return f"    {label}: {DIM}need more samples{RESET}"
    return (
        f"    {label}: "
        f"min={format_latency(stats['min'])} "
        f"avg={format_latency(stats['avg'])} "
        f"max={format_latency(stats['max'])} "
        f"p50={format_latency(stats['p50'])} "
        f"p95={format_latency(stats['p95'])} "
        f"p99={format_latency(stats['p99'])} "
        f"n={stats['n']}"
    )


def render(motor_links, trackers, control_hz, print_hz, freq, amplitude,
           missing_ids):
    print(CLEAR)
    print(f"{BOLD}=== LATENCY PROTOTYPE ==={RESET}")
    print(f"{DIM}(throwaway code — answers: where is the >1s closed-loop latency?){RESET}")
    print()

    for motor_id in sorted(motor_links.keys()):
        m1 = motor_links[motor_id]
        tracker = trackers[motor_id]
        #print(str(tracker))
        #print(str(tracker is not None))
        
        if not m1.is_ready:
            print(f"  {BOLD}Motor {motor_id}:{RESET} {DIM}not ready{RESET}")
            print()
            continue

        rtt_stats = tracker.rtt_stats() if tracker is not None else None
        rtt_all_stats = tracker.rtt_all_stats() if tracker is not None else None
        esp_stats = tracker.esp_lat_stats() if tracker is not None else None

        print(f"  {BOLD}Motor {motor_id}:{RESET}")
        print(format_stats_row("RTT", rtt_stats))
        print(format_stats_row("RTT.a", rtt_all_stats))
        print(format_stats_row("ESP", esp_stats))
        print()

    if missing_ids:
        print(f"  Missing motors: {missing_ids}")
        print()

    print(f"  {BOLD}PARAMS:{RESET}  freq={freq:.2f}Hz  amp={amplitude:.2f}  "
          f"control={control_hz}Hz  print={print_hz}Hz")
    print()
    print(f"  {BOLD}[+]{RESET} control+100Hz  {BOLD}[-]{RESET} control-100Hz  "
          f"{BOLD}[P]{RESET} print+5Hz  {BOLD}[p]{RESET} print-5Hz")
    print(f"  {BOLD}[r]{RESET} reset stats  {BOLD}[q]{RESET} quit")


class MotorLinkHID:
    def __init__(self, motor_id, path=None, vid=DEFAULT_VID, pid=DEFAULT_PID):
        self.motor_id = motor_id        
        self.dev = hid.device()
        if path is not None:
            self.dev.open_path(path)
        else:
            self.dev.open(vid, pid)
        self.dev.set_nonblocking(True)    
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self._ready = False
        self.latest_telem = None
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):        
        self._ready = True
        self.thread.start()

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=1.0)
        self.ser.close()

    def send_command(self, seq, value):
        payload = struct.pack(COMMAND_FMT, seq, value)
        report = bytes([COMMAND_REPORT_ID]) + payload
        with self.lock:
            self.dev.write(report)

    def send_mode(self, mode_int):
        report = bytes([MODE_REPORT_ID, mode_int])
        with self.lock:
            self.dev.write(report)

    def send_pid(self, kp, damping, max_torque, filter_alpha):
        payload = struct.pack(PID_FMT, kp, damping, max_torque, filter_alpha)
        report = bytes([PID_REPORT_ID]) + payload
        with self.lock:
            self.dev.write(report)

    def get_telemetry(self):
        with self.lock:
            return self.latest_telem

    def is_ready(self):
        with self.lock:
            return self.state == "ready"

    def _run(self):
        read_len = TELEMETRY_LEN + 1
        while not self.stop_event.is_set():
            try:
                data = self.dev.read(read_len, timeout_ms=2)
                if not data:
                    continue
                report_id = data[0]
                
                if report_id != TELEMETRY_REPORT_ID:
                    continue
                payload = bytes(data[1:1 + TELEMETRY_LEN])
                
                if len(payload) < TELEMETRY_LEN:
                    continue
                
                position, velocity, torque, telem_ms, cmd_recv_ms, cmd_dequeue_ms, seq = \
                    struct.unpack(TELEMETRY_FMT, payload)
                telem = {
                    "motor_id": self.motor_id,
                    "position": position,
                    "velocity": velocity,
                    "torque": torque,
                    "telem_millis": telem_ms,
                    "cmd_recv_millis": cmd_recv_ms,
                    "cmd_dequeue_millis": cmd_dequeue_ms,
                    "seq": seq,
                    "receive_time": time.monotonic(),
                }
                with self.lock:
                    self.latest_telem = telem
            except OSError:
                self.stop_event.set()


def getch():
    import os
    if os.name == "nt":
        import msvcrt
        return msvcrt.getch().decode("latin-1", errors="ignore").lower()
    import termios
    import tty
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        return sys.stdin.read(1).lower()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def kbhit():
    import os
    if os.name == "nt":
        import msvcrt
        return msvcrt.kbhit()
    import select
    return select.select([sys.stdin], [], [], 0)[0] != []



def load_config(path):
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def main():
    parser = argparse.ArgumentParser(
        description="PROTOTYPE — latency measurement for closed-loop haptic control"
    )
    parser.add_argument("--config", default="haptic_config_hid.json", help="JSON config file")
    parser.add_argument("--vid", type=lambda x: int(x, 0), default=None)
    parser.add_argument("--pid", type=lambda x: int(x, 0), default=None)
    parser.add_argument("--freq", type=float, default=None)
    parser.add_argument("--amplitude", type=float, default=None)
    parser.add_argument("--control-hz", type=float, default=1000)
    parser.add_argument("--print-hz", type=float, default=20.0)
    args = parser.parse_args()

    config_path = Path(args.config) if args.config else None
    config = {}
    if config_path is not None:
        config = load_config(config_path)

    motor_devices = config.get("motor_devices", {})
    if not motor_devices:
        motor_devices = {"1": {"vid": hex(args.vid or DEFAULT_VID), "pid": hex(args.pid or DEFAULT_PID)}}
   
    osc_cfg = config.get("oscillation", {})
    freq = args.freq if args.freq is not None else float(osc_cfg.get("frequency", 0.5))
    amplitude = (
        args.amplitude
        if args.amplitude is not None
        else float(osc_cfg.get("amplitude", 1.0))
    )

    control_hz = (
        args.control_hz
        if args.control_hz is not None
        else float(config.get("control_hz", 400))
    )
    print_hz = args.print_hz

    motor_params = config.get("motor_parameters", {})
    pid_kp = float(motor_params.get("kp", 6.0))
    pid_damping = float(motor_params.get("damping", 0.15))
    pid_max_torque = float(motor_params.get("max_torque", 1.5))
    pid_filter_alpha = float(motor_params.get("filter_alpha", 0.15))

    motor_links = {}
    trackers = {}
    seq_counters = {}

    for motor_id_str, dev_cfg in motor_devices.items():
        motor_id = int(motor_id_str)        
        vid = int(dev_cfg.get("vid", hex(DEFAULT_VID)), 0)
        pid_val = int(dev_cfg.get("pid", hex(DEFAULT_PID)), 0)
        
        try:
            link = MotorLinkHID(motor_id, vid=vid, pid=pid_val)
        except OSError as e:
            print(f"Error: could not open HID device for motor {motor_id}: {e}")
            sys.exit(1)
            
        link.start()
        motor_links[motor_id] = link
        trackers[motor_id] = LatencyTracker(motor_id)
        seq_counters[motor_id] = 1


    ready_ids = sorted(motor_links.keys())
    missing_ids = []
    
    for motor_id in ready_ids:
        ml = motor_links[motor_id]
        ml.send_mode(1)  # MODE_POSITION
        ml.send_pid(pid_kp, pid_damping, pid_max_torque, pid_filter_alpha)


    start_time = time.monotonic()
    last_command_time = start_time
    last_print_time = start_time

    try:
        while True:
            now = time.monotonic()

            for motor_id in ready_ids:
                ml = motor_links[motor_id]
                telem = ml.get_telemetry()
                if telem is not None:
                    #print(str(motor_id) + ": " + str(telem["seq"]))
                    trackers[motor_id].record_telemetry(
                        telem["position"],
                        telem["velocity"],
                        telem["torque"],
                        telem["telem_millis"],
                        telem["cmd_recv_millis"],
                        telem["cmd_dequeue_millis"],
                        telem["seq"],
                        telem["receive_time"],
                    )

            if now - last_command_time >= 1.0 / control_hz:
                for motor_id in ready_ids:
                    t = now - start_time
                    target = float(amplitude) * math.sin(
                        2.0 * math.pi * float(freq) * t
                    )
                    seq = seq_counters[motor_id]
                    motor_links[motor_id].send_command(seq, target)
                    trackers[motor_id].record_command(seq, target, now)
                    seq_counters[motor_id] += 1
                last_command_time = now

            if now - last_print_time >= 1.0 / print_hz:
                render(
                    motor_links, trackers, int(control_hz), int(print_hz),
                    freq, amplitude, missing_ids,
                )
                last_print_time = now

            while kbhit():
                key = getch()
                if key == "q":
                    raise KeyboardInterrupt
                elif key == "+" or key == "=":
                    control_hz = min(2000, control_hz + 100)
                elif key == "-":
                    control_hz = max(10, control_hz - 100)
                elif key == "p":
                    print_hz = max(1, print_hz - 5)
                elif key == "P":
                    print_hz = min(60, print_hz + 5)
                elif key == "r":
                    for t in trackers.values():
                        t.reset()
                    start_time = now
                    last_command_time = now
                    seq_counters = {
                        motor_id: 1 for motor_id in ready_ids
                    }

            time.sleep(0.0002)
    except KeyboardInterrupt:
        pass
    finally:
        for motor_id in ready_ids:
            motor_links[motor_id].send_command(0, 0.0)
        for ms in motor_links.values():
            ms.close()
        print(CLEAR)
        print("Done.")


if __name__ == "__main__":
    main()

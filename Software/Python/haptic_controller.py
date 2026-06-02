import argparse
import json
import math
import os
import threading
import time
from pathlib import Path

import serial


MODE_OFF = 0
MODE_SPRING = 1
MODE_OSCILLATION = 2
MODE_WAVE = 3
MODE_SYNCHRONIZED = 4


def clamp(value, low, high):
    return max(low, min(high, value))


def load_config(path):
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


class SerialLink:
    def __init__(self, port, baudrate):
        self.ser = serial.Serial(port, baudrate, timeout=0.001, write_timeout=0.001)
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.latest_telem_by_motor = {}
        self.active_motors = set()
        self.pending_v_cmd = None
        self.pending_mode_cmd = None
        self.pending_telem_cmd = None
        self._prev_telem = {}
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=1.0)
        self.ser.close()

    def get_all_telemetry(self):
        with self.lock:
            result = {}
            for motor_id, telem in self.latest_telem_by_motor.items():
                interp_pos = self._interpolate_position(motor_id, telem)
                result[motor_id] = {
                    "motor_id": telem["motor_id"],
                    "position": interp_pos,
                    "velocity": telem["velocity"],
                    "torque": telem["torque"],
                    "timestamp_ms": telem["timestamp_ms"],
                    "receive_time": telem["receive_time"],
                }
            return result

    def get_active_motors(self):
        with self.lock:
            return sorted(self.active_motors)

    def send_commands(self, commands):
        if not commands:
            return
        parts = [f"{motor_id},{commands[motor_id]:.4f}" for motor_id in sorted(commands)]
        cmd = ("V," + ",".join(parts) + "\n").encode("ascii")
        with self.lock:
            self.pending_v_cmd = cmd

    def set_mode(self, mode_str):
        cmd = f"MODE,{mode_str}\n".encode("ascii")
        with self.lock:
            self.pending_mode_cmd = cmd

    def set_telem_mode(self, mode_str):
        cmd = f"TELEM,{mode_str}\n".encode("ascii")
        with self.lock:
            self.pending_telem_cmd = cmd

    def _parse_telemetry(self, line):
        parts = line.split(",")
        if len(parts) < 2 or parts[0] != "T":
            return None

        num_fields = len(parts) - 1
        if num_fields % 5 == 0:
            fields_per = 5
            has_velocity = True
        elif num_fields % 3 == 0:
            fields_per = 3
            has_velocity = False
        else:
            return None

        result = {}
        receive_time = time.monotonic()
        for i in range(1, len(parts), fields_per):
            try:
                motor_id = int(parts[i])
                result[motor_id] = {
                    "motor_id": motor_id,
                    "timestamp_ms": int(parts[i + 1]),
                    "position": float(parts[i + 2]),
                    "velocity": float(parts[i + 3]) if has_velocity else None,
                    "torque": float(parts[i + 4]) if has_velocity else None,
                    "receive_time": receive_time,
                }
            except (ValueError, IndexError):
                continue
        return result

    def _interpolate_position(self, motor_id, telem):
        if telem["velocity"] is not None:
            elapsed = time.monotonic() - telem["receive_time"]
            return telem["position"] + telem["velocity"] * elapsed
        prev = self._prev_telem.get(motor_id)
        if prev is None:
            return telem["position"]
        elapsed_since_curr = time.monotonic() - telem["receive_time"]
        interval = telem["receive_time"] - prev["receive_time"]
        if interval <= 0:
            return telem["position"]
        slope = (telem["position"] - prev["position"]) / interval
        return telem["position"] + slope * elapsed_since_curr

    def _run(self):
        while not self.stop_event.is_set():
            try:
                line = self.ser.readline().decode("ascii", errors="ignore").strip()
                if line:
                    if line.startswith("JOIN,"):
                        try:
                            motor_id = int(line.split(",")[1])
                            with self.lock:
                                self.active_motors.add(motor_id)
                        except (ValueError, IndexError):
                            pass
                    elif line.startswith("LEAVE,"):
                        try:
                            motor_id = int(line.split(",")[1])
                            with self.lock:
                                self.active_motors.discard(motor_id)
                                self.latest_telem_by_motor.pop(motor_id, None)
                        except (ValueError, IndexError):
                            pass
                    elif not line.startswith("D,"):
                        telemetry = self._parse_telemetry(line)
                        if telemetry is not None:
                            with self.lock:
                                for motor_id, telem in telemetry.items():
                                    self.active_motors.add(motor_id)
                                    if motor_id in self.latest_telem_by_motor:
                                        prev = self.latest_telem_by_motor[motor_id]
                                        self._prev_telem[motor_id] = {
                                            "position": prev["position"],
                                            "receive_time": prev.get("receive_time", 0),
                                        }
                                    self.latest_telem_by_motor[motor_id] = telem

                with self.lock:
                    v_cmd = self.pending_v_cmd
                    self.pending_v_cmd = None
                    mode_cmd = self.pending_mode_cmd
                    self.pending_mode_cmd = None
                    telem_cmd = self.pending_telem_cmd
                    self.pending_telem_cmd = None

                if mode_cmd is not None:
                    self.ser.write(mode_cmd)
                if telem_cmd is not None:
                    self.ser.write(telem_cmd)
                if v_cmd is not None:
                    self.ser.write(v_cmd)
            except serial.SerialException:
                self.stop_event.set()
            except OSError:
                self.stop_event.set()


def compute_commands(active_motors, telemetry_by_motor, cfg, start_time):
    mode = int(cfg.get("mode", MODE_OFF))
    control_mode = cfg.get("control_mode", "torque")
    max_torque = float(cfg.get("max_torque", 1.5))
    t = time.monotonic() - start_time

    kp = float(cfg.get("kp", 6.0))
    damping = float(cfg.get("damping", 0.15))
    commands = {}

    def apply_pd(motor_id, target_pos, pkp, pdamp):
        telem = telemetry_by_motor.get(motor_id)
        if telem is None:
            return None
        pos = telem["position"]
        vel = telem["velocity"] if telem["velocity"] is not None else 0.0
        torque = pkp * (target_pos - pos) - pdamp * vel
        return clamp(torque, -max_torque, max_torque)

    if mode == MODE_OFF:
        for motor_id in active_motors:
            if control_mode == "position":
                telem = telemetry_by_motor.get(motor_id)
                commands[motor_id] = telem["position"] if telem else 0.0
            else:
                commands[motor_id] = 0.0

    elif mode == MODE_SPRING:
        spring_k = float(cfg.get("spring_k", 1.0))
        for motor_id in active_motors:
            if control_mode == "position":
                commands[motor_id] = 0.0
            else:
                telem = telemetry_by_motor.get(motor_id)
                pos = telem["position"] if telem is not None else None
                if pos is None:
                    commands[motor_id] = 0.0
                else:
                    commands[motor_id] = clamp(-spring_k * pos, -max_torque, max_torque)

    elif mode == MODE_OSCILLATION:
        osc = cfg.get("oscillation", {})
        freq = float(osc.get("frequency", 0.25))
        amplitude = float(osc.get("amplitude", max_torque))
        osc_kp = float(osc.get("kp", kp))
        osc_damping = float(osc.get("damping", damping))
        for motor_id in active_motors:
            target_pos = amplitude * math.sin(2.0 * math.pi * freq * t)
            if control_mode == "position":
                commands[motor_id] = target_pos
            else:
                tq = apply_pd(motor_id, target_pos, osc_kp, osc_damping)
                commands[motor_id] = tq if tq is not None else 0.0

    elif mode == MODE_WAVE:
        osc = cfg.get("oscillation", {})
        freq = float(osc.get("frequency", 0.25))
        amplitude = float(osc.get("amplitude", max_torque))
        phase_per = float(osc.get("phase_per_motor", math.pi / 3.0))
        osc_kp = float(osc.get("kp", kp))
        osc_damping = float(osc.get("damping", damping))
        min_id = min(active_motors) if active_motors else 1
        for motor_id in active_motors:
            phase = phase_per * (motor_id - min_id)
            target_pos = amplitude * math.sin(2.0 * math.pi * freq * t + phase)
            if control_mode == "position":
                commands[motor_id] = target_pos
            else:
                tq = apply_pd(motor_id, target_pos, osc_kp, osc_damping)
                commands[motor_id] = tq if tq is not None else 0.0

    elif mode == MODE_SYNCHRONIZED:
        sync_kp = float(cfg.get("kp", 6.0))
        sync_damping = float(cfg.get("damping", 0.3))
        for motor_id in active_motors:
            if control_mode == "position":
                commands[motor_id] = 0.0
            else:
                tq = apply_pd(motor_id, 0.0, sync_kp, sync_damping)
                commands[motor_id] = tq if tq is not None else 0.0

    return commands


def main():
    parser = argparse.ArgumentParser(description="Haptic controller - 6 motors, 5 haptic modes.")
    parser.add_argument("--config", default=Path(__file__).with_name("haptic_config.json"))
    parser.add_argument("--port", help="Override serial_port from the config file.")
    args = parser.parse_args()

    config_path = Path(args.config)
    cfg = load_config(config_path)
    cfg_mtime = os.path.getmtime(config_path)
    port = args.port or cfg["serial_port"]
    baudrate = int(cfg.get("baudrate", 921600))
    interval = 1.0 / float(cfg.get("control_hz", 400))

    start_time = time.monotonic()
    last_mode = int(cfg.get("mode", MODE_OFF))
    last_control_mode = cfg.get("control_mode", "torque")
    last_telem_mode = cfg.get("telem_mode", "FULL")

    link = SerialLink(port, baudrate)
    link.start()
    link.set_mode(cfg.get("control_mode", "torque").upper())
    link.set_telem_mode(cfg.get("telem_mode", "FULL").upper())
    try:
        while True:
            try:
                loop_started = time.monotonic()
                new_mtime = os.path.getmtime(config_path)
                if new_mtime != cfg_mtime:
                    cfg = load_config(config_path)
                    cfg_mtime = new_mtime
                    interval = 1.0 / float(cfg.get("control_hz", 400))
                    mode = int(cfg.get("mode", MODE_OFF))
                    if mode != last_mode:
                        start_time = time.monotonic()
                        last_mode = mode
                    control_mode = cfg.get("control_mode", "torque")
                    if control_mode != last_control_mode:
                        link.set_mode(control_mode.upper())
                        last_control_mode = control_mode
                    telem_mode = cfg.get("telem_mode", "FULL")
                    if telem_mode != last_telem_mode:
                        link.set_telem_mode(telem_mode.upper())
                        last_telem_mode = telem_mode

                active = link.get_active_motors()
                if not active:
                    time.sleep(interval)
                    continue

                all_telem = link.get_all_telemetry()
                if not all_telem:
                    time.sleep(interval)
                    continue

                commands = compute_commands(active, all_telem, cfg, start_time)
                if commands:
                    link.send_commands(commands)

                elapsed = time.monotonic() - loop_started
                if elapsed < interval:
                    time.sleep(interval - elapsed)
            except KeyboardInterrupt:
                active = link.get_active_motors()
                if active:
                    link.send_commands({motor_id: 0.0 for motor_id in active})
                break
    finally:
        link.close()


if __name__ == "__main__":
    main()

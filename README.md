# ROVER-ARM-CODE

#!/usr/bin/env python3
```
"""
5-DOF Space Rover Robotic Arm - Python Interface
Joints: Base Rotation, Shoulder, Elbow, Wrist Pitch, Gripper
Talks to a microcontroller (Arduino/Teensy) over serial.
"""

import serial
import time
import json
import threading
import re
from typing import List, Dict, Optional
from datetime import datetime
import logging


class RoverArm:
    """5-DOF Rover Arm Controller"""

    def __init__(self, port: str = '/dev/ttyUSB0', baudrate: int = 115200, log_level: str = 'INFO'):
        self.port = port
        self.baudrate = baudrate
        self.serial_conn: Optional[serial.Serial] = None

        logging.basicConfig(
            level=getattr(logging, log_level.upper()),
            format='%(asctime)s - %(levelname)s - %(message)s',
            handlers=[
                logging.FileHandler('rover_arm.log'),
                logging.StreamHandler()
            ]
        )
        self.logger = logging.getLogger(__name__)

        # 5 joints
        self.joint_names = [
            "Base Rotation",   # 1
            "Shoulder",        # 2
            "Elbow",           # 3
            "Wrist Pitch",     # 4
            "Gripper",         # 5
        ]
        self.joint_ids = [1, 2, 3, 4, 5]

        self.joint_limits = {
            0: (0, 4095),      # Base - full rotation
            1: (1024, 3072),   # Shoulder - 90 deg range
            2: (1024, 3072),   # Elbow - 90 deg range
            3: (1024, 3072),   # Wrist Pitch - 90 deg range
            4: (2048, 3072),   # Gripper - open/close
        }

        # Mission presets
        self.positions = {
            "stowed":   [2048, 2048, 2048, 2048, 2048],  # launch/travel config
            "deploy":   [2048, 1536, 2560, 2048, 2560],  # arm extended, ready to work
            "sample":   [2048, 1024, 1536, 2560, 2560],  # scoop/drill into soil
            "stow_in":  [2048, 2048, 2048, 2048, 2048],  # retract after sampling
            "inspect":  [3072, 2048, 2048, 1536, 2048],  # camera/spectrometer pose
            "calibrate":[2048, 2048, 2048, 2048, 2048],
        }

        self.current_positions = [2048] * 5
        self.selected_joint = 0
        self.is_connected = False
        self.emergency_stop_active = False
        self.monitoring_active = False
        self.monitor_thread = None
        self._lock = threading.Lock()

        # Safety thresholds (checked in _check_emergency_conditions)
        self.max_temperature = 60.0   # deg C
        self.max_current = 1000       # mA
        self.max_voltage_drop = 2.0   # V
        self.command_timeout = 5.0    # s

        self.movement_speed = 50
        self.movement_delay = 0.1

        self.data_log = []
        self.max_log_entries = 1000

    # ------------------------------------------------------------------
    # Connection handling
    # ------------------------------------------------------------------
    def connect(self) -> bool:
        try:
            self.serial_conn = serial.Serial(self.port, self.baudrate, timeout=1)
            time.sleep(2)  # let the microcontroller finish its boot/reset

            response = self.send_command("?")
            if "Not connected" not in response:
                self.is_connected = True
                self.logger.info(f"Connected to rover arm at {self.port}")
                print(f"Connected to rover arm at {self.port}")
                self.start_monitoring()
                return True
            else:
                self.logger.error("Microcontroller not responding")
                return False
        except Exception as e:
            self.logger.error(f"Connection failed: {e}")
            print(f"Connection failed: {e}")
            return False

    def disconnect(self):
        self.stop_monitoring()
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
            self.is_connected = False
            self.logger.info("Disconnected from rover arm")
            print("Disconnected from rover arm")

    def cleanup(self):
        self.disconnect()
        if self.data_log:
            self.export_log("final_rover_arm_log.json")
            self.logger.info("Final log saved")
        print("Cleanup completed")

    def send_command(self, command: str) -> str:
        """Send a command and read back whatever response arrives within the timeout."""
        if not self.serial_conn or not self.serial_conn.is_open:
            return "Not connected"

        try:
            with self._lock:
                self.serial_conn.reset_input_buffer()
                self.serial_conn.write(f"{command}\n".encode())

                response = ""
                start = time.time()
                while time.time() - start < self.command_timeout:
                    if self.serial_conn.in_waiting > 0:
                        response += self.serial_conn.read(self.serial_conn.in_waiting).decode(errors="replace")
                        # small settle window in case more bytes are still arriving
                        time.sleep(0.02)
                        if self.serial_conn.in_waiting == 0:
                            break
                    else:
                        time.sleep(0.01)
                return response.strip()
        except Exception as e:
            return f"Error: {e}"

    # ------------------------------------------------------------------
    # Preset positions
    # ------------------------------------------------------------------
    def move_to_position(self, position_name: str):
        if position_name not in self.positions:
            print(f"Unknown position: {position_name}")
            return
        print(f"Moving to {position_name.upper()}...")
        target = self.positions[position_name]
        self.smooth_move(target, duration=2.0)

    def stowed(self):
        self.move_to_position("stowed")

    def deploy(self):
        self.move_to_position("deploy")

    def sample_mode(self):
        self.move_to_position("sample")

    def stow_in(self):
        self.move_to_position("stow_in")

    def inspect_mode(self):
        self.move_to_position("inspect")

    # ------------------------------------------------------------------
    # Joint / gripper control
    # ------------------------------------------------------------------
    def select_joint(self, joint_num: int):
        if 1 <= joint_num <= 5:
            self.selected_joint = joint_num - 1
            print(f"Selected: {self.joint_names[self.selected_joint]}")
            response = self.send_command(str(joint_num))
            print(response)
        else:
            print("Invalid joint number. Use 1-5")

    def adjust_joint(self, direction: str, steps: int = 50):
        if direction in ('+', '-'):
            idx = self.selected_joint
            lo, hi = self.joint_limits[idx]
            delta = steps if direction == '+' else -steps
            new_pos = self.current_positions[idx] + delta
            new_pos = max(lo, min(hi, new_pos))  # clamp to joint limits
            print(f"Moving {self.joint_names[idx]} {direction}{steps} -> {new_pos}")
            response = self.send_command(f"{direction}{steps}")
            self.current_positions[idx] = new_pos
            print(response)
        else:
            print("Use '+' or '-' to adjust joint position")

    def open_gripper(self):
        print("Opening gripper...")
        self.select_joint(5)
        self.adjust_joint('-', 100)

    def close_gripper(self):
        print("Closing gripper...")
        self.select_joint(5)
        self.adjust_joint('+', 100)

    # ------------------------------------------------------------------
    # End-effector tool control (drill / scoop / probe)
    # ------------------------------------------------------------------
    def start_tool(self):
        """Activate the end-effector tool (drill/scoop/probe)."""
        print("Activating sampling tool...")
        response = self.send_command("x")
        print(response)

    def stop_tool(self):
        print("Deactivating sampling tool...")
        response = self.send_command("y")
        print(response)

    # ------------------------------------------------------------------
    # Safety
    # ------------------------------------------------------------------
    def emergency_stop(self):
        """Hard stop: cut torque on all joints."""
        print("EMERGENCY STOP!")
        self.emergency_stop_active = True
        response = self.send_command("e")
        print(response)

    def clear_emergency_stop(self):
        """Re-enable torque after an emergency stop, once it's safe to do so."""
        self.emergency_stop_active = False
        response = self.send_command("t")
        print(response)

    def toggle_torque(self):
        print("Toggling torque...")
        response = self.send_command("t")
        print(response)

    def monitor_systems(self) -> str:
        response = self.send_command("m")
        print(response)
        return response

    def calibrate_arm(self):
        print("Starting arm calibration...")
        response = self.send_command("c")
        print(response)

    def get_status(self) -> str:
        response = self.send_command("?")
        print(response)
        return response

    # ------------------------------------------------------------------
    # Background monitoring
    # ------------------------------------------------------------------
    def start_monitoring(self):
        if not self.monitoring_active:
            self.monitoring_active = True
            self.monitor_thread = threading.Thread(target=self._monitor_loop, daemon=True)
            self.monitor_thread.start()
            self.logger.info("Started continuous monitoring")
            print("Started continuous monitoring")

    def stop_monitoring(self):
        self.monitoring_active = False
        if self.monitor_thread:
            self.monitor_thread.join(timeout=1)
        self.logger.info("Stopped continuous monitoring")
        print("Stopped continuous monitoring")

    def _monitor_loop(self):
        while self.monitoring_active and self.is_connected:
            try:
                response = self.send_command("m")
                if response and "OFFLINE" not in response:
                    self._log_data("monitor", response)

                if self._check_emergency_conditions(response):
                    self.emergency_stop()
                    break

                time.sleep(5)
            except Exception as e:
                self.logger.error(f"Monitoring error: {e}")
                time.sleep(1)

    def _check_emergency_conditions(self, status_response: str) -> bool:
        """Parse the firmware status string (e.g. 'TEMP:45.2,CURRENT:320,VOLT:11.8')
        and trip the emergency stop on over-temperature or over-current."""
        if not status_response:
            return False
        try:
            temp_match = re.search(r"TEMP:([\d.]+)", status_response)
            current_match = re.search(r"CURRENT:([\d.]+)", status_response)

            if temp_match and float(temp_match.group(1)) > self.max_temperature:
                self.logger.warning(f"Over-temperature detected: {temp_match.group(1)}C")
                return True
            if current_match and float(current_match.group(1)) > self.max_current:
                self.logger.warning(f"Over-current detected: {current_match.group(1)}mA")
                return True
            return False
        except Exception as e:
            self.logger.error(f"Emergency check error: {e}")
            return False

    def _log_data(self, action: str, data: str):
        log_entry = {
            "timestamp": datetime.now().isoformat(),
            "action": action,
            "data": data,
        }
        self.data_log.append(log_entry)
        if len(self.data_log) > self.max_log_entries:
            self.data_log = self.data_log[-self.max_log_entries:]

    # ------------------------------------------------------------------
    # Persistence
    # ------------------------------------------------------------------
    def save_positions(self, filename: str = "rover_arm_positions.json"):
        try:
            data = {
                "timestamp": datetime.now().isoformat(),
                "positions": self.current_positions,
                "joint_names": self.joint_names,
            }
            with open(filename, 'w') as f:
                json.dump(data, f, indent=2)
            print(f"Positions saved to {filename}")
        except Exception as e:
            print(f"Failed to save positions: {e}")

    def load_positions(self, filename: str = "rover_arm_positions.json"):
        try:
            with open(filename, 'r') as f:
                data = json.load(f)
            positions = data.get("positions", self.positions["stowed"])
            for i, pos in enumerate(positions):
                if i < len(self.current_positions):
                    self.current_positions[i] = pos
            print(f"Positions loaded from {filename}")
        except Exception as e:
            print(f"Failed to load positions: {e}")

    def set_speed(self, speed: int):
        if 1 <= speed <= 100:
            self.movement_speed = speed
            print(f"Movement speed set to {speed}")
        else:
            print("Speed must be between 1 and 100")

    def get_log(self, entries: int = 10):
        recent = self.data_log[-entries:] if self.data_log else []
        print(f"\n=== RECENT LOG ENTRIES (last {len(recent)}) ===")
        for entry in recent:
            print(f"{entry['timestamp']} - {entry['action']}: {entry['data'][:100]}")
        print("=" * 50)

    def export_log(self, filename: str = "rover_arm_log.json"):
        try:
            with open(filename, 'w') as f:
                json.dump(self.data_log, f, indent=2)
            print(f"Log exported to {filename}")
        except Exception as e:
            print(f"Failed to export log: {e}")

    # ------------------------------------------------------------------
    # Motion
    # ------------------------------------------------------------------
    def smooth_move(self, target_positions: List[int], duration: float = 2.0):
        """Linearly interpolate from current to target positions,
        sending each joint's intermediate value at every step."""
        if not self.is_connected:
            print("Not connected to arm")
            return
        if self.emergency_stop_active:
            print("Emergency stop active - move blocked")
            return
        if len(target_positions) != len(self.current_positions):
            print(f"Expected {len(self.current_positions)} joint values, got {len(target_positions)}")
            return

        # Clamp targets to joint limits before moving
        clamped = []
        for i, pos in enumerate(target_positions):
            lo, hi = self.joint_limits[i]
            clamped.append(max(lo, min(hi, pos)))

        print(f"Smooth movement over {duration} seconds...")
        start_positions = self.current_positions.copy()
        steps = max(1, int(duration / 0.1))

        for step in range(steps + 1):
            if self.emergency_stop_active:
                print("Emergency stop triggered mid-move - aborting")
                break

            progress = step / steps
            current_pos = [
                int(start_positions[i] + (clamped[i] - start_positions[i]) * progress)
                for i in range(len(clamped))
            ]

            # Send each joint's interpolated target ("<joint_id>:<position>")
            for i, pos in enumerate(current_pos):
                self.send_command(f"{i + 1}:{pos}")

            time.sleep(0.1)

        self.current_positions = clamped
        self.logger.info(f"Smooth movement completed to {clamped}")
        print("Smooth movement completed")

    def sequence_playback(self, sequence_name: str):
        sequences = {
            "sample_collection": [
                ("stowed", self.stowed),
                ("deploy", self.deploy),
                ("open_gripper", self.open_gripper),
                ("sample_mode", self.sample_mode),
                ("start_tool", self.start_tool),
                ("stop_tool", self.stop_tool),
                ("close_gripper", self.close_gripper),
                ("stow_in", self.stow_in),
                ("stowed", self.stowed),
            ],
            "inspection": [
                ("stowed", self.stowed),
                ("inspect_mode", self.inspect_mode),
                ("stowed", self.stowed),
            ],
        }

        if sequence_name not in sequences:
            print(f"Unknown sequence: {sequence_name}")
            print(f"Available sequences: {list(sequences.keys())}")
            return

        print(f"Playing sequence: {sequence_name}")
        for step_name, step_func in sequences[sequence_name]:
            if self.emergency_stop_active:
                print("Emergency stop active - aborting sequence")
                break
            print(f"  Step: {step_name}")
            step_func()
            time.sleep(1)
        print("Sequence completed")

    def get_arm_status(self) -> Dict:
        return {
            "connected": self.is_connected,
            "emergency_stop_active": self.emergency_stop_active,
            "monitoring": self.monitoring_active,
            "current_positions": self.current_positions,
            "selected_joint": self.selected_joint,
            "movement_speed": self.movement_speed,
            "log_entries": len(self.data_log),
        }

    def show_menu(self):
        print("\n=== 5-DOF ROVER ARM CONTROL MENU ===")
        print("Positions: stowed() deploy() sample_mode() stow_in() inspect_mode()")
        print("Gripper:   open_gripper() close_gripper()")
        print("Tool:      start_tool() stop_tool()")
        print("Joints:    select_joint(n) adjust_joint('+'/'-')")
        print("Safety:    emergency_stop() clear_emergency_stop() toggle_torque()")
        print("System:    monitor_systems() calibrate_arm() get_status()")
        print("Sequences: sequence_playback('sample_collection'|'inspection')")
        print("Data:      save_positions() load_positions() get_log() export_log()")
        print("=====================================")


def main():
    print("5-DOF Space Rover Arm Control System")
    print("=====================================")

    ports_to_try = ['/dev/ttyUSB0', '/dev/ttyUSB1', '/dev/ttyACM0', 'COM3', 'COM4', 'COM5']

    arm = None
    for port in ports_to_try:
        print(f"Trying {port}...")
        candidate = RoverArm(port)
        if candidate.connect():
            arm = candidate
            break

    if not arm:
        print("\nCould not connect to rover arm!")
        print("Check:")
        print("1. Microcontroller is connected via USB")
        print("2. Firmware is uploaded and running")
        print("3. Correct port name")
        print("4. User permissions (try: sudo usermod -a -G dialout $USER)")
        return

    try:
        arm.show_menu()
        actions = {
            '1': arm.stowed, '2': arm.deploy, '3': arm.sample_mode,
            '4': arm.stow_in, '5': arm.inspect_mode, '6': arm.open_gripper,
            '7': arm.close_gripper, '8': arm.start_tool, '9': arm.stop_tool,
            '12': arm.monitor_systems, '13': arm.calibrate_arm,
            '18': arm.get_status, '19': arm.show_menu,
        }
        while True:
            print("\n0:Exit 1:Stowed 2:Deploy 3:Sample 4:StowIn 5:Inspect "
                  "6:OpenGrip 7:CloseGrip 8:StartTool 9:StopTool "
                  "12:Monitor 13:Calibrate 18:Status 19:Menu E:EmergencyStop")
            choice = input("Choice: ").strip()
            if choice == '0':
                break
            elif choice.lower() == 'e':
                arm.emergency_stop()
            elif choice in actions:
                actions[choice]()
            else:
                print("Invalid choice.")
    except KeyboardInterrupt:
        print("\nExiting...")
    finally:
        arm.cleanup()


if __name__ == "__main__":
    main()
```

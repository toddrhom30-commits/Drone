#!/usr/bin/env python3
"""
PX4 Simulation Test - GPS Loss & Recovery Scenario
Tests drone telemetry during GPS jamming and recovery
"""

import json
import sys
from pathlib import Path
from dataclasses import dataclass
from typing import List, Dict, Any
from enum import Enum


class GPSStatus(Enum):
    """GPS status enumeration"""
    FIX_3D = "FIX_3D"
    LOST_SIGNAL = "LOST_SIGNAL"


@dataclass
class IMUData:
    """IMU sensor readings"""
    accel_x: float
    accel_y: float
    accel_z: float
    gyro_roll: float
    gyro_pitch: float
    gyro_yaw: float


@dataclass
class GPSData:
    """GPS sensor readings"""
    status: str
    latitude: float
    longitude: float
    hdop: float


@dataclass
class EstimatedState:
    """Estimated drone state"""
    pos_x: float
    pos_y: float
    pos_z: float
    vel_x: float
    nav_mode: str


@dataclass
class TelemetryFrame:
    """Single telemetry frame"""
    timestamp: float
    step: int
    imu: IMUData
    gps: GPSData
    state: EstimatedState
    comment: str = ""


class DroneTest:
    """Test suite for drone simulation"""
    
    def __init__(self, telemetry_file: str):
        self.telemetry_file = telemetry_file
        self.frames: List[TelemetryFrame] = []
        self.gps_loss_detected = False
        self.recovery_detected = False
        
    def load_telemetry(self) -> bool:
        """Load telemetry data from JSON file"""
        try:
            with open(self.telemetry_file, 'r') as f:
                data = json.load(f)
            
            for frame_data in data:
                frame = self._parse_frame(frame_data)
                self.frames.append(frame)
            
            print(f"✓ Loaded {len(self.frames)} telemetry frames")
            return True
        except FileNotFoundError:
            print(f"✗ File not found: {self.telemetry_file}")
            return False
        except json.JSONDecodeError:
            print(f"✗ Invalid JSON in {self.telemetry_file}")
            return False
    
    def _parse_frame(self, data: Dict[str, Any]) -> TelemetryFrame:
        """Parse a single telemetry frame"""
        imu_data = data['sensors']['imu']
        gps_data = data['sensors']['gps']
        state_data = data['estimated_state']
        
        imu = IMUData(
            accel_x=imu_data['accel_x_mps2'],
            accel_y=imu_data['accel_y_mps2'],
            accel_z=imu_data['accel_z_mps2'],
            gyro_roll=imu_data['gyro_roll_dps'],
            gyro_pitch=imu_data['gyro_pitch_dps'],
            gyro_yaw=imu_data['gyro_yaw_dps']
        )
        
        gps = GPSData(
            status=gps_data['status'],
            latitude=gps_data.get('latitude'),
            longitude=gps_data.get('longitude'),
            hdop=gps_data['hdop']
        )
        
        state = EstimatedState(
            pos_x=state_data['pos_x_m'],
            pos_y=state_data['pos_y_m'],
            pos_z=state_data['pos_z_m'],
            vel_x=state_data['vel_x_mps'],
            nav_mode=state_data['navigation_mode']
        )
        
        return TelemetryFrame(
            timestamp=data['timestamp'],
            step=data['step'],
            imu=imu,
            gps=gps,
            state=state,
            comment=data.get('comment', '')
        )
    
    def test_gps_signal_loss(self) -> bool:
        """Test GPS signal loss detection"""
        print("\n[TEST] GPS Signal Loss Detection")
        
        for i, frame in enumerate(self.frames):
            if frame.gps.status == GPSStatus.LOST_SIGNAL.value:
                print(f"✓ GPS loss detected at step {frame.step}")
                print(f"  HDOP: {frame.gps.hdop} (invalid)")
                self.gps_loss_detected = True
                return True
        
        print("✗ No GPS loss detected")
        return False
    
    def test_imu_stability_during_loss(self) -> bool:
        """Test IMU readings during GPS loss"""
        print("\n[TEST] IMU Stability During GPS Loss")
        
        loss_start = None
        for frame in self.frames:
            if frame.gps.status == GPSStatus.LOST_SIGNAL.value:
                if loss_start is None:
                    loss_start = frame
        
        if not loss_start:
            print("✗ No GPS loss period found")
            return False
        
        accel_magnitude = (
            loss_start.imu.accel_x**2 + 
            loss_start.imu.accel_y**2 + 
            loss_start.imu.accel_z**2
        ) ** 0.5
        
        print(f"✓ Acceleration magnitude during loss: {accel_magnitude:.3f} m/s²")
        
        # Check for reasonable values (not NaN/Inf)
        if accel_magnitude < 100:  # Sanity check
            print("✓ IMU values within reasonable range")
            return True
        else:
            print("✗ IMU values out of range")
            return False
    
    def test_position_continuity(self) -> bool:
        """Test position estimation continuity"""
        print("\n[TEST] Position Continuity")
        
        max_pos_delta = 0
        for i in range(1, len(self.frames)):
            prev = self.frames[i-1]
            curr = self.frames[i]
            
            pos_delta = (
                (curr.state.pos_x - prev.state.pos_x)**2 +
                (curr.state.pos_y - prev.state.pos_y)**2 +
                (curr.state.pos_z - prev.state.pos_z)**2
            ) ** 0.5
            
            max_pos_delta = max(max_pos_delta, pos_delta)
        
        print(f"✓ Maximum position delta: {max_pos_delta:.3f} meters")
        
        if max_pos_delta < 5.0:  # Reasonable for 100ms steps
            print("✓ Position changes are continuous")
            return True
        else:
            print("⚠ Position changes may indicate jumps or glitches")
            return False
    
    def test_navigation_mode_transition(self) -> bool:
        """Test navigation mode transitions"""
        print("\n[TEST] Navigation Mode Transitions")
        
        mode_transitions = []
        for i in range(1, len(self.frames)):
            prev_mode = self.frames[i-1].state.nav_mode
            curr_mode = self.frames[i].state.nav_mode
            
            if prev_mode != curr_mode:
                mode_transitions.append({
                    'from': prev_mode,
                    'to': curr_mode,
                    'step': self.frames[i].step,
                    'timestamp': self.frames[i].timestamp
                })
        
        if mode_transitions:
            print(f"✓ {len(mode_transitions)} mode transition(s) detected:")
            for trans in mode_transitions:
                print(f"  Step {trans['step']}: {trans['from']} → {trans['to']}")
            return True
        else:
            print("✗ No navigation mode transitions detected")
            return False
    
    def test_velocity_during_loss(self) -> bool:
        """Test velocity estimation during GPS loss"""
        print("\n[TEST] Velocity During GPS Loss")
        
        for frame in self.frames:
            if frame.gps.status == GPSStatus.LOST_SIGNAL.value:
                print(f"✓ Velocity during GPS loss: {frame.state.vel_x:.3f} m/s")
                
                if frame.state.vel_x >= 0:
                    print("✓ Velocity is valid (non-negative)")
                    return True
                else:
                    print("✗ Velocity is invalid (negative)")
                    return False
        
        print("✗ No GPS loss period to test")
        return False
    
    def print_telemetry_summary(self):
        """Print summary of telemetry data"""
        print("\n[TELEMETRY SUMMARY]")
        print(f"Total frames: {len(self.frames)}")
        
        if self.frames:
            first = self.frames[0]
            last = self.frames[-1]
            
            print(f"Time span: {first.timestamp} - {last.timestamp}")
            print(f"Duration: {last.timestamp - first.timestamp:.3f} seconds")
            print(f"\nFirst frame:")
            print(f"  Position: ({first.state.pos_x:.2f}, {first.state.pos_y:.2f}, {first.state.pos_z:.2f}) m")
            print(f"  GPS Status: {first.gps.status}")
            print(f"  Mode: {first.state.nav_mode}")
            
            print(f"\nLast frame:")
            print(f"  Position: ({last.state.pos_x:.2f}, {last.state.pos_y:.2f}, {last.state.pos_z:.2f}) m")
            print(f"  GPS Status: {last.gps.status}")
            print(f"  Mode: {last.state.nav_mode}")
    
    def run_all_tests(self) -> int:
        """Run all tests and return exit code"""
        print("=" * 60)
        print("PX4 DRONE SIMULATION TEST SUITE")
        print("=" * 60)
        
        if not self.load_telemetry():
            return 1
        
        self.print_telemetry_summary()
        
        tests = [
            ("GPS Signal Loss", self.test_gps_signal_loss),
            ("IMU Stability", self.test_imu_stability_during_loss),
            ("Position Continuity", self.test_position_continuity),
            ("Navigation Mode", self.test_navigation_mode_transition),
            ("Velocity During Loss", self.test_velocity_during_loss),
        ]
        
        passed = 0
        failed = 0
        
        for test_name, test_func in tests:
            try:
                if test_func():
                    passed += 1
                else:
                    failed += 1
            except Exception as e:
                print(f"✗ {test_name} - Exception: {e}")
                failed += 1
        
        print("\n" + "=" * 60)
        print(f"RESULTS: {passed} passed, {failed} failed")
        print("=" * 60)
        
        return 0 if failed == 0 else 1


def main():
    """Main entry point"""
    telemetry_file = "telemetry.json"  # Default filename
    
    if len(sys.argv) > 1:
        telemetry_file = sys.argv[1]
    
    test = DroneTest(telemetry_file)
    exit_code = test.run_all_tests()
    
    sys.exit(exit_code)


if __name__ == "__main__":
    main()

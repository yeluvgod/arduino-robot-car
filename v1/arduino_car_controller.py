"""
Arduino Autonomous Car Controller
Author: Solomon L. Temple
Python-based control system for Arduino Uno R3 robotic car
"""

import time
import csv
from datetime import datetime
from pyfirmata import Arduino, util
import sys


class ArduinoCarController:
    """
    Main controller class for Arduino-based autonomous car.
    Handles motor control, sensor input, and autonomous navigation modes.
    """
    
    def __init__(self, port='/dev/ttyACM0', baudrate=57600):
        """
        Initialize the Arduino car controller.
        
        Args:
            port (str): Serial port for Arduino connection (COM3, /dev/ttyACM0, etc.)
            baudrate (int): Serial communication speed
        """
        print(f"Connecting to Arduino on {port}...")
        try:
            self.board = Arduino(port)
            time.sleep(2)  # Wait for Arduino to initialize
            print("✓ Arduino connected successfully")
        except Exception as e:
            print(f"✗ Failed to connect to Arduino: {e}")
            sys.exit(1)
        
        # Initialize sensor data iterator for continuous reading
        self.it = util.Iterator(self.board)
        self.it.start()
        
        # Pin configuration (adjust based on your actual wiring)
        self.MOTOR_LEFT_FORWARD = 3   # PWM pin
        self.MOTOR_LEFT_BACKWARD = 5  # PWM pin
        self.MOTOR_RIGHT_FORWARD = 6  # PWM pin
        self.MOTOR_RIGHT_BACKWARD = 9 # PWM pin
        
        self.ULTRASONIC_TRIG = 7
        self.ULTRASONIC_ECHO = 8
        
        self.IR_SENSOR_LEFT = 0    # Analog A0
        self.IR_SENSOR_CENTER = 1  # Analog A1
        self.IR_SENSOR_RIGHT = 2   # Analog A2
        
        # Setup pins
        self._setup_pins()
        
        # Control parameters
        self.base_speed = 0.6  # Base motor speed (0.0-1.0)
        self.safe_distance = 20  # Obstacle avoidance threshold (cm)
        
        # Data logging
        self.sensor_data = []
        
        print("✓ Car controller initialized")
    
    def _setup_pins(self):
        """Configure Arduino pins for motors and sensors."""
        # Motor pins as PWM outputs
        self.board.digital[self.MOTOR_LEFT_FORWARD].mode = 3  # PWM mode
        self.board.digital[self.MOTOR_LEFT_BACKWARD].mode = 3
        self.board.digital[self.MOTOR_RIGHT_FORWARD].mode = 3
        self.board.digital[self.MOTOR_RIGHT_BACKWARD].mode = 3
        
        # Ultrasonic sensor pins
        self.board.digital[self.ULTRASONIC_TRIG].mode = 1  # OUTPUT
        self.board.digital[self.ULTRASONIC_ECHO].mode = 0  # INPUT
        
        # IR sensor pins (analog)
        self.board.analog[self.IR_SENSOR_LEFT].enable_reporting()
        self.board.analog[self.IR_SENSOR_CENTER].enable_reporting()
        self.board.analog[self.IR_SENSOR_RIGHT].enable_reporting()
        
        print("✓ Pins configured")
    
    # ========== MOTOR CONTROL METHODS ==========
    
    def set_motor_speed(self, left_speed, right_speed):
        """
        Set individual motor speeds with direction control.
        
        Args:
            left_speed (float): Left motor speed (-1.0 to 1.0)
            right_speed (float): Right motor speed (-1.0 to 1.0)
        """
        # Left motor
        if left_speed >= 0:
            self.board.digital[self.MOTOR_LEFT_FORWARD].write(abs(left_speed))
            self.board.digital[self.MOTOR_LEFT_BACKWARD].write(0)
        else:
            self.board.digital[self.MOTOR_LEFT_FORWARD].write(0)
            self.board.digital[self.MOTOR_LEFT_BACKWARD].write(abs(left_speed))
        
        # Right motor
        if right_speed >= 0:
            self.board.digital[self.MOTOR_RIGHT_FORWARD].write(abs(right_speed))
            self.board.digital[self.MOTOR_RIGHT_BACKWARD].write(0)
        else:
            self.board.digital[self.MOTOR_RIGHT_FORWARD].write(0)
            self.board.digital[self.MOTOR_RIGHT_BACKWARD].write(abs(right_speed))
    
    def move_forward(self, speed=None):
        """Move car forward at specified speed."""
        if speed is None:
            speed = self.base_speed
        self.set_motor_speed(speed, speed)
        print(f"→ Moving forward (speed: {speed:.2f})")
    
    def move_backward(self, speed=None):
        """Move car backward at specified speed."""
        if speed is None:
            speed = self.base_speed
        self.set_motor_speed(-speed, -speed)
        print(f"← Moving backward (speed: {speed:.2f})")
    
    def turn_left(self, speed=None):
        """Turn car left (rotate in place)."""
        if speed is None:
            speed = self.base_speed
        self.set_motor_speed(-speed, speed)
        print(f"↺ Turning left (speed: {speed:.2f})")
    
    def turn_right(self, speed=None):
        """Turn car right (rotate in place)."""
        if speed is None:
            speed = self.base_speed
        self.set_motor_speed(speed, -speed)
        print(f"↻ Turning right (speed: {speed:.2f})")
    
    def stop(self):
        """Stop all motors."""
        self.set_motor_speed(0, 0)
        print("■ Stopped")
    
    # ========== SENSOR READING METHODS ==========
    
    def get_distance(self):
        """
        Read distance from ultrasonic sensor using pulse timing.
        
        Returns:
            float: Distance in centimeters (or None if reading failed)
        """
        try:
            # Send trigger pulse
            self.board.digital[self.ULTRASONIC_TRIG].write(0)
            time.sleep(0.000002)
            self.board.digital[self.ULTRASONIC_TRIG].write(1)
            time.sleep(0.00001)
            self.board.digital[self.ULTRASONIC_TRIG].write(0)
            
            # Measure echo pulse duration
            pulse_start = time.time()
            timeout = pulse_start + 0.1  # 100ms timeout
            
            while self.board.digital[self.ULTRASONIC_ECHO].read() == 0:
                pulse_start = time.time()
                if time.time() > timeout:
                    return None
            
            while self.board.digital[self.ULTRASONIC_ECHO].read() == 1:
                pulse_end = time.time()
                if time.time() > timeout:
                    return None
            
            # Calculate distance (speed of sound = 343 m/s)
            pulse_duration = pulse_end - pulse_start
            distance = (pulse_duration * 34300) / 2  # Convert to cm
            
            return distance if 2 <= distance <= 400 else None
            
        except Exception as e:
            print(f"✗ Error reading distance: {e}")
            return None
    
    def read_line_sensors(self):
        """
        Read values from three IR line sensors.
        
        Returns:
            tuple: (left, center, right) sensor values (0.0-1.0)
        """
        left = self.board.analog[self.IR_SENSOR_LEFT].read()
        center = self.board.analog[self.IR_SENSOR_CENTER].read()
        right = self.board.analog[self.IR_SENSOR_RIGHT].read()
        
        # Handle None values (sensor not ready)
        left = left if left is not None else 0.0
        center = center if center is not None else 0.0
        right = right if right is not None else 0.0
        
        return (left, center, right)
    
    # ========== AUTONOMOUS NAVIGATION MODES ==========
    
    def obstacle_avoidance_mode(self, duration=30):
        """
        Autonomous obstacle avoidance mode.
        Car moves forward and avoids obstacles using ultrasonic sensor.
        
        Args:
            duration (int): Run duration in seconds
        """
        print(f"\n=== OBSTACLE AVOIDANCE MODE ({duration}s) ===")
        start_time = time.time()
        running = True
        
        try:
            while running and (time.time() - start_time) < duration:
                distance = self.get_distance()
                
                if distance is None:
                    time.sleep(0.1)
                    continue
                
                print(f"Distance: {distance:.1f} cm", end="\r")
                
                if distance > self.safe_distance:
                    # Path is clear - move forward
                    self.move_forward()
                    action = "forward"
                else:
                    # Obstacle detected - execute avoidance maneuver
                    print(f"\n⚠ Obstacle at {distance:.1f} cm - Avoiding!")
                    self.stop()
                    time.sleep(0.5)
                    
                    self.move_backward()
                    time.sleep(1.0)
                    
                    self.turn_right()
                    time.sleep(1.5)
                    
                    action = "avoid"
                
                # Log data
                self.sensor_data.append({
                    'timestamp': time.time() - start_time,
                    'distance': distance,
                    'action': action
                })
                
                time.sleep(0.01)  # 10ms cycle time
                
        except KeyboardInterrupt:
            print("\n⚠ Mode interrupted by user")
        finally:
            self.stop()
            print("\n✓ Obstacle avoidance mode completed")
    
    def line_following_mode(self, duration=30):
        """
        Autonomous line following mode using PD control.
        Car follows a dark line on light surface using IR sensors.
        
        Args:
            duration (int): Run duration in seconds
        """
        print(f"\n=== LINE FOLLOWING MODE ({duration}s) ===")
        
        # PID/PD control parameters
        kp = 1.0  # Proportional gain
        kd = 0.5  # Derivative gain
        last_error = 0
        
        start_time = time.time()
        running = True
        
        try:
            while running and (time.time() - start_time) < duration:
                left, center, right = self.read_line_sensors()
                
                # Calculate position error
                # -1 = line on left, 0 = centered, 1 = line on right
                if center > 0.5:
                    error = 0  # Line centered
                elif left > 0.5:
                    error = -1  # Line on left
                elif right > 0.5:
                    error = 1  # Line on right
                else:
                    error = last_error  # Line lost - maintain last direction
                
                # PD control calculation
                correction = kp * error + kd * (error - last_error)
                last_error = error
                
                # Apply correction to motor speeds
                left_speed = self.base_speed - correction
                right_speed = self.base_speed + correction
                
                # Clamp speeds to valid range
                left_speed = max(-1.0, min(1.0, left_speed))
                right_speed = max(-1.0, min(1.0, right_speed))
                
                self.set_motor_speed(left_speed, right_speed)
                
                print(f"L:{left:.2f} C:{center:.2f} R:{right:.2f} | Error:{error:+.2f} | Correction:{correction:+.2f}", end="\r")
                
                # Log data
                self.sensor_data.append({
                    'timestamp': time.time() - start_time,
                    'left_sensor': left,
                    'center_sensor': center,
                    'right_sensor': right,
                    'error': error,
                    'correction': correction
                })
                
                time.sleep(0.01)  # 10ms cycle time
                
        except KeyboardInterrupt:
            print("\n⚠ Mode interrupted by user")
        finally:
            self.stop()
            print("\n✓ Line following mode completed")
    
    def manual_control_mode(self):
        """
        Manual control mode with keyboard input.
        W/S = forward/backward, A/D = left/right, Space = stop, Q = quit
        """
        print("\n=== MANUAL CONTROL MODE ===")
        print("Controls: W=Forward, S=Backward, A=Left, D=Right, Space=Stop, Q=Quit")
        print("Note: This requires a terminal that supports real-time key input")
        
        try:
            import readchar
            
            while True:
                key = readchar.readchar().lower()
                
                if key == 'w':
                    self.move_forward()
                elif key == 's':
                    self.move_backward()
                elif key == 'a':
                    self.turn_left()
                elif key == 'd':
                    self.turn_right()
                elif key == ' ':
                    self.stop()
                elif key == 'q':
                    break
                    
        except ImportError:
            print("✗ Manual control requires 'readchar' package: pip install readchar")
        except KeyboardInterrupt:
            print("\n⚠ Manual control interrupted")
        finally:
            self.stop()
            print("✓ Manual control mode ended")
    
    # ========== DATA LOGGING ==========
    
    def save_sensor_data(self, filename=None):
        """
        Save collected sensor data to CSV file.
        
        Args:
            filename (str): Output filename (auto-generated if None)
        """
        if not self.sensor_data:
            print("⚠ No sensor data to save")
            return
        
        if filename is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"sensor_data_{timestamp}.csv"
        
        try:
            keys = self.sensor_data[0].keys()
            with open(filename, 'w', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=keys)
                writer.writeheader()
                writer.writerows(self.sensor_data)
            
            print(f"✓ Sensor data saved to {filename} ({len(self.sensor_data)} records)")
        except Exception as e:
            print(f"✗ Failed to save data: {e}")
    
    def clear_sensor_data(self):
        """Clear the sensor data buffer."""
        self.sensor_data = []
        print("✓ Sensor data cleared")
    
    # ========== CLEANUP ==========
    
    def close(self):
        """Clean up resources and close Arduino connection."""
        print("\nCleaning up...")
        self.stop()
        time.sleep(0.5)
        self.board.exit()
        print("✓ Arduino connection closed")


# ========== MAIN PROGRAM ==========

def main():
    """Main program entry point."""
    print("=" * 60)
    print("  ARDUINO AUTONOMOUS CAR CONTROLLER")
    print("  Author: Solomon L. Temple")
    print("=" * 60)
    
    # Adjust port for your system:
    # Windows: 'COM3', 'COM4', etc.
    # Linux: '/dev/ttyACM0', '/dev/ttyUSB0'
    # macOS: '/dev/cu.usbmodem14101' or similar
    PORT = '/dev/ttyACM0'  # ← CHANGE THIS TO YOUR PORT
    
    try:
        # Initialize controller
        car = ArduinoCarController(port=PORT)
        
        # Main menu
        while True:
            print("\n" + "=" * 60)
            print("SELECT MODE:")
            print("  1. Obstacle Avoidance")
            print("  2. Line Following")
            print("  3. Manual Control")
            print("  4. Test Motors")
            print("  5. Test Sensors")
            print("  6. Save Data")
            print("  7. Exit")
            print("=" * 60)
            
            choice = input("Enter choice (1-7): ").strip()
            
            if choice == '1':
                duration = int(input("Duration (seconds, default 30): ") or 30)
                car.obstacle_avoidance_mode(duration)
                
            elif choice == '2':
                duration = int(input("Duration (seconds, default 30): ") or 30)
                car.line_following_mode(duration)
                
            elif choice == '3':
                car.manual_control_mode()
                
            elif choice == '4':
                print("\n=== MOTOR TEST ===")
                print("Testing forward...")
                car.move_forward(0.5)
                time.sleep(2)
                print("Testing backward...")
                car.move_backward(0.5)
                time.sleep(2)
                print("Testing left turn...")
                car.turn_left(0.5)
                time.sleep(2)
                print("Testing right turn...")
                car.turn_right(0.5)
                time.sleep(2)
                car.stop()
                print("✓ Motor test complete")
                
            elif choice == '5':
                print("\n=== SENSOR TEST ===")
                print("Reading sensors for 10 seconds (Ctrl+C to stop)...")
                try:
                    for i in range(100):
                        distance = car.get_distance()
                        left, center, right = car.read_line_sensors()
                        print(f"Distance: {distance:.1f} cm | IR: L={left:.2f} C={center:.2f} R={right:.2f}", end="\r")
                        time.sleep(0.1)
                    print("\n✓ Sensor test complete")
                except KeyboardInterrupt:
                    print("\n✓ Sensor test stopped")
                    
            elif choice == '6':
                filename = input("Filename (press Enter for auto): ").strip()
                car.save_sensor_data(filename if filename else None)
                
            elif choice == '7':
                break
                
            else:
                print("✗ Invalid choice")
        
    except Exception as e:
        print(f"\n✗ Error: {e}")
        import traceback
        traceback.print_exc()
        
    finally:
        try:
            car.close()
        except:
            pass
        print("\n✓ Program terminated")


if __name__ == "__main__":
    main()

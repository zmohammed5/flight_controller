#!/usr/bin/env python3
"""
PID Tuner GUI for Flight Controller
Author: Zeke Mohammed
Date: March 2024

Real-time PID tuning interface with live plotting and parameter adjustment.
Connects to flight controller via UART and allows interactive gain tuning.
"""

import sys
import argparse
import serial
import struct
import time
import numpy as np
from collections import deque
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.animation import FuncAnimation
import tkinter as tk
from tkinter import ttk, messagebox

# Constants
TELEMETRY_RATE_HZ = 100
MAX_PLOT_POINTS = 500  # 5 seconds of data at 100Hz
UART_TIMEOUT = 1.0

class FlightControllerInterface:
    """
    Serial communication with flight controller
    """
    def __init__(self, port, baudrate=115200):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.connected = False

    def connect(self):
        """Connect to flight controller"""
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=UART_TIMEOUT)
            time.sleep(0.5)  # Wait for connection to stabilize
            self.connected = True
            return True
        except serial.SerialException as e:
            print(f"Error connecting to {self.port}: {e}")
            return False

    def disconnect(self):
        """Disconnect from flight controller"""
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.connected = False

    def send_command(self, cmd, data=None):
        """
        Send command to flight controller

        Protocol: [HEADER][CMD][LEN][DATA][CHECKSUM]
        HEADER: 0xAA 0x55
        CMD: 1 byte command code
        LEN: 1 byte data length
        DATA: variable length
        CHECKSUM: XOR of all bytes
        """
        if not self.connected:
            return False

        packet = bytearray([0xAA, 0x55, cmd])

        if data:
            packet.append(len(data))
            packet.extend(data)
        else:
            packet.append(0)

        # Calculate checksum (XOR)
        checksum = 0
        for byte in packet:
            checksum ^= byte
        packet.append(checksum)

        try:
            self.ser.write(packet)
            self.ser.flush()
            return True
        except serial.SerialException:
            return False

    def set_pid_gains(self, axis, p, i, d):
        """
        Set PID gains for specified axis

        axis: 0=roll_rate, 1=pitch_rate, 2=yaw_rate, 3=roll_angle, 4=pitch_angle
        p, i, d: float PID gains
        """
        CMD_SET_PID = 0x10
        data = bytearray([axis])
        data.extend(struct.pack('<fff', p, i, d))
        return self.send_command(CMD_SET_PID, data)

    def read_telemetry(self):
        """
        Read telemetry packet from flight controller

        CSV format: time,roll,pitch,yaw,gyro_x,gyro_y,gyro_z,m1,m2,m3,m4,vbat,armed
        """
        if not self.connected:
            return None

        try:
            line = self.ser.readline().decode('utf-8', errors='ignore').strip()
            if not line:
                return None

            parts = line.split(',')
            if len(parts) != 13:
                return None  # Invalid packet

            return {
                'time_ms': int(parts[0]),
                'roll': float(parts[1]),
                'pitch': float(parts[2]),
                'yaw': float(parts[3]),
                'gyro_x': float(parts[4]),
                'gyro_y': float(parts[5]),
                'gyro_z': float(parts[6]),
                'motor1': float(parts[7]),
                'motor2': float(parts[8]),
                'motor3': float(parts[9]),
                'motor4': float(parts[10]),
                'vbat': float(parts[11]),
                'armed': int(parts[12]) == 1
            }
        except (ValueError, IndexError, UnicodeDecodeError):
            return None

class PIDTunerGUI:
    """
    Main GUI for PID tuning
    """
    def __init__(self, master, fc_interface):
        self.master = master
        self.fc = fc_interface
        master.title("Flight Controller PID Tuner")
        master.geometry("1400x900")
        master.protocol("WM_DELETE_WINDOW", self.on_closing)

        # Data buffers (ring buffers for efficient plotting)
        self.time_data = deque(maxlen=MAX_PLOT_POINTS)
        self.roll_data = deque(maxlen=MAX_PLOT_POINTS)
        self.pitch_data = deque(maxlen=MAX_PLOT_POINTS)
        self.yaw_data = deque(maxlen=MAX_PLOT_POINTS)
        self.gyro_x_data = deque(maxlen=MAX_PLOT_POINTS)
        self.gyro_y_data = deque(maxlen=MAX_PLOT_POINTS)
        self.gyro_z_data = deque(maxlen=MAX_PLOT_POINTS)
        self.motor_data = [deque(maxlen=MAX_PLOT_POINTS) for _ in range(4)]

        # Start time reference
        self.start_time = time.time()

        # Create UI
        self.create_widgets()

        # Start data collection
        self.running = True
        self.update_telemetry()

    def create_widgets(self):
        """Create all GUI widgets"""

        # ====================================================================
        # Top Frame: Connection Status and Controls
        # ====================================================================
        top_frame = ttk.Frame(self.master, padding="10")
        top_frame.grid(row=0, column=0, columnspan=2, sticky=(tk.W, tk.E))

        # Connection status
        status_text = "Connected" if self.fc.connected else "Disconnected"
        status_color = "green" if self.fc.connected else "red"
        self.status_label = ttk.Label(top_frame, text=f"Status: {status_text}",
                                      foreground=status_color, font=("Arial", 12, "bold"))
        self.status_label.grid(row=0, column=0, padx=5)

        # Armed indicator
        self.armed_label = ttk.Label(top_frame, text="DISARMED",
                                     foreground="gray", font=("Arial", 12, "bold"))
        self.armed_label.grid(row=0, column=1, padx=20)

        # Battery voltage
        self.vbat_label = ttk.Label(top_frame, text="Battery: --.--V", font=("Arial", 10))
        self.vbat_label.grid(row=0, column=2, padx=5)

        # ====================================================================
        # Left Frame: PID Gain Sliders
        # ====================================================================
        left_frame = ttk.LabelFrame(self.master, text="PID Gains", padding="10")
        left_frame.grid(row=1, column=0, sticky=(tk.N, tk.S, tk.W, tk.E), padx=10, pady=10)

        # Roll Rate PID
        self.create_pid_sliders(left_frame, "Roll Rate", 0,
                                p_init=1.2, i_init=0.8, d_init=0.03)

        # Pitch Rate PID
        self.create_pid_sliders(left_frame, "Pitch Rate", 1,
                                p_init=1.2, i_init=0.8, d_init=0.03)

        # Yaw Rate PID
        self.create_pid_sliders(left_frame, "Yaw Rate", 2,
                                p_init=1.5, i_init=0.5, d_init=0.0)

        # Roll Angle PID
        self.create_pid_sliders(left_frame, "Roll Angle", 3,
                                p_init=4.5, i_init=0.0, d_init=0.0)

        # Pitch Angle PID
        self.create_pid_sliders(left_frame, "Pitch Angle", 4,
                                p_init=4.5, i_init=0.0, d_init=0.0)

        # Save button
        save_btn = ttk.Button(left_frame, text="Save Gains to Flash", command=self.save_gains)
        save_btn.grid(row=20, column=0, columnspan=3, pady=10)

        # ====================================================================
        # Right Frame: Live Plots
        # ====================================================================
        right_frame = ttk.Frame(self.master)
        right_frame.grid(row=1, column=1, sticky=(tk.N, tk.S, tk.W, tk.E), padx=10, pady=10)

        # Create matplotlib figure with subplots
        self.fig, self.axes = plt.subplots(3, 1, figsize=(10, 8))
        self.fig.tight_layout(pad=3.0)

        # Attitude plot (roll, pitch, yaw)
        self.axes[0].set_title("Attitude (degrees)")
        self.axes[0].set_ylabel("Angle (°)")
        self.axes[0].grid(True, alpha=0.3)
        self.axes[0].set_ylim(-180, 180)
        self.line_roll, = self.axes[0].plot([], [], 'r-', label='Roll', linewidth=2)
        self.line_pitch, = self.axes[0].plot([], [], 'g-', label='Pitch', linewidth=2)
        self.line_yaw, = self.axes[0].plot([], [], 'b-', label='Yaw', linewidth=2)
        self.axes[0].legend(loc='upper right')

        # Angular Rate plot
        self.axes[1].set_title("Angular Rates (°/s)")
        self.axes[1].set_ylabel("Rate (°/s)")
        self.axes[1].grid(True, alpha=0.3)
        self.axes[1].set_ylim(-500, 500)
        self.line_gyro_x, = self.axes[1].plot([], [], 'r-', label='Roll Rate', linewidth=2)
        self.line_gyro_y, = self.axes[1].plot([], [], 'g-', label='Pitch Rate', linewidth=2)
        self.line_gyro_z, = self.axes[1].plot([], [], 'b-', label='Yaw Rate', linewidth=2)
        self.axes[1].legend(loc='upper right')

        # Motor Commands plot
        self.axes[2].set_title("Motor Commands (PWM µs)")
        self.axes[2].set_xlabel("Time (s)")
        self.axes[2].set_ylabel("PWM (µs)")
        self.axes[2].grid(True, alpha=0.3)
        self.axes[2].set_ylim(900, 2100)
        self.line_m1, = self.axes[2].plot([], [], 'r-', label='M1', linewidth=1.5)
        self.line_m2, = self.axes[2].plot([], [], 'g-', label='M2', linewidth=1.5)
        self.line_m3, = self.axes[2].plot([], [], 'b-', label='M3', linewidth=1.5)
        self.line_m4, = self.axes[2].plot([], [], 'm-', label='M4', linewidth=1.5)
        self.axes[2].legend(loc='upper right')

        # Embed matplotlib in tkinter
        self.canvas = FigureCanvasTkAgg(self.fig, master=right_frame)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Configure grid weights for resizing
        self.master.columnconfigure(1, weight=1)
        self.master.rowconfigure(1, weight=1)

    def create_pid_sliders(self, parent, label, row_offset, p_init=1.0, i_init=0.5, d_init=0.03):
        """Create PID gain sliders for one controller"""
        base_row = row_offset * 4

        # Label
        ttk.Label(parent, text=label, font=("Arial", 10, "bold")).grid(
            row=base_row, column=0, columnspan=3, sticky=tk.W, pady=(10, 5))

        # P gain
        ttk.Label(parent, text="P:").grid(row=base_row+1, column=0, sticky=tk.W)
        p_var = tk.DoubleVar(value=p_init)
        p_slider = ttk.Scale(parent, from_=0.0, to=10.0, variable=p_var,
                             orient=tk.HORIZONTAL, length=200,
                             command=lambda val: self.on_gain_change(label, 'P', val))
        p_slider.grid(row=base_row+1, column=1)
        p_label = ttk.Label(parent, text=f"{p_init:.2f}")
        p_label.grid(row=base_row+1, column=2)
        setattr(self, f"{label.lower().replace(' ', '_')}_p_var", p_var)
        setattr(self, f"{label.lower().replace(' ', '_')}_p_label", p_label)

        # I gain
        ttk.Label(parent, text="I:").grid(row=base_row+2, column=0, sticky=tk.W)
        i_var = tk.DoubleVar(value=i_init)
        i_slider = ttk.Scale(parent, from_=0.0, to=5.0, variable=i_var,
                             orient=tk.HORIZONTAL, length=200,
                             command=lambda val: self.on_gain_change(label, 'I', val))
        i_slider.grid(row=base_row+2, column=1)
        i_label = ttk.Label(parent, text=f"{i_init:.2f}")
        i_label.grid(row=base_row+2, column=2)
        setattr(self, f"{label.lower().replace(' ', '_')}_i_var", i_var)
        setattr(self, f"{label.lower().replace(' ', '_')}_i_label", i_label)

        # D gain
        ttk.Label(parent, text="D:").grid(row=base_row+3, column=0, sticky=tk.W)
        d_var = tk.DoubleVar(value=d_init)
        d_slider = ttk.Scale(parent, from_=0.0, to=0.2, variable=d_var,
                             orient=tk.HORIZONTAL, length=200,
                             command=lambda val: self.on_gain_change(label, 'D', val))
        d_slider.grid(row=base_row+3, column=1)
        d_label = ttk.Label(parent, text=f"{d_init:.3f}")
        d_label.grid(row=base_row+3, column=2)
        setattr(self, f"{label.lower().replace(' ', '_')}_d_var", d_var)
        setattr(self, f"{label.lower().replace(' ', '_')}_d_label", d_label)

    def on_gain_change(self, controller, term, value):
        """Handle PID gain slider change"""
        # Update label
        label_attr = f"{controller.lower().replace(' ', '_')}_{term.lower()}_label"
        label = getattr(self, label_attr)

        if term == 'D':
            label.config(text=f"{float(value):.3f}")
        else:
            label.config(text=f"{float(value):.2f}")

        # Send to flight controller
        axis_map = {
            "Roll Rate": 0,
            "Pitch Rate": 1,
            "Yaw Rate": 2,
            "Roll Angle": 3,
            "Pitch Angle": 4
        }
        axis = axis_map[controller]

        # Get current P, I, D values
        p = getattr(self, f"{controller.lower().replace(' ', '_')}_p_var").get()
        i = getattr(self, f"{controller.lower().replace(' ', '_')}_i_var").get()
        d = getattr(self, f"{controller.lower().replace(' ', '_')}_d_var").get()

        self.fc.set_pid_gains(axis, p, i, d)

    def save_gains(self):
        """Save all PID gains to flash memory"""
        CMD_SAVE_FLASH = 0x20
        self.fc.send_command(CMD_SAVE_FLASH)
        messagebox.showinfo("Success", "PID gains saved to flash memory!")

    def update_telemetry(self):
        """Read telemetry and update plots (called periodically)"""
        if not self.running:
            return

        # Read telemetry packet
        telem = self.fc.read_telemetry()

        if telem:
            # Update data buffers
            current_time = time.time() - self.start_time
            self.time_data.append(current_time)
            self.roll_data.append(telem['roll'])
            self.pitch_data.append(telem['pitch'])
            self.yaw_data.append(telem['yaw'])
            self.gyro_x_data.append(telem['gyro_x'])
            self.gyro_y_data.append(telem['gyro_y'])
            self.gyro_z_data.append(telem['gyro_z'])
            self.motor_data[0].append(telem['motor1'])
            self.motor_data[1].append(telem['motor2'])
            self.motor_data[2].append(telem['motor3'])
            self.motor_data[3].append(telem['motor4'])

            # Update plots
            times = list(self.time_data)
            self.line_roll.set_data(times, list(self.roll_data))
            self.line_pitch.set_data(times, list(self.pitch_data))
            self.line_yaw.set_data(times, list(self.yaw_data))
            self.line_gyro_x.set_data(times, list(self.gyro_x_data))
            self.line_gyro_y.set_data(times, list(self.gyro_y_data))
            self.line_gyro_z.set_data(times, list(self.gyro_z_data))
            self.line_m1.set_data(times, list(self.motor_data[0]))
            self.line_m2.set_data(times, list(self.motor_data[1]))
            self.line_m3.set_data(times, list(self.motor_data[2]))
            self.line_m4.set_data(times, list(self.motor_data[3]))

            # Auto-scale x-axis
            if len(times) > 0:
                for ax in self.axes:
                    ax.set_xlim(max(0, times[-1] - 5), times[-1] + 0.5)

            self.canvas.draw_idle()

            # Update status labels
            if telem['armed']:
                self.armed_label.config(text="ARMED", foreground="red")
            else:
                self.armed_label.config(text="DISARMED", foreground="gray")

            self.vbat_label.config(text=f"Battery: {telem['vbat']:.2f}V")

        # Schedule next update (10ms = 100Hz)
        self.master.after(10, self.update_telemetry)

    def on_closing(self):
        """Handle window close event"""
        self.running = False
        self.fc.disconnect()
        self.master.destroy()

def main():
    parser = argparse.ArgumentParser(description="Flight Controller PID Tuner")
    parser.add_argument('--port', type=str, required=True,
                        help='Serial port (e.g., /dev/ttyUSB0 or COM3)')
    parser.add_argument('--baud', type=int, default=115200,
                        help='Baud rate (default: 115200)')
    args = parser.parse_args()

    # Connect to flight controller
    print(f"Connecting to flight controller on {args.port}...")
    fc = FlightControllerInterface(args.port, args.baud)

    if not fc.connect():
        print("Failed to connect. Check port and cable.")
        sys.exit(1)

    print("Connected! Starting PID tuner GUI...")

    # Create and run GUI
    root = tk.Tk()
    app = PIDTunerGUI(root, fc)
    root.mainloop()

if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""
ROV Matplotlib Real-time Plotter
Subscribes to various ROV topics and displays real-time telemetry data
"""

import sys
import os

# Force matplotlib to use TkAgg backend for better compatibility
import matplotlib

matplotlib.use("TkAgg")

import rclpy
from rclpy.node import Node
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
from collections import deque
from std_msgs.msg import Float32, Bool, Int32
from sensor_msgs.msg import Imu, Joy
from geometry_msgs.msg import Vector3
import json
import tkinter as tk
import threading

# Import custom message type: prefer batman_msgs::OutPacket (contains depth/temp), fall back to atl_msgs.Depth if available
try:
    from batman_msgs.msg import OutPacket as DepthPacket

    Depth = None
except ImportError:
    try:
        from atl_msgs.msg import Depth

        DepthPacket = None
    except ImportError:
        Depth = None
        DepthPacket = None


class ROVMatplotlibPlotter(Node):
    def __init__(self):
        super().__init__("rov_matplotlib_plotter")

        # Check if display is available
        if "DISPLAY" not in os.environ:
            self.get_logger().warn(
                "No DISPLAY environment variable set. Matplotlib window may not show."
            )
            self.get_logger().warn("If running via SSH, use: ssh -X user@host")
        else:
            self.get_logger().info(f'Using DISPLAY: {os.environ["DISPLAY"]}')

        # Data storage - reduced buffer size for better performance
        # Keep a reasonable buffer and apply a time-based window when plotting
        self.max_points = 2000  # Reduced from 10000
        self.time_data = deque(maxlen=self.max_points)

        # Depth data
        self.depth_data = deque(maxlen=self.max_points)
        # Depth setpoint data
        self.depth_setpoint_data = deque(maxlen=self.max_points)
        self.current_depth_setpoint = 0.0  # Store the latest depth setpoint value

        # IMU data (orientation)
        self.roll_data = deque(maxlen=self.max_points)
        self.pitch_data = deque(maxlen=self.max_points)
        # Desired pitch setpoint
        self.desired_pitch_data = deque(maxlen=self.max_points)
        self.current_desired_pitch = 0.0
        # Debug counters for throttled logging
        self._debug_counter = 0
        self._debug_log_interval = 50  # log every N IMU messages

        # Setpoint data
        self.roll_setpoint_data = deque(maxlen=self.max_points)
        self.current_roll_setpoint = 0.0  # Store the latest setpoint value

        # IMU: process messages immediately as they arrive (no throttling)

        # Time tracking
        self.start_time = self.get_clock().now()
        self.current_time = 0.0

        # Window (seconds) configuration
        # default options for the dropdown (seconds)
        self.window_options = [5, 10, 20, 30, 60, 120]
        # default window (seconds) - set to 5 for live view
        self.window_seconds = 5
        # Config file to persist last choice
        self.config_path = os.path.expanduser("~/.rov_plotter_config.json")
        # Try to load an existing config (may override default window_seconds)
        try:
            self.load_config()
        except Exception:
            # ignore config load failures
            pass

        # Lock to protect data buffers across ROS spinner thread and GUI thread
        self._data_lock = threading.Lock()

        # Create subscribers
        # Subscribe to zeroed depth topic instead of extracting from OutPacket
        self.depth_sub = self.create_subscription(
            Float32, "/depth", self.depth_callback, 10
        )

        self.imu_sub = self.create_subscription(Imu, "/imu", self.imu_callback, 10)

        self.roll_setpoint_sub = self.create_subscription(
            Float32, "/set_roll_angle", self.roll_setpoint_callback, 10
        )

        # Depth setpoint subscriber
        self.depth_setpoint_sub = self.create_subscription(
            Float32, "/set_depth", self.depth_setpoint_callback, 10
        )

        # Desired pitch subscriber
        self.desired_pitch_sub = self.create_subscription(
            Float32, "/desired_pitch", self.desired_pitch_callback, 10
        )
        # Desired yaw / setpoint subscriber (matches sysid and set_yaw topic)
        self.yaw_setpoint_sub = self.create_subscription(
            Float32, "/set_yaw", self.yaw_setpoint_callback, 10
        )

        # Yaw data buffers (measured yaw from IMU and desired yaw setpoint)
        self.yaw_data = deque(maxlen=self.max_points)
        self.desired_yaw_data = deque(maxlen=self.max_points)
        self.current_desired_yaw = 0.0
        # (No IMU processing timer - IMU messages are handled in the subscriber at incoming rate)

        # Setup matplotlib
        self.setup_plots()

        self.get_logger().info("ROV Matplotlib Plotter Started")
        self.get_logger().info("Subscribing to: /depth (zeroed), /imu, /set_roll_angle")
        self.get_logger().info("Also subscribing to: /set_depth (depth setpoint)")
        self.get_logger().info("Also subscribing to: /desired_pitch (pitch setpoint)")
        self.get_logger().info("IMU data plotted at incoming rate (60s history)")
        self.get_logger().info("Displaying: Depth, Roll (with setpoint), Pitch, Yaw")

        self.get_logger().info(f"Initial time window: {self.window_seconds}s")

    def setup_plots(self):
        """Initialize matplotlib plots"""
        plt.style.use("dark_background")
        self.fig = plt.figure(figsize=(4, 4))

        # Create 4 subplots stacked vertically (Depth, Roll, Pitch, Yaw)
        self.ax_depth = self.fig.add_subplot(4, 1, 1)
        self.ax_roll = self.fig.add_subplot(4, 1, 2)
        self.ax_pitch = self.fig.add_subplot(4, 1, 3)
        self.ax_yaw = self.fig.add_subplot(4, 1, 4)

        # Depth plot
        self.ax_depth.set_title("Depth", fontsize=14, fontweight="bold")
        # self.ax_depth.set_xlabel('Time (s)', fontsize=12)
        self.ax_depth.set_ylabel("Depth (m)", fontsize=12)
        self.ax_depth.grid(True, alpha=0.3, linestyle="--")
        (self.line_depth,) = self.ax_depth.plot(
            [], [], "cyan", linewidth=2.5, label="Depth"
        )
        # Depth setpoint line
        (self.line_depth_setpoint,) = self.ax_depth.plot(
            [], [], "yellow", linewidth=2.0, linestyle="--", label="Depth Setpoint"
        )
        # self.ax_depth.legend(fontsize=10)  # Removed legend

        # Roll plot
        self.ax_roll.set_title("Roll", fontsize=14, fontweight="bold")
        # self.ax_roll.set_xlabel('Time (s)', fontsize=12)
        self.ax_roll.set_ylabel("Roll (deg)", fontsize=12)
        self.ax_roll.grid(True, alpha=0.3, linestyle="--")
        (self.line_roll,) = self.ax_roll.plot(
            [], [], "red", linewidth=2.5, label="Roll"
        )
        (self.line_roll_setpoint,) = self.ax_roll.plot(
            [], [], "yellow", linewidth=2.0, linestyle="--", label="Setpoint"
        )
        # self.ax_roll.legend(fontsize=10)  # Removed legend

        # Pitch plot
        self.ax_pitch.set_title("Pitch", fontsize=14, fontweight="bold")
        # self.ax_pitch.set_xlabel('Time (s)', fontsize=12)
        self.ax_pitch.set_ylabel("Pitch (deg)", fontsize=12)
        self.ax_pitch.grid(True, alpha=0.3, linestyle="--")
        (self.line_pitch,) = self.ax_pitch.plot(
            [], [], "lime", linewidth=2.5, label="Pitch"
        )
        # Desired pitch setpoint line
        (self.line_pitch_setpoint,) = self.ax_pitch.plot(
            [], [], "yellow", linewidth=2.0, linestyle="--", label="Desired Pitch"
        )
        # self.ax_pitch.legend(fontsize=10)  # Removed legend

        # Yaw plot (mirrors Pitch & Roll)
        self.ax_yaw.set_title("Yaw", fontsize=14, fontweight="bold")
        self.ax_yaw.set_ylabel("Yaw (deg)", fontsize=12)
        self.ax_yaw.grid(True, alpha=0.3, linestyle="--")
        (self.line_yaw,) = self.ax_yaw.plot(
            [], [], "magenta", linewidth=2.5, label="Yaw"
        )
        (self.line_yaw_setpoint,) = self.ax_yaw.plot(
            [], [], "yellow", linewidth=2.0, linestyle="--", label="Setpoint"
        )
        # self.ax_yaw.legend(fontsize=10)  # Removed legend

        # Adjust layout
        plt.tight_layout()

        # If we are using the TkAgg backend and a DISPLAY is available, add a
        # simple Tkinter OptionMenu to select the time window.
        try:
            backend = matplotlib.get_backend().lower()
            has_display = "DISPLAY" in os.environ
            self.get_logger().info(
                f"Tkinter dropdown check: backend={backend}, has_display={has_display}"
            )

            if backend.startswith("tk") and has_display:
                self.get_logger().info("Attempting to add Tkinter dropdown menu")
                manager = plt.get_current_fig_manager()
                # The Tk window object is manager.window for TkAgg
                tk_window = manager.window

                # Try to keep the window on top by default
                try:
                    # 'attributes' exists on Tk windows; set topmost
                    tk_window.attributes("-topmost", True)
                    # also try wm_attributes (some Tk versions)
                    try:
                        tk_window.wm_attributes("-topmost", True)
                    except Exception:
                        pass
                    # Also bring it to front
                    tk_window.lift()

                    # Re-assert topmost periodically to survive window-manager changes
                    def _reassert_topmost():
                        try:
                            tk_window.attributes("-topmost", True)
                            try:
                                tk_window.wm_attributes("-topmost", True)
                            except Exception:
                                pass
                            tk_window.lift()
                            # schedule again
                            tk_window.after(2000, _reassert_topmost)
                        except Exception:
                            # If window is gone or errors, stop reasserting
                            return

                    tk_window.after(2000, _reassert_topmost)
                except Exception:
                    pass

                # Create a frame in the Tk window (placed on top-right)
                frame = tk.Frame(tk_window)
                frame.pack(side="top", anchor="ne", padx=5, pady=2)

                tk.Label(frame, text="Window (s):").pack(side="left")

                # Variable for OptionMenu
                self._tk_window_var = tk.StringVar(frame)
                self._tk_window_var.set(str(self.window_seconds))

                # Create OptionMenu with string values
                options = [str(o) for o in self.window_options]
                option_menu = tk.OptionMenu(
                    frame,
                    self._tk_window_var,
                    *options,
                    command=self.on_window_option_change,
                )
                option_menu.config(width=6)
                option_menu.pack(side="left")
                self.get_logger().info("Tkinter dropdown menu successfully added")
        except Exception as e:
            # If any UI integration fails (headless, different backend), ignore - dropdown is optional
            self.get_logger().warn(f"Tkinter dropdown integration failed: {e}")

    def load_config(self):
        """Load persisted configuration (window_seconds) if available"""
        try:
            if os.path.exists(self.config_path):
                with open(self.config_path, "r") as fh:
                    data = json.load(fh)
                w = int(data.get("window_seconds", self.window_seconds))
                if w in self.window_options:
                    self.window_seconds = w
        except Exception:
            # Don't propagate config errors
            return

    def save_config(self):
        """Save current configuration to disk"""
        try:
            data = {"window_seconds": int(self.window_seconds)}
            with open(self.config_path, "w") as fh:
                json.dump(data, fh)
        except Exception:
            # Best-effort save; ignore failures
            return

    def on_window_option_change(self, value):
        """Callback when the user selects a new window size from the OptionMenu"""
        try:
            new = int(value)
            if new in self.window_options:
                self.window_seconds = new
                # persist
                self.save_config()
                self.get_logger().info(f"Set time window to {self.window_seconds}s")
        except Exception:
            return

    def depth_callback(self, msg):
        """Callback for depth messages (std_msgs/Float32 from /depth topic)"""
        # Depth is already in meters and zeroed
        try:
            depth_m = float(msg.data)
        except Exception:
            return

        # Append under lock to avoid races with GUI thread
        with self._data_lock:
            self.update_time()
            self.depth_data.append(depth_m)
            # Keep depth setpoint synchronized with depth samples
            self.depth_setpoint_data.append(self.current_depth_setpoint)

        # Log first message to confirm subscription is working
        if len(self.depth_data) == 1:
            self.get_logger().info(f"First depth message received: {depth_m:.3f}m")

    def imu_callback(self, msg):
        """Callback for IMU messages - process immediately at incoming rate"""
        # Convert quaternion to euler angles and append to data buffers
        try:
            q = msg.orientation

            # Roll (x-axis rotation)
            sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
            cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
            roll = np.arctan2(sinr_cosp, cosr_cosp)

            # Pitch (y-axis rotation)
            sinp = 2 * (q.w * q.y - q.z * q.x)
            if abs(sinp) >= 1:
                pitch = np.copysign(np.pi / 2, sinp)
            else:
                pitch = np.arcsin(sinp)

            # Yaw (z-axis rotation) - not used for plotting currently
            siny_cosp = 2 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
            yaw = np.arctan2(siny_cosp, cosy_cosp)

            # Convert to degrees and append under lock
            with self._data_lock:
                self.update_time()
                self.roll_data.append(np.degrees(roll))
                self.pitch_data.append(np.degrees(pitch))
                # Yaw (degrees) and desired yaw setpoint
                self.yaw_data.append(np.degrees(yaw))
                self.desired_yaw_data.append(self.current_desired_yaw)
                # Keep setpoints synchronized
                self.roll_setpoint_data.append(self.current_roll_setpoint)
                self.desired_pitch_data.append(self.current_desired_pitch)
                # Throttled debug logging so logs don't flood
        except Exception:
            # Be robust to malformed IMU messages
            return

    # process_imu_data removed - IMU handled in imu_callback at incoming rate

    def roll_setpoint_callback(self, msg):
        """Callback for roll setpoint messages"""
        # update under lock
        with self._data_lock:
            self.current_roll_setpoint = msg.data
        # Don't call update_time here - we'll fill in setpoint when other data arrives

    def depth_setpoint_callback(self, msg):
        """Callback for depth setpoint messages"""
        # Depth setpoint is a Float32 (meters)
        # Depth setpoint is a Float32 (meters)
        with self._data_lock:
            self.current_depth_setpoint = msg.data
        # We don't update time here; the setpoint will be appended when IMU or depth samples arrive

    def desired_pitch_callback(self, msg):
        """Callback for desired pitch setpoint messages"""
        with self._data_lock:
            self.current_desired_pitch = msg.data
        # do not append time here; will be appended alongside pitch when IMU arrives
        # We don't update time here; the setpoint will be appended when depth samples arrive

    def yaw_setpoint_callback(self, msg):
        """Callback for desired yaw / setpoint (Float32, degrees)"""
        with self._data_lock:
            try:
                self.current_desired_yaw = float(msg.data)
            except Exception:
                # ignore malformed messages
                return
        # Do not append time here; will be appended alongside IMU yaw samples

    def update_time(self):
        """Update current time"""
        current = self.get_clock().now()
        self.current_time = (current - self.start_time).nanoseconds / 1e9
        # Append under lock (caller may already hold lock)
        if getattr(self, "_data_lock", None) is not None:
            # If lock is already held by caller, don't re-acquire
            if self._data_lock.acquire(blocking=False):
                try:
                    if not self.time_data or self.time_data[-1] != self.current_time:
                        self.time_data.append(self.current_time)
                finally:
                    self._data_lock.release()
            else:
                # lock held by caller; just append
                if not self.time_data or self.time_data[-1] != self.current_time:
                    self.time_data.append(self.current_time)
        else:
            if not self.time_data or self.time_data[-1] != self.current_time:
                self.time_data.append(self.current_time)

    def update_plots(self, frame):
        """Update all plots"""
        # Copy buffers under lock to minimize time holding the lock and avoid
        # races with subscriber callbacks.
        with self._data_lock:
            if len(self.time_data) == 0:
                return (
                    self.line_depth,
                    self.line_depth_setpoint,
                    self.line_roll,
                    self.line_roll_setpoint,
                    self.line_pitch,
                    self.line_pitch_setpoint,
                    self.line_yaw,
                    self.line_yaw_setpoint,
                )
            time_array = np.array(self.time_data)
            depth_copy = list(self.depth_data)
            depth_sp_copy = list(self.depth_setpoint_data)
            roll_copy = list(self.roll_data)
            roll_sp_copy = list(self.roll_setpoint_data)
            pitch_copy = list(self.pitch_data)
            desired_pitch_copy = list(self.desired_pitch_data)
            yaw_copy = list(self.yaw_data)
            desired_yaw_copy = list(self.desired_yaw_data)

        # Throttle expensive limit calculations - only update every 5 frames
        self._frame_counter = getattr(self, "_frame_counter", 0) + 1
        update_limits = True  # Always update limits for live view

        # Helper to get time and data arrays aligned for each series and then
        # window them by self.window_seconds
        def windowed_series_from_arrays(t_arr, d_list):
            if len(d_list) == 0:
                return None, None
            # The most recent N time entries correspond to the N data entries
            t = t_arr[-len(d_list) :]
            d = np.array(d_list)
            # Compute mask to keep only samples within the window
            t_min = t[-1] - float(self.window_seconds)
            mask = t >= t_min
            return t[mask], d[mask]

        # Update depth plot (apply time window)
        t_depth, d_depth = windowed_series_from_arrays(time_array, depth_copy)
        if t_depth is not None and len(t_depth) > 0:
            self.line_depth.set_data(t_depth, d_depth)
            # Depth setpoint
            t_dsp, d_dsp = windowed_series_from_arrays(time_array, depth_sp_copy)
            if t_dsp is not None and len(t_dsp) > 0:
                self.line_depth_setpoint.set_data(t_dsp, d_dsp)
            # Set x and y limits based on visible window to avoid expensive relim/autoscale
            if update_limits:
                try:
                    self.ax_depth.set_xlim(t_depth[0], t_depth[-1])
                    ys = d_depth
                    if t_dsp is not None and len(d_dsp) > 0:
                        ys = np.concatenate([ys, d_dsp])
                    y_min = float(np.min(ys))
                    y_max = float(np.max(ys))
                    if y_min == y_max:
                        y_min -= 1.0
                        y_max += 1.0
                    else:
                        margin = 0.05 * (y_max - y_min)
                        y_min -= margin
                        y_max += margin
                    self.ax_depth.set_ylim(y_min, y_max)
                except Exception:
                    pass

        # Update roll plot (apply time window)
        t_roll, d_roll = windowed_series_from_arrays(time_array, roll_copy)
        if t_roll is not None and len(t_roll) > 0:
            self.line_roll.set_data(t_roll, d_roll)
            t_rsp, d_rsp = windowed_series_from_arrays(time_array, roll_sp_copy)
            if t_rsp is not None and len(t_rsp) > 0:
                self.line_roll_setpoint.set_data(t_rsp, d_rsp)
            try:
                if update_limits:
                    self.ax_roll.set_xlim(t_roll[0], t_roll[-1])
                    ys = d_roll
                    if t_rsp is not None and len(d_rsp) > 0:
                        ys = np.concatenate([ys, d_rsp])
                    y_min = float(np.min(ys))
                    y_max = float(np.max(ys))
                    if y_min == y_max:
                        y_min -= 1.0
                        y_max += 1.0
                    else:
                        margin = 0.05 * (y_max - y_min)
                        y_min -= margin
                        y_max += margin
                    self.ax_roll.set_ylim(y_min, y_max)
            except Exception:
                pass

        # Update pitch plot (apply time window)
        t_pitch, d_pitch = windowed_series_from_arrays(time_array, pitch_copy)
        if t_pitch is not None and len(t_pitch) > 0:
            self.line_pitch.set_data(t_pitch, d_pitch)
            # Desired pitch setpoint (aligned to IMU timestamps)
            t_dspitch, d_dspitch = windowed_series_from_arrays(
                time_array, desired_pitch_copy
            )
            if t_dspitch is not None and len(t_dspitch) > 0:
                self.line_pitch_setpoint.set_data(t_dspitch, d_dspitch)
            try:
                if update_limits:
                    self.ax_pitch.set_xlim(t_pitch[0], t_pitch[-1])
                    ys = d_pitch
                    if t_dspitch is not None and len(d_dspitch) > 0:
                        ys = np.concatenate([ys, d_dspitch])
                    y_min = float(np.min(ys))
                    y_max = float(np.max(ys))
                    if y_min == y_max:
                        y_min -= 1.0
                        y_max += 1.0
                    else:
                        margin = 0.05 * (y_max - y_min)
                        y_min -= margin
                        y_max += margin
                    self.ax_pitch.set_ylim(y_min, y_max)
            except Exception:
                pass

        # Update yaw plot (apply time window)
        t_yaw, d_yaw = windowed_series_from_arrays(time_array, yaw_copy)
        if t_yaw is not None and len(t_yaw) > 0:
            self.line_yaw.set_data(t_yaw, d_yaw)
            t_ysp, d_ysp = windowed_series_from_arrays(time_array, desired_yaw_copy)
            if t_ysp is not None and len(t_ysp) > 0:
                self.line_yaw_setpoint.set_data(t_ysp, d_ysp)
            try:
                if update_limits:
                    self.ax_yaw.set_xlim(t_yaw[0], t_yaw[-1])
                    ys = d_yaw
                    if t_ysp is not None and len(d_ysp) > 0:
                        ys = np.concatenate([ys, d_ysp])
                    y_min = float(np.min(ys))
                    y_max = float(np.max(ys))
                    if y_min == y_max:
                        y_min -= 1.0
                        y_max += 1.0
                    else:
                        margin = 0.05 * (y_max - y_min)
                        y_min -= margin
                        y_max += margin
                    self.ax_yaw.set_ylim(y_min, y_max)
            except Exception:
                pass

        # Final return for update_plots
        return (
            self.line_depth,
            self.line_depth_setpoint,
            self.line_roll,
            self.line_roll_setpoint,
            self.line_pitch,
            self.line_pitch_setpoint,
            self.line_yaw,
            self.line_yaw_setpoint,
        )

    def run(self):
        """Start the animation and ROS spinning"""
        import threading

        # Create animation with optimized settings
        self.ani = FuncAnimation(
            self.fig,
            self.update_plots,
            interval=200,  # Update every 200ms for responsive live view
            blit=False,
            cache_frame_data=False,
        )

        # Spin ROS in a background thread so the main thread can run the GUI
        self._spin_thread = threading.Thread(
            target=rclpy.spin, args=(self,), daemon=True
        )
        self._spin_thread.start()

        # Show plot (blocking) — let matplotlib/Tk mainloop run in main thread
        try:
            plt.show()
        except KeyboardInterrupt:
            pass
        finally:
            try:
                # Shutdown ROS and join spinner
                rclpy.shutdown()
            except Exception:
                pass
            try:
                if hasattr(self, "_spin_thread"):
                    self._spin_thread.join(timeout=1.0)
            except Exception:
                pass
            plt.close("all")

    def matplotlib_callback(self):
        """Callback to keep matplotlib window responsive"""
        try:
            plt.pause(0.001)
        except Exception as e:
            pass


def main(args=None):
    rclpy.init(args=args)

    try:
        plotter = ROVMatplotlibPlotter()
        plotter.run()
    except KeyboardInterrupt:
        pass
    # Removed rclpy.shutdown() from finally block to prevent double shutdown
    # since plotter.run() already handles shutdown


if __name__ == "__main__":
    main()

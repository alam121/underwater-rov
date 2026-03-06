#!/usr/bin/env python3
"""
Pitch System Identification and Characterization Script

This script analyzes pitch step response experiments to characterize pitch dynamics
by fitting both first-order and second-order system models and comparing their quality.

System Models:
--------------
First-Order:  θ(s) / θ_cmd(s) = K / (τs + 1)
    Parameters: K (gain), τ (time constant)
    
Second-Order: θ(s) / θ_cmd(s) = ω²ₙ / (s² + 2ζωₙs + ω²ₙ)
    Parameters: ωₙ (natural frequency), ζ (damping ratio)

The script automatically:
1. Extracts pitch angle, pitch rate, and setpoint data from ROS bags
2. Detects step response segments from the experiment
3. Fits both first-order and second-order models to each step
4. Compares model quality using R², AIC, BIC, and residual analysis
5. Generates comprehensive plots and summary statistics
6. Saves results to a timestamped directory for reproducibility

Usage:
------
    # Analyze a single experiment
    python3 characterize_pitch_sysid.py ~/ROSBAGS/pitch_sysid_20251104_171037.../pitch_sysid_..._.db3
    
    # Specify output directory
    python3 characterize_pitch_sysid.py ~/ROSBAGS/experiment.db3 --output ./my_analysis
    
    # Adjust step detection parameters
    python3 characterize_pitch_sysid.py ~/ROSBAGS/experiment.db3 --min-step-duration 10 --step-threshold 3.0

Output:
-------
Creates a timestamped analysis directory containing:
    - aligned_data.csv: Time-aligned sensor data
    - step_response_N_*.png: Individual step response plots with model fits
    - model_comparison_*.png: Side-by-side first vs second order comparisons
    - summary_statistics.txt: Quantitative results and model selection
    - residual_analysis_*.png: Residual plots for model validation
    - all_steps_overview.png: Overview plot of all detected steps
"""

import rosbag2_py
import argparse
import pandas as pd
import numpy as np
import math
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from scipy.optimize import curve_fit, differential_evolution
from scipy.signal import find_peaks
from scipy import stats
from rclpy.serialization import deserialize_message
import os
from datetime import datetime
import warnings

# ROS Message Imports
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

# Try to import batman_msgs; fall back if not available
try:
    from batman_msgs.msg import SetpointPacket
    HAS_BATMAN_MSGS = True
except ImportError:
    SetpointPacket = None
    HAS_BATMAN_MSGS = False
    warnings.warn("batman_msgs not found, will attempt generic deserialization for setpoints")

# --- Configuration ---
IMU_TOPIC = '/imu'
PITCH_SETPOINT_TOPIC = '/set_pitch'  # std_msgs/Float32
DESIRED_PITCH_TOPIC = '/desired_pitch'  # Optional: PID output

# Analysis parameters
MIN_STEP_DURATION = 8.0      # Minimum duration (s) for valid step response
MIN_STEP_MAGNITUDE = 3.0     # Minimum pitch change (deg) to consider as a step
SETTLING_THRESHOLD = 0.05    # 5% threshold for settling time calculation
MAX_STEP_GAP = 5.0          # Maximum gap (s) between steps in same experiment

# IMU orientation
IMU_FLIPPED = True  # Set based on your IMU mounting


def quaternion_to_euler(x, y, z, w):
    """Convert quaternion to Euler angles (roll, pitch, yaw) in radians."""
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = max(-1.0, min(1.0, t2))
    pitch = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)

    return roll, pitch, yaw


def first_order_step(t, K, tau, t0, y0):
    """
    First-order step response: y(t) = y0 + K * (1 - exp(-(t - t0) / tau))
    
    Parameters:
        t: time array
        K: steady-state gain (change from initial to final value)
        tau: time constant
        t0: step start time
        y0: initial value
    """
    return y0 + K * (1.0 - np.exp(-(t - t0) / tau))


def second_order_step(t, K, wn, zeta, t0, y0):
    """
    Second-order step response: 
    
    For underdamped (ζ < 1):
        y(t) = y0 + K * (1 - exp(-ζωₙt) * (cos(ωd*t) + (ζωₙ/ωd)*sin(ωd*t)))
        where ωd = ωₙ*sqrt(1 - ζ²)
    
    For critically damped (ζ = 1):
        y(t) = y0 + K * (1 - exp(-ωₙ*t) * (1 + ωₙ*t))
    
    For overdamped (ζ > 1):
        y(t) = y0 + K * (1 - (s1*exp(s2*t) - s2*exp(s1*t))/(s1-s2))
        where s1,s2 = -ζωₙ ± ωₙ*sqrt(ζ² - 1)
    
    Parameters:
        t: time array
        K: steady-state gain
        wn: natural frequency (rad/s)
        zeta: damping ratio (dimensionless)
        t0: step start time
        y0: initial value
    """
    t_rel = t - t0
    
    if zeta < 1.0:  # Underdamped
        wd = wn * np.sqrt(1 - zeta**2)
        envelope = np.exp(-zeta * wn * t_rel)
        oscillation = np.cos(wd * t_rel) + (zeta * wn / wd) * np.sin(wd * t_rel)
        return y0 + K * (1 - envelope * oscillation)
    
    elif np.isclose(zeta, 1.0, atol=1e-3):  # Critically damped
        return y0 + K * (1 - np.exp(-wn * t_rel) * (1 + wn * t_rel))
    
    else:  # Overdamped
        sqrt_term = np.sqrt(zeta**2 - 1)
        s1 = -zeta * wn + wn * sqrt_term
        s2 = -zeta * wn - wn * sqrt_term
        return y0 + K * (1 - (s1 * np.exp(s2 * t_rel) - s2 * np.exp(s1 * t_rel)) / (s1 - s2))


def calculate_aic_bic(residuals, n_params, n_samples):
    """
    Calculate Akaike Information Criterion (AIC) and Bayesian Information Criterion (BIC).
    Lower values indicate better model fit with penalty for complexity.
    
    AIC = 2k + n*ln(RSS/n)
    BIC = k*ln(n) + n*ln(RSS/n)
    
    where k = number of parameters, n = number of samples, RSS = residual sum of squares
    """
    rss = np.sum(residuals**2)
    n = n_samples
    k = n_params
    
    if rss <= 0 or n <= 0:
        return np.inf, np.inf
    
    aic = 2 * k + n * np.log(rss / n)
    bic = k * np.log(n) + n * np.log(rss / n)
    
    return aic, bic


def fit_first_order(t, y, initial_guess=None):
    """
    Fit first-order model to step response data.
    
    Returns:
        dict with fitted parameters, metrics, and predictions
    """
    if len(t) < 5:
        return None
    
    # Normalize time
    t_norm = t - t[0]
    t0 = 0
    y0 = y[0]
    
    # Initial parameter guess
    if initial_guess is None:
        K_init = y[-1] - y[0]
        tau_init = 1.0
    else:
        K_init, tau_init = initial_guess
    
    try:
        # Fit the model
        popt, pcov = curve_fit(
            lambda t, K, tau: first_order_step(t, K, tau, t0, y0),
            t_norm, y,
            p0=[K_init, tau_init],
            bounds=([-100, 0.01], [100, 30.0]),
            maxfev=10000
        )
        
        K_fit, tau_fit = popt
        
        # Calculate predictions and residuals
        y_pred = first_order_step(t_norm, K_fit, tau_fit, t0, y0)
        residuals = y - y_pred
        
        # Calculate R²
        ss_res = np.sum(residuals**2)
        ss_tot = np.sum((y - np.mean(y))**2)
        r2 = 1 - (ss_res / ss_tot) if ss_tot > 0 else 0
        
        # Calculate RMSE
        rmse = np.sqrt(np.mean(residuals**2))
        
        # Calculate AIC and BIC (3 parameters: K, tau, y0)
        aic, bic = calculate_aic_bic(residuals, n_params=3, n_samples=len(t))
        
        # Calculate settling time (time to reach 95% of final value for 1st order = 3τ)
        t_settling = 3 * tau_fit
        
        # Calculate rise time (10% to 90%)
        t_rise = 2.2 * tau_fit  # For first order: ln(0.9/0.1) * tau ≈ 2.2*tau
        
        return {
            'model': 'first_order',
            'K': K_fit,
            'tau': tau_fit,
            'y0': y0,
            't0': t[0],
            'y_final': y0 + K_fit,
            't_settling': t_settling,
            't_rise': t_rise,
            'r2': r2,
            'rmse': rmse,
            'aic': aic,
            'bic': bic,
            'residuals': residuals,
            'y_pred': y_pred,
            't_norm': t_norm,
            'covariance': pcov,
            'n_params': 3
        }
        
    except Exception as e:
        print(f"    First-order fit failed: {e}")
        return None


def fit_second_order(t, y, initial_guess=None):
    """
    Fit second-order model to step response data.
    
    Returns:
        dict with fitted parameters, metrics, and predictions
    """
    if len(t) < 7:
        return None
    
    # Normalize time
    t_norm = t - t[0]
    t0 = 0
    y0 = y[0]
    
    # Initial parameter guess
    if initial_guess is None:
        K_init = y[-1] - y[0]
        wn_init = 2.0  # rad/s
        zeta_init = 0.7
    else:
        K_init, wn_init, zeta_init = initial_guess
    
    try:
        # Fit the model
        popt, pcov = curve_fit(
            lambda t, K, wn, zeta: second_order_step(t, K, wn, zeta, t0, y0),
            t_norm, y,
            p0=[K_init, wn_init, zeta_init],
            bounds=([-100, 0.1, 0.0], [100, 20.0, 3.0]),  # zeta can be > 1 (overdamped)
            maxfev=20000
        )
        
        K_fit, wn_fit, zeta_fit = popt
        
        # Calculate predictions and residuals
        y_pred = second_order_step(t_norm, K_fit, wn_fit, zeta_fit, t0, y0)
        residuals = y - y_pred
        
        # Calculate R²
        ss_res = np.sum(residuals**2)
        ss_tot = np.sum((y - np.mean(y))**2)
        r2 = 1 - (ss_res / ss_tot) if ss_tot > 0 else 0
        
        # Calculate RMSE
        rmse = np.sqrt(np.mean(residuals**2))
        
        # Calculate AIC and BIC (4 parameters: K, wn, zeta, y0)
        aic, bic = calculate_aic_bic(residuals, n_params=4, n_samples=len(t))
        
        # Calculate settling time and other metrics based on damping
        if zeta_fit < 1.0:  # Underdamped
            # Settling time (2% criterion): ts ≈ 4/(ζωₙ)
            t_settling = 4.0 / (zeta_fit * wn_fit)
            # Peak time: tp = π/(ωₙ*sqrt(1-ζ²))
            wd = wn_fit * np.sqrt(1 - zeta_fit**2)
            t_peak = np.pi / wd
            # Overshoot: PO = exp(-ζπ/sqrt(1-ζ²)) * 100%
            overshoot = np.exp(-zeta_fit * np.pi / np.sqrt(1 - zeta_fit**2))
            damping_type = 'underdamped'
        elif np.isclose(zeta_fit, 1.0, atol=1e-3):  # Critically damped
            t_settling = 6.0 / wn_fit
            t_peak = np.nan
            overshoot = 0.0
            damping_type = 'critically_damped'
        else:  # Overdamped
            t_settling = 8.0 / (zeta_fit * wn_fit)  # Approximate
            t_peak = np.nan
            overshoot = 0.0
            damping_type = 'overdamped'
        
        # Rise time (10% to 90%) - approximate for second order
        t_rise = (1.8 / wn_fit) if zeta_fit < 1 else (2.2 / wn_fit)
        
        return {
            'model': 'second_order',
            'K': K_fit,
            'wn': wn_fit,
            'zeta': zeta_fit,
            'damping_type': damping_type,
            'y0': y0,
            't0': t[0],
            'y_final': y0 + K_fit,
            't_settling': t_settling,
            't_rise': t_rise,
            't_peak': t_peak if not np.isnan(t_peak) else None,
            'overshoot': overshoot if zeta_fit < 1 else 0.0,
            'r2': r2,
            'rmse': rmse,
            'aic': aic,
            'bic': bic,
            'residuals': residuals,
            'y_pred': y_pred,
            't_norm': t_norm,
            'covariance': pcov,
            'n_params': 4
        }
        
    except Exception as e:
        print(f"    Second-order fit failed: {e}")
        return None


def extract_bag_data(bag_path):
    """
    Extract pitch angle, pitch rate, and setpoint data from ROS2 bag.
    
    Returns:
        pandas.DataFrame with columns: Time, Pitch_deg, Pitch_Rate_deg_s, Setpoint_deg
    """
    print(f"Opening rosbag: {bag_path}")
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions('', '')
    
    try:
        reader.open(storage_options, converter_options)
    except Exception as e:
        print(f"Error opening rosbag: {e}")
        return None
    
    # Check available topics
    topic_types = reader.get_all_topics_and_types()
    type_map = {topic.name: topic.type for topic in topic_types}
    
    print("\nAvailable topics:")
    for name, mtype in type_map.items():
        print(f"  {name}: {mtype}")
    
    # Data storage
    imu_data = []
    setpoint_data = []
    
    # Topics to read
    topics_to_read = [IMU_TOPIC]
    if PITCH_SETPOINT_TOPIC in type_map:
        topics_to_read.append(PITCH_SETPOINT_TOPIC)
    
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics_to_read))
    
    print(f"\nReading topics: {', '.join(topics_to_read)}")
    if IMU_FLIPPED:
        print("Note: IMU orientation correction enabled (flipped IMU)")
    
    start_time = None
    
    while reader.has_next():
        topic, data, t_stamp = reader.read_next()
        
        if start_time is None:
            start_time = t_stamp
        
        time_sec = (t_stamp - start_time) / 1e9
        
        if topic == IMU_TOPIC:
            msg = deserialize_message(data, Imu)
            roll, pitch, yaw = quaternion_to_euler(
                msg.orientation.x, msg.orientation.y,
                msg.orientation.z, msg.orientation.w
            )
            
            # Apply IMU orientation correction
            if IMU_FLIPPED:
                pitch = -pitch
            
            imu_data.append({
                'Time': time_sec,
                'Pitch_rad': pitch,
                'Pitch_deg': np.degrees(pitch),
                'Pitch_Rate_rad_s': -msg.angular_velocity.y if IMU_FLIPPED else msg.angular_velocity.y,
                'Pitch_Rate_deg_s': -np.degrees(msg.angular_velocity.y) if IMU_FLIPPED else np.degrees(msg.angular_velocity.y),
            })
        
        elif topic == PITCH_SETPOINT_TOPIC:
            msg = deserialize_message(data, Float32)
            setpoint_data.append({
                'Time': time_sec,
                'Setpoint_deg': float(msg.data),
            })
    
    print(f"\nRead {len(imu_data)} IMU messages, {len(setpoint_data)} setpoint messages")
    
    if not imu_data:
        print("Error: No IMU data found")
        return None
    
    # Create DataFrames
    imu_df = pd.DataFrame(imu_data).sort_values(by='Time')
    
    if setpoint_data:
        setpoint_df = pd.DataFrame(setpoint_data).sort_values(by='Time')
        # Reconstruct setpoint as a held value (zero-order-hold): for each IMU time
        # take the most recent setpoint message at or before that time. This handles
        # experiments where setpoints were published as single events at the step
        # instant instead of continuously being republished.
        df = pd.merge_asof(imu_df, setpoint_df, on='Time', direction='backward')
        # Forward-fill so the setpoint persists until changed. Do not back-fill -
        # we don't want to invent a setpoint before the first published value.
        df['Setpoint_deg'] = df['Setpoint_deg'].ffill()
    else:
        print("Warning: No setpoint data found")
        df = imu_df
        df['Setpoint_deg'] = np.nan
    
    df = df.dropna(subset=['Pitch_deg'])
    
    print(f"Aligned dataset: {len(df)} samples")
    print(f"Time range: {df['Time'].min():.2f}s to {df['Time'].max():.2f}s")
    
    return df


def detect_step_responses(df, min_duration=MIN_STEP_DURATION, min_magnitude=MIN_STEP_MAGNITUDE):
    """
    Detect step response segments in the data.
    
    Uses setpoint data if available, otherwise detects based on pitch angle changes
    (for experiments using joystick commands).
    
    Returns:
        list of tuples: [(start_idx, end_idx, initial_value, final_value, direction), ...]
    """
    time = df['Time'].values
    pitch = df['Pitch_deg'].values
    
    # Try to use setpoint data first
    if 'Setpoint_deg' in df.columns and not df['Setpoint_deg'].isna().all():
        setpoint = df['Setpoint_deg'].values
        setpoint_diff = np.abs(np.diff(setpoint))
        # Count how many significant changes
        significant_changes = np.sum(setpoint_diff > min_magnitude * 0.5)  # Lower threshold
        
        if significant_changes > 0:
            print(f"Using setpoint data for step detection (found {significant_changes} changes)...")
            change_indices = np.where(setpoint_diff > min_magnitude * 0.5)[0]
            signal_to_analyze = setpoint
            use_setpoint = True
        else:
            print(f"Setpoint data has no significant changes (max change: {np.max(setpoint_diff) if len(setpoint_diff) > 0 else 0:.2f}°)")
            print("Falling back to pitch angle detection...")
            use_setpoint = False
    else:
        use_setpoint = False
    
    if not use_setpoint:
        # Detect based on pitch rate (derivative)
        pitch_rate_smooth = np.convolve(df['Pitch_Rate_deg_s'].values, np.ones(10)/10, mode='same')
        
        # Find regions where pitch rate is significant (vehicle is pitching)
        pitch_rate_threshold = 1.0  # deg/s
        active_regions = np.abs(pitch_rate_smooth) > pitch_rate_threshold
        
        # Find transitions (start/end of active regions)
        transitions = np.diff(active_regions.astype(int))
        starts = np.where(transitions == 1)[0] + 1
        ends = np.where(transitions == -1)[0] + 1
        
        # Handle edge cases
        if len(starts) == 0 and len(ends) == 0:
            # Try alternative: find significant pitch changes
            pitch_diff = np.abs(np.diff(pitch))
            large_changes = np.where(pitch_diff > 0.5)[0]  # 0.5 deg change
            if len(large_changes) > 0:
                change_indices = large_changes
                signal_to_analyze = pitch
                use_setpoint = False
            else:
                print("No significant pitch changes detected")
                return []
        else:
            if active_regions[0]:
                starts = np.concatenate([[0], starts])
            if active_regions[-1]:
                ends = np.concatenate([ends, [len(time) - 1]])
            
            # Convert start/end regions into change indices
            change_indices = starts
            signal_to_analyze = pitch
            use_setpoint = False
    
    if len(change_indices) == 0:
        print("No significant changes detected")
        return []
    
    # Group changes into steps
    steps = []
    i = 0
    while i < len(change_indices):
        start_idx = change_indices[i]
        
        # Find end of this step (next significant change or end of data)
        end_idx = len(time) - 1
        if i + 1 < len(change_indices):
            next_change = change_indices[i + 1]
            if time[next_change] - time[start_idx] > MAX_STEP_GAP:
                # Next change is far away, use it as boundary
                end_idx = next_change
            else:
                # Next change is close, might be part of same step - skip it
                i += 1
                continue
        
        duration = time[end_idx] - time[start_idx]
        
        if duration >= min_duration:
            initial_val = signal_to_analyze[start_idx]
            final_val = signal_to_analyze[min(start_idx + 50, end_idx)]  # Use value shortly after step
            magnitude = final_val - initial_val
            
            if abs(magnitude) >= min_magnitude:
                direction = 'up' if magnitude > 0 else 'down'
                steps.append((start_idx, end_idx, initial_val, final_val, direction))
        
        i += 1
    
    print(f"\nDetected {len(steps)} step responses:")
    for i, (start_idx, end_idx, init_val, final_val, direction) in enumerate(steps):
        print(f"  Step {i+1}: t={time[start_idx]:.2f}s to {time[end_idx]:.2f}s, "
              f"{init_val:.1f}° → {final_val:.1f}°, direction={direction}")
    
    return steps


def analyze_step_response(df, start_idx, end_idx, step_num, output_dir):
    """
    Analyze a single step response with both first and second order models.
    
    Returns:
        dict with analysis results for both models
    """
    # Extract segment
    t = df['Time'].values[start_idx:end_idx]
    y = df['Pitch_deg'].values[start_idx:end_idx]
    y_rate = df['Pitch_Rate_deg_s'].values[start_idx:end_idx]
    
    if 'Setpoint_deg' in df.columns:
        setpoint = df['Setpoint_deg'].values[start_idx:end_idx]
    else:
        setpoint = None
    
    print(f"\nAnalyzing Step {step_num}:")
    print(f"  Duration: {t[-1] - t[0]:.2f}s")
    print(f"  Pitch change: {y[0]:.2f}° → {y[-1]:.2f}° (Δ = {y[-1] - y[0]:.2f}°)")
    
    # Fit first-order model
    print("  Fitting first-order model...")
    first_order_result = fit_first_order(t, y)
    
    # Fit second-order model
    print("  Fitting second-order model...")
    second_order_result = fit_second_order(t, y)
    
    # Determine which model is better
    if first_order_result and second_order_result:
        # Use BIC for model selection (penalizes complexity more than AIC)
        bic_diff = first_order_result['bic'] - second_order_result['bic']
        
        if bic_diff > 10:
            best_model = 'second_order'
            conclusion = "Second-order model is strongly preferred"
        elif bic_diff > 2:
            best_model = 'second_order'
            conclusion = "Second-order model is preferred"
        elif bic_diff < -10:
            best_model = 'first_order'
            conclusion = "First-order model is strongly preferred (simpler)"
        elif bic_diff < -2:
            best_model = 'first_order'
            conclusion = "First-order model is preferred (simpler)"
        else:
            # Similar BIC, prefer simpler model
            best_model = 'first_order'
            conclusion = "Models similar, first-order preferred (simpler)"
    elif first_order_result:
        best_model = 'first_order'
        conclusion = "Only first-order fit succeeded"
    elif second_order_result:
        best_model = 'second_order'
        conclusion = "Only second-order fit succeeded"
    else:
        best_model = None
        conclusion = "No model fit succeeded"
    
    print(f"  Model selection: {conclusion}")
    
    # Create comprehensive plot
    fig = plt.figure(figsize=(16, 12), constrained_layout=True)
    gs = GridSpec(4, 2, figure=fig, height_ratios=[2, 2, 1, 1])
    
    # Plot 1: First-order fit
    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(t, y, 'b-', linewidth=2, label='Actual Pitch', alpha=0.7)
    if first_order_result:
        ax1.plot(t, first_order_result['y_pred'], 'r--', linewidth=2, 
                label=f'First-Order Fit (τ={first_order_result["tau"]:.3f}s)')
        ax1.axhline(y=first_order_result['y_final'], color='g', linestyle=':', 
                   label=f'Final ({first_order_result["y_final"]:.2f}°)')
        # Mark settling time
        t_settle = t[0] + first_order_result['t_settling']
        if t_settle < t[-1]:
            ax1.axvline(x=t_settle, color='orange', linestyle=':', alpha=0.5,
                       label=f'Settling time ({first_order_result["t_settling"]:.2f}s)')
    if setpoint is not None:
        ax1.plot(t, setpoint, 'k:', linewidth=1, alpha=0.5, label='Setpoint')
    ax1.set_ylabel('Pitch Angle (deg)', fontweight='bold')
    ax1.set_title(f'Step {step_num}: First-Order Model', fontweight='bold')
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc='best', fontsize=9)
    if first_order_result:
        textstr = f"R² = {first_order_result['r2']:.4f}\nRMSE = {first_order_result['rmse']:.3f}°\nAIC = {first_order_result['aic']:.1f}\nBIC = {first_order_result['bic']:.1f}"
        ax1.text(0.02, 0.98, textstr, transform=ax1.transAxes, fontsize=9,
                verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    # Plot 2: Second-order fit
    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot(t, y, 'b-', linewidth=2, label='Actual Pitch', alpha=0.7)
    if second_order_result:
        ax2.plot(t, second_order_result['y_pred'], 'r--', linewidth=2,
                label=f'Second-Order Fit (ωₙ={second_order_result["wn"]:.3f}, ζ={second_order_result["zeta"]:.3f})')
        ax2.axhline(y=second_order_result['y_final'], color='g', linestyle=':',
                   label=f'Final ({second_order_result["y_final"]:.2f}°)')
        # Mark settling time
        t_settle = t[0] + second_order_result['t_settling']
        if t_settle < t[-1]:
            ax2.axvline(x=t_settle, color='orange', linestyle=':', alpha=0.5,
                       label=f'Settling time ({second_order_result["t_settling"]:.2f}s)')
        # Mark peak time for underdamped
        if second_order_result['t_peak'] is not None:
            t_pk = t[0] + second_order_result['t_peak']
            if t_pk < t[-1]:
                ax2.axvline(x=t_pk, color='purple', linestyle=':', alpha=0.5,
                           label=f'Peak time ({second_order_result["t_peak"]:.2f}s)')
    if setpoint is not None:
        ax2.plot(t, setpoint, 'k:', linewidth=1, alpha=0.5, label='Setpoint')
    ax2.set_ylabel('Pitch Angle (deg)', fontweight='bold')
    ax2.set_title(f'Step {step_num}: Second-Order Model ({second_order_result["damping_type"] if second_order_result else "N/A"})', 
                 fontweight='bold')
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc='best', fontsize=9)
    if second_order_result:
        textstr = f"R² = {second_order_result['r2']:.4f}\nRMSE = {second_order_result['rmse']:.3f}°\nAIC = {second_order_result['aic']:.1f}\nBIC = {second_order_result['bic']:.1f}"
        if second_order_result['overshoot'] > 0:
            textstr += f"\nOvershoot = {second_order_result['overshoot']*100:.1f}%"
        ax2.text(0.02, 0.98, textstr, transform=ax2.transAxes, fontsize=9,
                verticalalignment='top', bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.5))
    
    # Plot 3: Residuals comparison
    ax3 = fig.add_subplot(gs[1, 0])
    if first_order_result:
        ax3.plot(t, first_order_result['residuals'], 'r-', linewidth=1, label='First-Order Residuals')
        ax3.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
    ax3.set_ylabel('Residual (deg)', fontweight='bold')
    ax3.set_title('First-Order Residuals', fontweight='bold')
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc='best', fontsize=9)
    
    ax4 = fig.add_subplot(gs[1, 1])
    if second_order_result:
        ax4.plot(t, second_order_result['residuals'], 'b-', linewidth=1, label='Second-Order Residuals')
        ax4.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
    ax4.set_ylabel('Residual (deg)', fontweight='bold')
    ax4.set_title('Second-Order Residuals', fontweight='bold')
    ax4.grid(True, alpha=0.3)
    ax4.legend(loc='best', fontsize=9)
    
    # Plot 5: Pitch rate
    ax5 = fig.add_subplot(gs[2, :])
    ax5.plot(t, y_rate, 'g-', linewidth=2, label='Pitch Rate (from IMU)')
    ax5.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
    ax5.set_ylabel('Pitch Rate (deg/s)', fontweight='bold')
    ax5.set_title('Pitch Angular Velocity', fontweight='bold')
    ax5.grid(True, alpha=0.3)
    ax5.legend(loc='best')
    max_rate = np.max(np.abs(y_rate))
    ax5.text(0.98, 0.95, f'Max Rate: {max_rate:.2f} deg/s', transform=ax5.transAxes,
            fontsize=10, verticalalignment='top', horizontalalignment='right',
            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    # Plot 6: Model comparison summary
    ax6 = fig.add_subplot(gs[3, :])
    ax6.axis('off')
    
    comparison_text = f"Step {step_num} - Model Comparison\n{'='*60}\n\n"
    comparison_text += f"CONCLUSION: {conclusion}\n\n"
    
    if first_order_result:
        comparison_text += "First-Order Model:\n"
        comparison_text += f"  Time constant (τ): {first_order_result['tau']:.3f} s\n"
        comparison_text += f"  Gain (K): {first_order_result['K']:.2f} deg/cmd\n"
        comparison_text += f"  R²: {first_order_result['r2']:.4f},  RMSE: {first_order_result['rmse']:.3f}°\n"
        comparison_text += f"  AIC: {first_order_result['aic']:.1f},  BIC: {first_order_result['bic']:.1f}\n\n"
    
    if second_order_result:
        comparison_text += "Second-Order Model:\n"
        comparison_text += f"  Natural freq (ωₙ): {second_order_result['wn']:.3f} rad/s\n"
        comparison_text += f"  Damping ratio (ζ): {second_order_result['zeta']:.3f} ({second_order_result['damping_type']})\n"
        comparison_text += f"  Gain (K): {second_order_result['K']:.2f} deg/cmd\n"
        comparison_text += f"  R²: {second_order_result['r2']:.4f},  RMSE: {second_order_result['rmse']:.3f}°\n"
        comparison_text += f"  AIC: {second_order_result['aic']:.1f},  BIC: {second_order_result['bic']:.1f}\n"
        if second_order_result['overshoot'] > 0:
            comparison_text += f"  Overshoot: {second_order_result['overshoot']*100:.1f}%\n"
    
    ax6.text(0.05, 0.95, comparison_text, transform=ax6.transAxes, fontsize=10,
            verticalalignment='top', fontfamily='monospace',
            bbox=dict(boxstyle='round', facecolor='lightyellow', alpha=0.8))
    
    # Save figure
    output_path = os.path.join(output_dir, f'step_response_{step_num}.png')
    plt.savefig(output_path, dpi=300, bbox_inches='tight')
    print(f"  Saved: {output_path}")
    plt.close()
    
    return {
        'step_num': step_num,
        'first_order': first_order_result,
        'second_order': second_order_result,
        'best_model': best_model,
        'conclusion': conclusion
    }


def generate_summary_report(results, output_dir):
    """Generate comprehensive summary statistics and save to file."""
    
    # Collect statistics
    first_order_results = [r['first_order'] for r in results if r['first_order'] is not None]
    second_order_results = [r['second_order'] for r in results if r['second_order'] is not None]
    
    summary_path = os.path.join(output_dir, 'summary_statistics.txt')
    
    with open(summary_path, 'w') as f:
        f.write("="*80 + "\n")
        f.write("PITCH SYSTEM IDENTIFICATION - SUMMARY STATISTICS\n")
        f.write("="*80 + "\n\n")
        f.write(f"Analysis Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
        f.write(f"Total steps analyzed: {len(results)}\n\n")
        
        # Model selection summary
        f.write("MODEL SELECTION SUMMARY:\n")
        f.write("-"*80 + "\n")
        first_order_count = sum(1 for r in results if r['best_model'] == 'first_order')
        second_order_count = sum(1 for r in results if r['best_model'] == 'second_order')
        f.write(f"  First-order preferred: {first_order_count} steps\n")
        f.write(f"  Second-order preferred: {second_order_count} steps\n\n")
        
        for r in results:
            f.write(f"  Step {r['step_num']}: {r['conclusion']}\n")
        
        f.write("\n")
        
        # First-order statistics
        if first_order_results:
            f.write("FIRST-ORDER MODEL STATISTICS:\n")
            f.write("-"*80 + "\n")
            
            tau_values = [r['tau'] for r in first_order_results]
            K_values = [r['K'] for r in first_order_results]
            r2_values = [r['r2'] for r in first_order_results]
            rmse_values = [r['rmse'] for r in first_order_results]
            
            f.write(f"Time Constant (τ):\n")
            f.write(f"  Mean: {np.mean(tau_values):.3f} s\n")
            f.write(f"  Std:  {np.std(tau_values):.3f} s\n")
            f.write(f"  Min:  {np.min(tau_values):.3f} s\n")
            f.write(f"  Max:  {np.max(tau_values):.3f} s\n\n")
            
            f.write(f"Gain (K):\n")
            f.write(f"  Mean: {np.mean(K_values):.2f} deg/cmd\n")
            f.write(f"  Std:  {np.std(K_values):.2f} deg/cmd\n\n")
            
            f.write(f"Fit Quality (R²):\n")
            f.write(f"  Mean: {np.mean(r2_values):.4f}\n")
            f.write(f"  Min:  {np.min(r2_values):.4f}\n\n")
            
            f.write(f"RMSE:\n")
            f.write(f"  Mean: {np.mean(rmse_values):.3f}°\n")
            f.write(f"  Max:  {np.max(rmse_values):.3f}°\n\n")
        
        # Second-order statistics
        if second_order_results:
            f.write("SECOND-ORDER MODEL STATISTICS:\n")
            f.write("-"*80 + "\n")
            
            wn_values = [r['wn'] for r in second_order_results]
            zeta_values = [r['zeta'] for r in second_order_results]
            K_values = [r['K'] for r in second_order_results]
            r2_values = [r['r2'] for r in second_order_results]
            rmse_values = [r['rmse'] for r in second_order_results]
            
            f.write(f"Natural Frequency (ωₙ):\n")
            f.write(f"  Mean: {np.mean(wn_values):.3f} rad/s\n")
            f.write(f"  Std:  {np.std(wn_values):.3f} rad/s\n\n")
            
            f.write(f"Damping Ratio (ζ):\n")
            f.write(f"  Mean: {np.mean(zeta_values):.3f}\n")
            f.write(f"  Std:  {np.std(zeta_values):.3f}\n")
            f.write(f"  Min:  {np.min(zeta_values):.3f}\n")
            f.write(f"  Max:  {np.max(zeta_values):.3f}\n\n")
            
            # Count damping types
            damping_types = [r['damping_type'] for r in second_order_results]
            f.write(f"Damping Classification:\n")
            f.write(f"  Underdamped: {damping_types.count('underdamped')}\n")
            f.write(f"  Critically damped: {damping_types.count('critically_damped')}\n")
            f.write(f"  Overdamped: {damping_types.count('overdamped')}\n\n")
            
            f.write(f"Gain (K):\n")
            f.write(f"  Mean: {np.mean(K_values):.2f} deg/cmd\n")
            f.write(f"  Std:  {np.std(K_values):.2f} deg/cmd\n\n")
            
            f.write(f"Fit Quality (R²):\n")
            f.write(f"  Mean: {np.mean(r2_values):.4f}\n")
            f.write(f"  Min:  {np.min(r2_values):.4f}\n\n")
            
            f.write(f"RMSE:\n")
            f.write(f"  Mean: {np.mean(rmse_values):.3f}°\n")
            f.write(f"  Max:  {np.max(rmse_values):.3f}°\n\n")
            
            # Overshoot statistics (for underdamped only)
            underdamped = [r for r in second_order_results if r['damping_type'] == 'underdamped']
            if underdamped:
                overshoot_values = [r['overshoot'] * 100 for r in underdamped]
                f.write(f"Overshoot (underdamped cases only):\n")
                f.write(f"  Mean: {np.mean(overshoot_values):.1f}%\n")
                f.write(f"  Max:  {np.max(overshoot_values):.1f}%\n\n")
        
        # Individual step details
        f.write("\n" + "="*80 + "\n")
        f.write("INDIVIDUAL STEP DETAILS:\n")
        f.write("="*80 + "\n\n")
        
        for r in results:
            f.write(f"Step {r['step_num']}:\n")
            f.write(f"  Best Model: {r['best_model']}\n")
            f.write(f"  {r['conclusion']}\n\n")
            
            if r['first_order']:
                fo = r['first_order']
                f.write(f"  First-Order: τ={fo['tau']:.3f}s, K={fo['K']:.2f}, R²={fo['r2']:.4f}, BIC={fo['bic']:.1f}\n")
            
            if r['second_order']:
                so = r['second_order']
                f.write(f"  Second-Order: ωₙ={so['wn']:.3f} rad/s, ζ={so['zeta']:.3f}, K={so['K']:.2f}, R²={so['r2']:.4f}, BIC={so['bic']:.1f}\n")
                f.write(f"                {so['damping_type']}\n")
            
            f.write("\n")
        
        f.write("="*80 + "\n")
        f.write("RECOMMENDATIONS:\n")
        f.write("="*80 + "\n\n")
        
        if second_order_count > first_order_count:
            f.write("⚠ The data suggests second-order dynamics are present.\n")
            f.write("  This indicates the pitch system exhibits:\n")
            f.write("  - Inertial effects (mass/moment of inertia)\n")
            f.write("  - Damping characteristics\n")
            f.write("  - Possible oscillatory behavior\n\n")
            f.write("  For controller design, consider:\n")
            f.write("  - Using the second-order parameters for model-based control\n")
            f.write("  - Accounting for overshoot in setpoint changes\n")
            f.write("  - Tuning PID gains based on ωₙ and ζ\n\n")
        else:
            f.write("✓ The pitch system can be adequately modeled as first-order.\n")
            f.write("  This simplifies controller design:\n")
            f.write("  - Use time constant τ for gain scheduling\n")
            f.write("  - Simple PI or PID tuning rules apply\n")
            f.write("  - Minimal overshoot expected\n\n")
    
    print(f"\nSaved summary to: {summary_path}")
    return summary_path


def export_models_csv(results, output_dir):
    """
    Export per-step model parameters to CSV for easy MATLAB ingestion.
    Columns: step_num, model_type, K, tau, wn, zeta, r2, rmse, aic, bic
    """
    rows = []
    for r in results:
        step = r.get('step_num')
        best = r.get('best_model')
        fo = r.get('first_order')
        so = r.get('second_order')

        row = {
            'step_num': step,
            'model_type': best if best is not None else ('first_order' if fo else ('second_order' if so else 'none')),
            'K': np.nan,
            'tau': np.nan,
            'wn': np.nan,
            'zeta': np.nan,
            'r2': np.nan,
            'rmse': np.nan,
            'aic': np.nan,
            'bic': np.nan
        }

        if fo is not None:
            row.update({
                'K': fo.get('K', np.nan),
                'tau': fo.get('tau', np.nan),
                'r2': fo.get('r2', np.nan),
                'rmse': fo.get('rmse', np.nan),
                'aic': fo.get('aic', np.nan),
                'bic': fo.get('bic', np.nan)
            })
        if so is not None:
            row.update({
                'K': so.get('K', row['K']),
                'wn': so.get('wn', np.nan),
                'zeta': so.get('zeta', np.nan),
                'r2': so.get('r2', np.nan),
                'rmse': so.get('rmse', np.nan),
                'aic': so.get('aic', np.nan),
                'bic': so.get('bic', np.nan)
            })

        rows.append(row)

    df_models = pd.DataFrame(rows)
    csv_path = os.path.join(output_dir, 'models_summary.csv')
    df_models.to_csv(csv_path, index=False)
    print(f"Saved models summary CSV to: {csv_path}")
    return csv_path


def main():
    parser = argparse.ArgumentParser(
        description="Characterize pitch dynamics with first and second order models",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
    # Analyze experiment
    python3 characterize_pitch_sysid.py ~/ROSBAGS/pitch_sysid_20251104_171037.../pitch_sysid_..._.db3
    
    # Custom output directory
    python3 characterize_pitch_sysid.py ~/ROSBAGS/experiment.db3 --output ./analysis_results
    
    # Adjust detection parameters
    python3 characterize_pitch_sysid.py ~/ROSBAGS/experiment.db3 --min-step-duration 10 --step-threshold 5.0
        """
    )
    
    parser.add_argument('bag_path', type=str, help='Path to ROS2 bag file (.db3) or directory')
    parser.add_argument('--output', type=str, default=None,
                       help='Output directory (default: creates timestamped dir in bag location)')
    parser.add_argument('--min-step-duration', type=float, default=MIN_STEP_DURATION,
                       help=f'Minimum step duration in seconds (default: {MIN_STEP_DURATION})')
    parser.add_argument('--step-threshold', type=float, default=MIN_STEP_MAGNITUDE,
                       help=f'Minimum pitch change to detect as step (default: {MIN_STEP_MAGNITUDE}°)')
    
    args = parser.parse_args()
    
    # Setup output directory
    if args.output:
        output_dir = os.path.abspath(args.output)
    else:
        # Create timestamped directory in bag location
        if os.path.isdir(args.bag_path):
            base_dir = args.bag_path
        else:
            base_dir = os.path.dirname(os.path.abspath(args.bag_path))
        
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        bag_name = os.path.basename(args.bag_path).replace('.db3', '')
        output_dir = os.path.join(base_dir, f'analysis_{bag_name}_{timestamp}')
    
    os.makedirs(output_dir, exist_ok=True)
    print(f"\n{'='*80}")
    print(f"PITCH SYSTEM CHARACTERIZATION")
    print(f"{'='*80}")
    print(f"Output directory: {output_dir}\n")
    
    # Extract data
    df = extract_bag_data(args.bag_path)
    if df is None:
        return 1
    
    # Save aligned data
    csv_path = os.path.join(output_dir, 'aligned_data.csv')
    df.to_csv(csv_path, index=False)
    print(f"\nSaved aligned data to: {csv_path}")
    
    # Detect steps
    steps = detect_step_responses(df, 
                                  min_duration=args.min_step_duration,
                                  min_magnitude=args.step_threshold)
    
    if not steps:
        print("\nNo step responses detected. Exiting.")
        return 1
    
    # Analyze each step
    results = []
    for i, (start_idx, end_idx, init_sp, final_sp, direction) in enumerate(steps):
        result = analyze_step_response(df, start_idx, end_idx, i+1, output_dir)
        if result:
            results.append(result)
    
    if not results:
        print("\nNo successful fits. Exiting.")
        return 1
    
    # Generate summary report
    summary_path = generate_summary_report(results, output_dir)
    # Export per-step models for MATLAB ingestion
    csv_models_path = export_models_csv(results, output_dir)
    
    print(f"\n{'='*80}")
    print(f"ANALYSIS COMPLETE")
    print(f"{'='*80}")
    print(f"Results saved to: {output_dir}")
    print(f"  - Aligned data: aligned_data.csv")
    print(f"  - Step plots: step_response_*.png")
    print(f"  - Summary: summary_statistics.txt")
    print(f"{'='*80}\n")
    
    return 0


if __name__ == '__main__':
    exit(main())

#!/usr/bin/env python3
"""
Depth System Identification and Characterization Script

This script analyzes depth step response experiments to characterize depth dynamics
by fitting both first-order and second-order system models and comparing their quality.

System Models:
--------------
First-Order:  z(s) / z_cmd(s) = K / (τs + 1)
    Parameters: K (gain), τ (time constant)
    
Second-Order: z(s) / z_cmd(s) = ω²ₙ / (s² + 2ζωₙs + ω²ₙ)
    Parameters: ωₙ (natural frequency), ζ (damping ratio)

The script automatically:
1. Extracts depth, vertical velocity, and setpoint data from ROS bags
2. Detects step response segments from the experiment
3. Fits both first-order and second-order models to each step
4. Compares model quality using R², AIC, BIC, and residual analysis
5. Generates comprehensive plots and summary statistics
6. Saves results to a timestamped directory for reproducibility

Usage:
------
    # Analyze a single experiment
    python3 characterize_depth_sysid.py ~/ROSBAGS/depth_sysid_20251110_145414.../depth_sysid_..._.db3
    
    # Specify output directory
    python3 characterize_depth_sysid.py ~/ROSBAGS/experiment.db3 --output ./my_analysis
    
    # Adjust step detection parameters
    python3 characterize_depth_sysid.py ~/ROSBAGS/experiment.db3 --min-step-duration 3 --step-threshold 0.1

Output:
-------
Creates a timestamped analysis directory containing:
    - aligned_data.csv: Time-aligned sensor data
    - step_response_N.png: Individual step response plots with model fits
    - summary_statistics.txt: Quantitative results and model selection
    - all_steps_overview.png: Overview plot of all detected steps
"""

import rosbag2_py
import argparse
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from scipy.optimize import curve_fit, differential_evolution
from scipy.signal import find_peaks, savgol_filter
from scipy import stats
from rclpy.serialization import deserialize_message
import os
from datetime import datetime
import warnings

# ROS Message Imports
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist

# --- Configuration ---
DEPTH_TOPIC = '/depth'                  # std_msgs/Float32 (meters)
DEPTH_SETPOINT_TOPIC = '/set_depth'     # std_msgs/Float32
DVL_TOPIC = '/dvl_velocity'             # geometry_msgs/Twist (for vertical velocity)

# Analysis parameters
MIN_STEP_DURATION = 3.0      # Minimum duration (s) for valid step response
MIN_STEP_MAGNITUDE = 0.1     # Minimum depth change (m) to consider as a step
SETTLING_THRESHOLD = 0.05    # 5% threshold for settling time calculation
MAX_STEP_GAP = 3.0           # Maximum gap (s) between steps in same experiment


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
    Second-order step response for depth dynamics.
    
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
        K_guess = y[-1] - y[0]
        # Estimate tau from 63% rise point
        target = y0 + 0.63 * K_guess
        idx_63 = np.argmin(np.abs(y - target))
        tau_guess = t_norm[idx_63] if idx_63 > 0 else 1.0
        initial_guess = [K_guess, tau_guess, t0, y0]
    
    try:
        # Bounds: K can be +/-, tau > 0, t0 fixed, y0 ~= measured
        bounds = (
            [-10, 0.01, -0.1, y0 - 1.0],
            [10, 100, 0.1, y0 + 1.0]
        )
        
        popt, pcov = curve_fit(first_order_step, t_norm, y, p0=initial_guess, 
                               bounds=bounds, maxfev=5000)
        
        K, tau, t0_fit, y0_fit = popt
        y_pred = first_order_step(t_norm, K, tau, t0_fit, y0_fit)
        residuals = y - y_pred
        
        # Calculate metrics
        ss_res = np.sum(residuals**2)
        ss_tot = np.sum((y - np.mean(y))**2)
        r2 = 1 - (ss_res / ss_tot) if ss_tot > 0 else 0
        rmse = np.sqrt(np.mean(residuals**2))
        
        aic, bic = calculate_aic_bic(residuals, n_params=4, n_samples=len(y))
        
        # Calculate rise and settling times
        y_final = y0_fit + K
        rise_10 = y0_fit + 0.1 * K
        rise_90 = y0_fit + 0.9 * K
        
        idx_10 = np.argmin(np.abs(y_pred - rise_10))
        idx_90 = np.argmin(np.abs(y_pred - rise_90))
        rise_time = t_norm[idx_90] - t_norm[idx_10] if idx_90 > idx_10 else np.nan
        
        # Settling time (5% band)
        settle_band = SETTLING_THRESHOLD * abs(K)
        settled_mask = np.abs(y_pred - y_final) <= settle_band
        if np.any(settled_mask):
            settle_idx = np.where(settled_mask)[0][0]
            settling_time = t_norm[settle_idx]
        else:
            settling_time = np.nan
        
        return {
            'K': K,
            'tau': tau,
            't0': t0_fit,
            'y0': y0_fit,
            'y_pred': y_pred,
            'residuals': residuals,
            'r2': r2,
            'rmse': rmse,
            'aic': aic,
            'bic': bic,
            'rise_time': rise_time,
            'settling_time': settling_time,
            'pcov': pcov
        }
    
    except Exception as e:
        print(f"First-order fit failed: {e}")
        return None


def fit_second_order(t, y, initial_guess=None):
    """
    Fit second-order model to step response data.
    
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
        K_guess = y[-1] - y[0]
        # Estimate wn and zeta from step response characteristics
        wn_guess = 2.0  # rad/s (typical for depth control)
        zeta_guess = 0.7  # slightly underdamped
        initial_guess = [K_guess, wn_guess, zeta_guess, t0, y0]
    
    try:
        # Bounds: K can be +/-, wn > 0, zeta > 0, t0 fixed, y0 ~= measured
        bounds = (
            [-10, 0.1, 0.01, -0.1, y0 - 1.0],
            [10, 20, 5.0, 0.1, y0 + 1.0]
        )
        
        popt, pcov = curve_fit(second_order_step, t_norm, y, p0=initial_guess,
                               bounds=bounds, maxfev=10000)
        
        K, wn, zeta, t0_fit, y0_fit = popt
        y_pred = second_order_step(t_norm, K, wn, zeta, t0_fit, y0_fit)
        residuals = y - y_pred
        
        # Calculate metrics
        ss_res = np.sum(residuals**2)
        ss_tot = np.sum((y - np.mean(y))**2)
        r2 = 1 - (ss_res / ss_tot) if ss_tot > 0 else 0
        rmse = np.sqrt(np.mean(residuals**2))
        
        aic, bic = calculate_aic_bic(residuals, n_params=5, n_samples=len(y))
        
        # Calculate rise and settling times
        y_final = y0_fit + K
        rise_10 = y0_fit + 0.1 * K
        rise_90 = y0_fit + 0.9 * K
        
        idx_10 = np.argmin(np.abs(y_pred - rise_10))
        idx_90 = np.argmin(np.abs(y_pred - rise_90))
        rise_time = t_norm[idx_90] - t_norm[idx_10] if idx_90 > idx_10 else np.nan
        
        # Settling time (5% band)
        settle_band = SETTLING_THRESHOLD * abs(K)
        settled_mask = np.abs(y_pred - y_final) <= settle_band
        if np.any(settled_mask):
            settle_idx = np.where(settled_mask)[0][0]
            settling_time = t_norm[settle_idx]
        else:
            settling_time = np.nan
        
        # Calculate overshoot for underdamped systems
        overshoot = 0.0
        if zeta < 1.0:
            peak_idx = np.argmax(np.abs(y_pred - y0_fit))
            peak_val = y_pred[peak_idx]
            if K > 0:
                overshoot = max(0, (peak_val - y_final) / K * 100)
            else:
                overshoot = max(0, (y_final - peak_val) / abs(K) * 100)
        
        return {
            'K': K,
            'wn': wn,
            'zeta': zeta,
            't0': t0_fit,
            'y0': y0_fit,
            'y_pred': y_pred,
            'residuals': residuals,
            'r2': r2,
            'rmse': rmse,
            'aic': aic,
            'bic': bic,
            'rise_time': rise_time,
            'settling_time': settling_time,
            'overshoot': overshoot,
            'pcov': pcov
        }
    
    except Exception as e:
        print(f"Second-order fit failed: {e}")
        return None


def extract_depth_data(bag_path):
    """
    Extract depth, setpoint, and DVL vertical velocity data from ROS bag.
    
    Returns:
        pandas DataFrame with columns: timestamp, depth, setpoint, vert_velocity
    """
    print(f"Reading bag: {bag_path}")
    
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr'
    )
    
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)
    
    # Get topic metadata
    topic_types = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topic_types}
    
    print("Available topics:")
    for topic in type_map:
        print(f"  {topic}: {type_map[topic]}")
    
    # Storage for data
    depth_data = []
    setpoint_data = []
    dvl_data = []
    
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        
        if topic == DEPTH_TOPIC:
            msg = deserialize_message(data, Float32)
            depth_data.append({
                'timestamp': timestamp * 1e-9,  # Convert nanoseconds to seconds
                'depth': msg.data
            })
        
        elif topic == DEPTH_SETPOINT_TOPIC:
            msg = deserialize_message(data, Float32)
            setpoint_data.append({
                'timestamp': timestamp * 1e-9,
                'setpoint': msg.data
            })
        
        elif topic == DVL_TOPIC:
            msg = deserialize_message(data, Twist)
            dvl_data.append({
                'timestamp': timestamp * 1e-9,
                'vert_velocity': msg.linear.z  # Vertical velocity in m/s
            })
    
    print(f"Extracted {len(depth_data)} depth samples, {len(setpoint_data)} setpoints, {len(dvl_data)} DVL samples")
    
    # Convert to DataFrames
    df_depth = pd.DataFrame(depth_data)
    df_setpoint = pd.DataFrame(setpoint_data)
    df_dvl = pd.DataFrame(dvl_data)
    
    if df_depth.empty:
        raise ValueError("No depth data found in bag file!")
    
    # Merge on timestamp using nearest neighbor
    df = df_depth.copy()
    
    if not df_setpoint.empty:
        df = pd.merge_asof(df.sort_values('timestamp'), 
                          df_setpoint.sort_values('timestamp'),
                          on='timestamp', direction='nearest', tolerance=0.5)
    else:
        df['setpoint'] = np.nan
    
    if not df_dvl.empty:
        df = pd.merge_asof(df.sort_values('timestamp'),
                          df_dvl.sort_values('timestamp'),
                          on='timestamp', direction='nearest', tolerance=0.5)
    else:
        df['vert_velocity'] = np.nan
    
    # Normalize timestamp to start at 0
    df['time'] = df['timestamp'] - df['timestamp'].min()
    
    # Forward-fill setpoints
    df['setpoint'] = df['setpoint'].ffill()
    
    # Filter out invalid DVL readings (extreme values likely indicate sensor errors)
    if 'vert_velocity' in df.columns:
        # Reasonable velocity range for underwater vehicle: -2 to +2 m/s
        valid_velocity_mask = (df['vert_velocity'] >= -2.0) & (df['vert_velocity'] <= 2.0)
        invalid_count = (~valid_velocity_mask).sum()
        if invalid_count > 0:
            print(f"Warning: Filtered out {invalid_count} invalid DVL velocity readings")
            df.loc[~valid_velocity_mask, 'vert_velocity'] = np.nan
    
    return df


def detect_steps(df, min_duration=MIN_STEP_DURATION, min_magnitude=MIN_STEP_MAGNITUDE):
    """
    Detect step changes in the depth setpoint.
    
    Returns:
        List of tuples (start_idx, end_idx, setpoint_before, setpoint_after)
    """
    if 'setpoint' not in df.columns or df['setpoint'].isna().all():
        print("Warning: No setpoint data available for step detection")
        return []
    
    setpoint = df['setpoint'].values
    time = df['time'].values
    
    # Find segments where setpoint is stable (changes less than threshold)
    stable_threshold = 0.01  # m (very small changes are noise)
    changes = np.abs(np.diff(setpoint))
    stable_mask = changes < stable_threshold
    
    # Find stable segments
    stable_segments = []
    start_idx = 0
    
    for i in range(1, len(stable_mask)):
        if not stable_mask[i]:  # Change detected
            if i - start_idx > 10:  # Minimum segment length (ignore very short segments)
                stable_segments.append((start_idx, i, setpoint[start_idx]))
            start_idx = i
    
    # Add final segment
    if len(setpoint) - start_idx > 10:
        stable_segments.append((start_idx, len(setpoint)-1, setpoint[start_idx]))
    
    print(f"Found {len(stable_segments)} stable setpoint segments:")
    for i, (s, e, val) in enumerate(stable_segments):
        duration = time[e] - time[s]
        print(f"  Segment {i}: {val:.3f}m for {duration:.1f}s (indices {s}-{e})")
    
    # Now find steps: transitions between stable segments with sufficient magnitude and duration
    steps = []
    for i in range(len(stable_segments) - 1):
        seg1_start, seg1_end, sp_before = stable_segments[i]
        seg2_start, seg2_end, sp_after = stable_segments[i+1]
        
        # Check magnitude
        magnitude = abs(sp_after - sp_before)
        if magnitude < min_magnitude:
            continue
            
        # Check duration of the step (how long it stays at the new setpoint)
        step_duration = time[seg2_end] - time[seg2_start]
        if step_duration < min_duration:
            continue
            
        # Valid step found
        steps.append((seg1_end, seg2_end, sp_before, sp_after))
        print(f"  → Step {len(steps)}: {sp_before:.3f}m → {sp_after:.3f}m (Δ={magnitude:.3f}m, duration={step_duration:.1f}s)")
    
    print(f"Detected {len(steps)} valid steps")
    return steps


def analyze_step(df, start_idx, end_idx, step_num):
    """
    Analyze a single step response and fit both first and second order models.
    
    Returns:
        dict with analysis results
    """
    # Extract step segment
    segment = df.iloc[start_idx:end_idx].copy()
    t = segment['time'].values
    depth = segment['depth'].values
    setpoint = segment['setpoint'].values
    
    print(f"\n=== Step {step_num} ===")
    print(f"  Duration: {t[-1] - t[0]:.2f} s")
    print(f"  Depth change: {depth[0]:.3f} → {depth[-1]:.3f} m")
    print(f"  Setpoint: {setpoint[0]:.3f} → {setpoint[-1]:.3f} m")
    
    # Fit models
    first_order = fit_first_order(t, depth)
    second_order = fit_second_order(t, depth)
    
    results = {
        'step_num': step_num,
        't': t,
        'depth': depth,
        'setpoint': setpoint,
        'start_idx': start_idx,
        'end_idx': end_idx,
        'first_order': first_order,
        'second_order': second_order
    }
    
    # Model selection
    if first_order and second_order:
        bic_diff = first_order['bic'] - second_order['bic']
        if bic_diff > 10:
            results['selected_model'] = 'second_order'
            results['selection_reason'] = 'Second-order strongly preferred (BIC diff > 10)'
        elif bic_diff > 2:
            results['selected_model'] = 'second_order'
            results['selection_reason'] = 'Second-order preferred (BIC diff > 2)'
        elif bic_diff < -10:
            results['selected_model'] = 'first_order'
            results['selection_reason'] = 'First-order strongly preferred (simpler, BIC diff < -10)'
        elif bic_diff < -2:
            results['selected_model'] = 'first_order'
            results['selection_reason'] = 'First-order preferred (simpler, BIC diff < -2)'
        else:
            results['selected_model'] = 'first_order'
            results['selection_reason'] = 'First-order preferred (principle of parsimony)'
        
        print(f"  Model selection: {results['selected_model']}")
        print(f"  Reason: {results['selection_reason']}")
    
    return results


def plot_step_response(results, output_dir):
    """
    Create comprehensive plot for a single step response.
    """
    step_num = results['step_num']
    t = results['t']
    depth = results['depth']
    setpoint = results['setpoint']
    first_order = results['first_order']
    second_order = results['second_order']
    
    fig = plt.figure(figsize=(14, 10))
    gs = GridSpec(3, 2, figure=fig, hspace=0.3, wspace=0.3)
    
    # Main response plot
    ax1 = fig.add_subplot(gs[0, :])
    ax1.plot(t - t[0], depth, 'o-', label='Measured Depth', markersize=3, alpha=0.7)
    ax1.plot(t - t[0], setpoint, '--', label='Setpoint', linewidth=2)
    
    if first_order:
        ax1.plot(t - t[0], first_order['y_pred'], '-', label='First-Order Fit', linewidth=2)
    if second_order:
        ax1.plot(t - t[0], second_order['y_pred'], '-', label='Second-Order Fit', linewidth=2)
    
    ax1.set_xlabel('Time (s)')
    ax1.set_ylabel('Depth (m)')
    ax1.set_title(f'Step Response {step_num}')
    ax1.legend()
    ax1.grid(True, alpha=0.3)
    
    # First-order model details
    ax2 = fig.add_subplot(gs[1, 0])
    if first_order:
        ax2.plot(t - t[0], depth, 'o', label='Measured', markersize=3, alpha=0.5)
        ax2.plot(t - t[0], first_order['y_pred'], '-', label='First-Order Fit', linewidth=2)
        ax2.set_xlabel('Time (s)')
        ax2.set_ylabel('Depth (m)')
        ax2.set_title(f"First-Order: τ={first_order['tau']:.2f}s, K={first_order['K']:.3f}")
        ax2.legend()
        ax2.grid(True, alpha=0.3)
        
        # Add text box with metrics
        textstr = f"R² = {first_order['r2']:.4f}\n"
        textstr += f"RMSE = {first_order['rmse']:.4f} m\n"
        textstr += f"AIC = {first_order['aic']:.1f}\n"
        textstr += f"BIC = {first_order['bic']:.1f}"
        ax2.text(0.05, 0.95, textstr, transform=ax2.transAxes, fontsize=9,
                verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    # Second-order model details
    ax3 = fig.add_subplot(gs[1, 1])
    if second_order:
        ax3.plot(t - t[0], depth, 'o', label='Measured', markersize=3, alpha=0.5)
        ax3.plot(t - t[0], second_order['y_pred'], '-', label='Second-Order Fit', linewidth=2)
        ax3.set_xlabel('Time (s)')
        ax3.set_ylabel('Depth (m)')
        title = f"Second-Order: ωₙ={second_order['wn']:.2f} rad/s, ζ={second_order['zeta']:.2f}"
        ax3.set_title(title)
        ax3.legend()
        ax3.grid(True, alpha=0.3)
        
        # Add text box with metrics
        textstr = f"R² = {second_order['r2']:.4f}\n"
        textstr += f"RMSE = {second_order['rmse']:.4f} m\n"
        textstr += f"AIC = {second_order['aic']:.1f}\n"
        textstr += f"BIC = {second_order['bic']:.1f}\n"
        textstr += f"Overshoot = {second_order['overshoot']:.1f}%"
        ax3.text(0.05, 0.95, textstr, transform=ax3.transAxes, fontsize=9,
                verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    # Residuals comparison
    ax4 = fig.add_subplot(gs[2, :])
    if first_order:
        ax4.plot(t - t[0], first_order['residuals'], 'o-', label='First-Order Residuals', 
                markersize=3, alpha=0.7)
    if second_order:
        ax4.plot(t - t[0], second_order['residuals'], 'o-', label='Second-Order Residuals',
                markersize=3, alpha=0.7)
    ax4.axhline(0, color='k', linestyle='--', linewidth=1)
    ax4.set_xlabel('Time (s)')
    ax4.set_ylabel('Residual (m)')
    ax4.set_title('Model Residuals')
    ax4.legend()
    ax4.grid(True, alpha=0.3)
    
    # Save figure
    filename = os.path.join(output_dir, f'step_response_{step_num}.png')
    plt.savefig(filename, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"  Saved plot: {filename}")


def plot_overview(df, all_results, output_dir):
    """
    Create overview plot showing all detected steps.
    """
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 8), sharex=True)
    
    # Plot depth and setpoint
    ax1.plot(df['time'].values, df['depth'].values, '-', label='Measured Depth', linewidth=1)
    ax1.plot(df['time'].values, df['setpoint'].values, '--', label='Setpoint', linewidth=2, alpha=0.7)
    
    # Highlight detected steps
    for result in all_results:
        start = df.iloc[result['start_idx']]['time']
        end = df.iloc[result['end_idx']]['time']
        ax1.axvspan(start, end, alpha=0.2, color='green')
        ax1.text((start + end) / 2, ax1.get_ylim()[1] * 0.95, 
                f"Step {result['step_num']}", ha='center', fontsize=8)
    
    ax1.set_ylabel('Depth (m)')
    ax1.set_title('Depth System Identification - All Steps Overview')
    ax1.legend()
    ax1.grid(True, alpha=0.3)
    
    # Plot vertical velocity if available
    if 'vert_velocity' in df.columns and not df['vert_velocity'].isna().all():
        # Filter out NaN values for cleaner plotting
        valid_vel = df['vert_velocity'].dropna()
        if len(valid_vel) > 0:
            ax2.plot(df.loc[valid_vel.index, 'time'].values, valid_vel.values, '-', label='Vertical Velocity', linewidth=1)
            ax2.set_ylabel('Vertical Velocity (m/s)')
            ax2.legend()
            ax2.grid(True, alpha=0.3)
        else:
            ax2.text(0.5, 0.5, 'No valid DVL vertical velocity data available', 
                    ha='center', va='center', transform=ax2.transAxes)
            ax2.set_ylabel('Vertical Velocity (m/s)')
    else:
        ax2.text(0.5, 0.5, 'No DVL vertical velocity data available', 
                ha='center', va='center', transform=ax2.transAxes)
        ax2.set_ylabel('Vertical Velocity (m/s)')
    
    ax2.set_xlabel('Time (s)')
    
    filename = os.path.join(output_dir, 'all_steps_overview.png')
    plt.savefig(filename, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"\nSaved overview plot: {filename}")


def save_summary(all_results, output_dir):
    """
    Save summary statistics to text file.
    """
    filename = os.path.join(output_dir, 'summary_statistics.txt')
    
    with open(filename, 'w') as f:
        f.write("=" * 80 + "\n")
        f.write("DEPTH SYSTEM IDENTIFICATION - SUMMARY STATISTICS\n")
        f.write("=" * 80 + "\n\n")
        
        # First-order statistics
        first_order_taus = []
        first_order_Ks = []
        first_order_r2s = []
        
        # Second-order statistics
        second_order_wns = []
        second_order_zetas = []
        second_order_Ks = []
        second_order_r2s = []
        
        for result in all_results:
            f.write(f"\n--- Step {result['step_num']} ---\n")
            f.write(f"Duration: {result['t'][-1] - result['t'][0]:.2f} s\n")
            f.write(f"Depth change: {result['depth'][0]:.3f} → {result['depth'][-1]:.3f} m\n")
            
            if result.get('first_order'):
                fo = result['first_order']
                f.write(f"\nFirst-Order Model:\n")
                f.write(f"  Time constant (τ): {fo['tau']:.3f} s\n")
                f.write(f"  Gain (K): {fo['K']:.4f}\n")
                f.write(f"  Rise time: {fo['rise_time']:.3f} s\n")
                f.write(f"  Settling time: {fo['settling_time']:.3f} s\n")
                f.write(f"  R²: {fo['r2']:.4f}\n")
                f.write(f"  RMSE: {fo['rmse']:.4f} m\n")
                f.write(f"  AIC: {fo['aic']:.2f}\n")
                f.write(f"  BIC: {fo['bic']:.2f}\n")
                
                first_order_taus.append(fo['tau'])
                first_order_Ks.append(fo['K'])
                first_order_r2s.append(fo['r2'])
            
            if result.get('second_order'):
                so = result['second_order']
                f.write(f"\nSecond-Order Model:\n")
                f.write(f"  Natural frequency (ωₙ): {so['wn']:.3f} rad/s\n")
                f.write(f"  Damping ratio (ζ): {so['zeta']:.3f}\n")
                f.write(f"  Gain (K): {so['K']:.4f}\n")
                f.write(f"  Rise time: {so['rise_time']:.3f} s\n")
                f.write(f"  Settling time: {so['settling_time']:.3f} s\n")
                f.write(f"  Overshoot: {so['overshoot']:.2f}%\n")
                f.write(f"  R²: {so['r2']:.4f}\n")
                f.write(f"  RMSE: {so['rmse']:.4f} m\n")
                f.write(f"  AIC: {so['aic']:.2f}\n")
                f.write(f"  BIC: {so['bic']:.2f}\n")
                
                second_order_wns.append(so['wn'])
                second_order_zetas.append(so['zeta'])
                second_order_Ks.append(so['K'])
                second_order_r2s.append(so['r2'])
            
            if result.get('selected_model'):
                f.write(f"\n** Selected Model: {result['selected_model'].upper()} **\n")
                f.write(f"   Reason: {result['selection_reason']}\n")
        
        # Overall statistics
        f.write("\n\n" + "=" * 80 + "\n")
        f.write("OVERALL STATISTICS (across all steps)\n")
        f.write("=" * 80 + "\n\n")
        
        if first_order_taus:
            f.write("First-Order Model (mean ± std):\n")
            f.write(f"  Time constant (τ): {np.mean(first_order_taus):.3f} ± {np.std(first_order_taus):.3f} s\n")
            f.write(f"  Gain (K): {np.mean(first_order_Ks):.4f} ± {np.std(first_order_Ks):.4f}\n")
            f.write(f"  R²: {np.mean(first_order_r2s):.4f} ± {np.std(first_order_r2s):.4f}\n\n")
        
        if second_order_wns:
            f.write("Second-Order Model (mean ± std):\n")
            f.write(f"  Natural frequency (ωₙ): {np.mean(second_order_wns):.3f} ± {np.std(second_order_wns):.3f} rad/s\n")
            f.write(f"  Damping ratio (ζ): {np.mean(second_order_zetas):.3f} ± {np.std(second_order_zetas):.3f}\n")
            f.write(f"  Gain (K): {np.mean(second_order_Ks):.4f} ± {np.std(second_order_Ks):.4f}\n")
            f.write(f"  R²: {np.mean(second_order_r2s):.4f} ± {np.std(second_order_r2s):.4f}\n\n")
        
        # Recommendations
        f.write("\n" + "=" * 80 + "\n")
        f.write("CONTROLLER DESIGN RECOMMENDATIONS\n")
        f.write("=" * 80 + "\n\n")
        
        if first_order_taus:
            tau_mean = np.mean(first_order_taus)
            K_mean = np.mean(first_order_Ks)
            f.write("Based on First-Order Model (Ziegler-Nichols tuning):\n")
            f.write(f"  Kp = 0.9 / (K * τ) = {0.9 / (K_mean * tau_mean):.3f}\n")
            f.write(f"  Ki = Kp / (3τ) = {(0.9 / (K_mean * tau_mean)) / (3 * tau_mean):.3f}\n")
            f.write(f"  Kd = Kp * τ / 2 = {(0.9 / (K_mean * tau_mean)) * tau_mean / 2:.3f}\n\n")
        
        if second_order_zetas:
            zeta_mean = np.mean(second_order_zetas)
            if zeta_mean < 0.7:
                f.write(f"System is underdamped (ζ = {zeta_mean:.3f})\n")
                f.write("Consider increasing derivative gain to improve damping.\n")
            elif zeta_mean > 1.2:
                f.write(f"System is overdamped (ζ = {zeta_mean:.3f})\n")
                f.write("Consider reducing derivative gain for faster response.\n")
            else:
                f.write(f"System has good damping (ζ = {zeta_mean:.3f})\n")
    
    print(f"\nSaved summary: {filename}")


def main():
    parser = argparse.ArgumentParser(
        description='Analyze depth system identification experiments',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument('bag_path', help='Path to ROS2 bag file (.db3)')
    parser.add_argument('--output', '-o', help='Output directory for results', default=None)
    parser.add_argument('--min-step-duration', type=float, default=MIN_STEP_DURATION,
                       help=f'Minimum step duration in seconds (default: {MIN_STEP_DURATION})')
    parser.add_argument('--step-threshold', type=float, default=MIN_STEP_MAGNITUDE,
                       help=f'Minimum step magnitude in meters (default: {MIN_STEP_MAGNITUDE})')
    
    args = parser.parse_args()
    
    # Create output directory
    if args.output is None:
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        bag_dir = os.path.dirname(args.bag_path)
        output_dir = os.path.join(bag_dir, f'depth_analysis_{timestamp}')
    else:
        output_dir = args.output
    
    os.makedirs(output_dir, exist_ok=True)
    print(f"Output directory: {output_dir}\n")
    
    # Extract data
    df = extract_depth_data(args.bag_path)
    
    # Save aligned data
    csv_path = os.path.join(output_dir, 'aligned_data.csv')
    df.to_csv(csv_path, index=False)
    print(f"Saved aligned data: {csv_path}\n")
    
    # Detect steps
    steps = detect_steps(df, min_duration=args.min_step_duration, 
                        min_magnitude=args.step_threshold)
    
    if not steps:
        print("No steps detected! Try adjusting --min-step-duration or --step-threshold")
        return
    
    # Analyze each step
    all_results = []
    for i, (start_idx, end_idx, sp_before, sp_after) in enumerate(steps, 1):
        result = analyze_step(df, start_idx, end_idx, i)
        all_results.append(result)
        plot_step_response(result, output_dir)
    
    # Create overview plot
    plot_overview(df, all_results, output_dir)
    
    # Save summary
    save_summary(all_results, output_dir)
    
    print("\n" + "=" * 80)
    print("ANALYSIS COMPLETE")
    print("=" * 80)
    print(f"Results saved to: {output_dir}")
    print("\nNext steps:")
    print("  1. Review step_response_*.png for individual step fits")
    print("  2. Check summary_statistics.txt for recommended PID gains")
    print("  3. Compare results across different experiments to find optimal gains")


if __name__ == '__main__':
    main()

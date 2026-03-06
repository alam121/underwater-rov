#!/usr/bin/env python3
"""
Compute steady-state gain and time constant for pitch from ROS2 bag data.

This script extracts aligned pitch, joystick, and depth data from a bag
(using `extract_pitch_data`), finds joystick 'step' segments (|joy| >= threshold),
fits a first-order step-response model to each segment, computes K (deg per cmd)
and tau (s), then computes a pooled regression across good segments. Results
and diagnostic plots are saved into `pitch viz/study` next to the bag.

Usage:
    python3 compute_pitch_pid_study.py /path/to/bag.db3
"""
import argparse
import os
import numpy as np
import pandas as pd
import math
import matplotlib.pyplot as plt
from scipy.optimize import curve_fit

from analyze_pitch_dynamics import extract_bag_data as extract_pitch_data


def find_segments(time, joy, threshold=0.8, min_duration=0.5):
    mask = np.abs(joy) >= threshold
    if not np.any(mask):
        return []
    diff = np.diff(mask.astype(int))
    starts = np.where(diff == 1)[0] + 1
    ends = np.where(diff == -1)[0] + 1
    if mask[0]:
        starts = np.concatenate(([0], starts))
    if mask[-1]:
        ends = np.concatenate((ends, [len(mask)]))
    segments = []
    for s, e in zip(starts, ends):
        duration = time[e - 1] - time[s]
        if duration >= min_duration:
            segments.append((s, e))
    return segments


def first_order(t, K, tau):
    # Model y(t) = K * (1 - exp(-t/tau)), t >= 0 (assumes baseline already removed)
    return K * (1.0 - np.exp(-t / tau))


def fit_segment(time, pitch, joy, start, end):
    t = time[start:end]
    y = pitch[start:end]
    u = joy[start:end]

    # normalize time to start at 0
    t0 = t[0]
    t_norm = t - t0

    # baseline y0 is first sample
    y0 = y[0]
    y_rel = y - y0

    # estimate step amplitude from joystick (use mean over segment)
    u_step = np.mean(u)
    # avoid division by zero
    if abs(u_step) < 1e-3:
        return None

    # Fit y_rel = K*u_step * (1 - exp(-t/tau)) -> divide y_rel by u_step to fit K_per_cmd
    y_fit_target = y_rel / u_step

    # initial guesses: try a few sensible starting points for robustness
    K_guess_candidates = []
    if len(y_fit_target) > 0:
        K_guess_candidates.append(float(y_fit_target[-1]))
        K_guess_candidates.append(float(np.median(y_fit_target)))
    K_guess_candidates += [0.1, 0.5, 1.0]

    duration = t_norm[-1] - t_norm[0] if len(t_norm) > 1 else 1.0
    tau_guess_candidates = [max(0.05, duration / 10.0), max(0.1, duration / 5.0), max(0.5, duration / 2.0), 1.0, 2.0]

    best = None
    best_r2 = -np.inf
    # bounds for curve_fit
    lower_bounds = [-100.0, 0.0001]
    upper_bounds = [100.0, 1000.0]

    for K_init in K_guess_candidates:
        for tau_init in tau_guess_candidates:
            # ensure initial guess inside bounds
            K0 = float(np.clip(K_init, lower_bounds[0] + 1e-6, upper_bounds[0] - 1e-6))
            tau0 = float(np.clip(tau_init, lower_bounds[1] + 1e-6, upper_bounds[1] - 1e-6))
            try:
                popt, pcov = curve_fit(first_order, t_norm, y_fit_target, p0=[K0, tau0], bounds=(lower_bounds, upper_bounds), maxfev=20000)
                K_fit, tau_fit = popt
                # compute predicted (relative, normalized) and R2
                y_pred_rel_norm = first_order(t_norm, K_fit, tau_fit)
                y_pred_rel = y_pred_rel_norm * u_step
                ss_res = np.sum((y_rel - y_pred_rel) ** 2)
                ss_tot = np.sum((y_rel - np.mean(y_rel)) ** 2)
                r2 = 1 - (ss_res / ss_tot) if ss_tot > 0 else 0.0

                if r2 > best_r2:
                    best_r2 = r2
                    best = {
                        'K_fit': K_fit,
                        'tau_fit': tau_fit,
                        'r2': r2,
                        'y_pred': y_pred_rel + y0,
                    }
            except Exception:
                # try next initial guess quietly
                continue

    if best is None:
        print(f"  Fit failed for segment {start}-{end}: no convergent fit found")
        return None

    # build result from best fit
    K_fit = best['K_fit']
    tau_fit = best['tau_fit']
    y_pred = best['y_pred']
    r2 = best['r2']

    result = {
        'K_per_cmd': float(K_fit),            # deg per unit command
        'tau': float(tau_fit),
        'y0': float(y0),
        'y_final': float(y0 + K_fit * u_step),
        'u_step': float(u_step),
        'r2': float(r2),
        't0': float(t0),
        't_norm': t_norm,
        'y_actual': y,
        'y_pred': y_pred,
    }
    return result


def pooled_fit(all_t_norms, all_y_norms):
    # all_t_norms and all_y_norms are concatenated arrays
    try:
        popt, pcov = curve_fit(first_order, all_t_norms, all_y_norms, p0=[0.5, 1.0], bounds=([-50, 0.001], [50, 100.0]), maxfev=20000)
        K_pool, tau_pool = popt
        return K_pool, tau_pool
    except Exception as e:
        print(f"Pooled fit failed: {e}")
        return None, None


def main():
    parser = argparse.ArgumentParser(description='Compute pitch PID study (K and tau)')
    parser.add_argument('bag_path', type=str, help='Path to bag file or directory')
    parser.add_argument('--threshold', type=float, default=0.8, help='Joystick magnitude threshold')
    parser.add_argument('--min-duration', type=float, default=1.0, help='Minimum segment duration (s)')
    parser.add_argument('--min-depth-change', type=float, default=0.2, help='Minimum depth change (m) to keep a segment')
    parser.add_argument('--min-u-step', type=float, default=0.8, help='Minimum mean joystick amplitude to accept a segment')
    parser.add_argument('--min-r2-pitch', type=float, default=0.0, help='Minimum R2 for pitch fit to accept a segment')
    parser.add_argument('--min-r2-depth', type=float, default=0.0, help='Minimum R2 for depth fit to accept a segment (if depth present)')
    parser.add_argument('--output-dir', type=str, default=None, help='Override output directory')

    args = parser.parse_args()

    df = extract_pitch_data(args.bag_path)
    if df is None:
        print('Failed to extract data from bag')
        return 1

    time = df['Time'].values
    pitch = df['Pitch_deg'].values
    joy = df['Joy_Pitch'].values

    segments = find_segments(time, joy, threshold=args.threshold, min_duration=args.min_duration)
    if not segments:
        print('No joystick step segments found')
        return 1

    # output folder
    bag_path = args.bag_path
    if args.output_dir:
        out_dir = os.path.abspath(args.output_dir)
    else:
        bag_dir = os.path.dirname(os.path.abspath(bag_path)) if os.path.isfile(bag_path) else os.path.abspath(bag_path)
        out_dir = os.path.join(bag_dir, 'pitch viz', 'study')
    os.makedirs(out_dir, exist_ok=True)

    # if depth present, filter by depth change
    has_depth = 'Depth_m' in df.columns and not df['Depth_m'].isna().all()
    kept = []
    for s, e in segments:
        if has_depth:
            depth = df['Depth_m'].values
            depth_change = depth[e - 1] - depth[s]
            if abs(depth_change) < args.min_depth_change:
                continue
        kept.append((s, e))

    if not kept:
        print('No segments remain after depth-change filtering')
        return 1

    results = []
    all_t_norms = np.array([])
    all_y_norms = np.array([])
    # arrays for pooled depth fit (depth normalized by pitch change -> m/deg)
    all_t_norms_depth = np.array([])
    all_z_norms = np.array([])
    # keep per-segment lists so we can filter accepted segments later
    segment_t_norms_list = []
    segment_y_norms_list = []
    segment_t_norms_depth_list = []
    segment_z_norms_list = []

    summary_rows = []

    for i, (s, e) in enumerate(kept, start=1):
        seg_time = time[s:e]
        seg_pitch = pitch[s:e]
        seg_joy = joy[s:e]

        res = fit_segment(time, pitch, joy, s, e)
        if res is None:
            continue

        # store summary
        seg_duration = seg_time[-1] - seg_time[0]
        depth_change = None
        if has_depth:
            depth_change = float(df['Depth_m'].values[e - 1] - df['Depth_m'].values[s])

        summary_rows.append({
            'segment': i,
            'start_time': float(res['t0']),
            'end_time': float(seg_time[-1]),
            'duration': float(seg_duration),
            'u_step': float(res['u_step']),
            'K_per_cmd_deg_per_cmd': float(res['K_per_cmd']),
            'tau_s': float(res['tau']),
            'R2': float(res['r2']),
            'depth_change_m': depth_change,
        })

        # save plot for segment: data + fit
        fig, ax = plt.subplots(1, 1, figsize=(8, 4), constrained_layout=True)
        t = res['t_norm'] + res['t0']
        ax.plot(t, res['y_actual'], 'b-', label='Pitch (deg)')
        ax.plot(t, res['y_pred'], 'r--', label='Fit')
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Pitch (deg)')
        ax.set_title(f'Segment {i}: K={res["K_per_cmd"]:.3f} deg/cmd, tau={res["tau"]:.3f}s, R2={res["r2"]:.3f}')
        ax.legend()
        seg_png = os.path.join(out_dir, f'segment_{i:02d}_fit.png')
        plt.savefig(seg_png, dpi=200, bbox_inches='tight')
        plt.close(fig)

        # accumulate normalized data for pooled fit: y_rel / u_step
        t_norm = res['t_norm']
        y_rel = res['y_actual'] - res['y0']
        y_norm = y_rel / res['u_step']

        # store per-segment normalized arrays for later filtering
        segment_t_norms_list.append(t_norm)
        segment_y_norms_list.append(y_norm)

        # append to global concatenated arrays as well
        all_t_norms = np.concatenate([all_t_norms, t_norm]) if all_t_norms.size else t_norm.copy()
        all_y_norms = np.concatenate([all_y_norms, y_norm]) if all_y_norms.size else y_norm.copy()

        results.append(res)
        # per-segment depth-vs-pitch fit (if depth exists)
        if has_depth:
            depth_seg = df['Depth_m'].values[s:e]
            pitch_seg = seg_pitch
            pitch_change = float(pitch_seg[-1] - pitch_seg[0])
            if abs(pitch_change) > 1e-3:
                depth_rel = depth_seg - depth_seg[0]
                z_norm = depth_rel / pitch_change
                # store per-segment depth-normalized arrays for later filtering/pooling
                segment_t_norms_depth_list.append(t_norm)
                segment_z_norms_list.append(z_norm)
                # accumulate for global pooled depth arrays as well
                all_t_norms_depth = np.concatenate([all_t_norms_depth, t_norm]) if all_t_norms_depth.size else t_norm.copy()
                all_z_norms = np.concatenate([all_z_norms, z_norm]) if all_z_norms.size else z_norm.copy()
                # try per-segment fit
                try:
                    popt_z, _ = curve_fit(first_order, t_norm, z_norm, p0=[float(z_norm[-1]) if len(z_norm)>0 else 0.1, max(0.1, (t_norm[-1]-t_norm[0])/5.0)], bounds=([-100.0, 0.0001],[100.0,1000.0]), maxfev=20000)
                    Kz_fit, tau_z_fit = popt_z
                    z_pred = first_order(t_norm, Kz_fit, tau_z_fit)
                    ss_res_z = np.sum((z_norm - z_pred)**2)
                    ss_tot_z = np.sum((z_norm - np.mean(z_norm))**2)
                    r2_z = 1 - (ss_res_z / ss_tot_z) if ss_tot_z>0 else 0.0
                except Exception:
                    Kz_fit, tau_z_fit, r2_z = np.nan, np.nan, np.nan
            else:
                Kz_fit, tau_z_fit, r2_z = np.nan, np.nan, np.nan
            # update last summary row with depth-fit results
            summary_rows[-1].update({
                'Kz_m_per_deg': Kz_fit,
                'tau_z_s': tau_z_fit,
                'R2_depth': r2_z,
            })
        else:
            # keep alignment for segment lists when no depth
            segment_t_norms_depth_list.append(np.array([]))
            segment_z_norms_list.append(np.array([]))

    if not results:
        print('No successful fits')
        return 1

    # Apply automatic rejection rules based on user thresholds
    summary_df = pd.DataFrame(summary_rows)
    # Add helper column for u_step and R2 from results list to summary_df (already present)
    # Acceptance criteria
    min_u = args.min_u_step
    min_r2_p = args.min_r2_pitch
    min_r2_z = args.min_r2_depth

    # Build boolean mask: check u_step and pitch R2
    accepted_mask = (summary_df['u_step'].abs() >= min_u) & (summary_df['R2'] >= min_r2_p)
    if has_depth:
        # require depth R2 if depth present
        accepted_mask = accepted_mask & (summary_df['R2_depth'].fillna(-np.inf) >= min_r2_z)

    rejected_indices = summary_df.index[~accepted_mask].tolist()
    accepted_indices = summary_df.index[accepted_mask].tolist()

    # Rebuild pooled arrays from per-segment lists using accepted indices
    all_t_norms_filtered = np.array([])
    all_y_norms_filtered = np.array([])
    for idx in accepted_indices:
        tarr = segment_t_norms_list[idx]
        yarr = segment_y_norms_list[idx]
        if tarr.size:
            all_t_norms_filtered = np.concatenate([all_t_norms_filtered, tarr]) if all_t_norms_filtered.size else tarr.copy()
            all_y_norms_filtered = np.concatenate([all_y_norms_filtered, yarr]) if all_y_norms_filtered.size else yarr.copy()

    # pooled fit on filtered data
    K_pool, tau_pool = (None, None)
    if all_t_norms_filtered.size:
        K_pool, tau_pool = pooled_fit(all_t_norms_filtered, all_y_norms_filtered)
    else:
        print('No data left for pooled pitch fit after rejection')
    if K_pool is not None:
        # save pooled plot
        fig, ax = plt.subplots(1, 1, figsize=(8, 5), constrained_layout=True)
        # scatter normalized data (use filtered arrays if available)
        if all_t_norms_filtered.size:
            scatter_t = all_t_norms_filtered
            scatter_y = all_y_norms_filtered
        else:
            scatter_t = all_t_norms
            scatter_y = all_y_norms
        ax.scatter(scatter_t, scatter_y, s=8, alpha=0.6, label='Normalized data')
        t_plot = np.linspace(0, np.max(scatter_t) if scatter_t.size else 1.0, 200)
        ax.plot(t_plot, first_order(t_plot, K_pool, tau_pool), 'r--', label=f'Pooled fit K={K_pool:.3f}, tau={tau_pool:.3f}s')
        ax.set_xlabel('t (s)')
        ax.set_ylabel('Normalized pitch (deg per cmd)')
        ax.legend()
        pooled_png = os.path.join(out_dir, 'pooled_fit.png')
        plt.savefig(pooled_png, dpi=200, bbox_inches='tight')
        plt.close(fig)

    # pooled depth fit (if available) using accepted segments only
    Kz_pool, tau_z_pool = (None, None)
    if has_depth:
        # rebuild filtered depth arrays from per-segment depth lists
        all_t_norms_depth_filtered = np.array([])
        all_z_norms_filtered = np.array([])
        for idx in accepted_indices:
            tarr = segment_t_norms_depth_list[idx]
            zarr = segment_z_norms_list[idx]
            if tarr.size:
                all_t_norms_depth_filtered = np.concatenate([all_t_norms_depth_filtered, tarr]) if all_t_norms_depth_filtered.size else tarr.copy()
                all_z_norms_filtered = np.concatenate([all_z_norms_filtered, zarr]) if all_z_norms_filtered.size else zarr.copy()

        if all_t_norms_depth_filtered.size:
            try:
                popt_z_all, _ = curve_fit(first_order, all_t_norms_depth_filtered, all_z_norms_filtered, p0=[float(np.nanmedian(all_z_norms_filtered)), 1.0], bounds=([-100.0, 0.0001],[100.0,1000.0]), maxfev=20000)
                Kz_pool, tau_z_pool = popt_z_all
                # save pooled depth plot
                fig, ax = plt.subplots(1,1, figsize=(8,5), constrained_layout=True)
                ax.scatter(all_t_norms_depth_filtered, all_z_norms_filtered, s=8, alpha=0.6, label='Normalized depth data (m/deg)')
                t_plot = np.linspace(0, np.max(all_t_norms_depth_filtered), 200)
                ax.plot(t_plot, first_order(t_plot, Kz_pool, tau_z_pool), 'r--', label=f'Pooled depth fit Kz={Kz_pool:.4f} m/deg, tau_z={tau_z_pool:.3f}s')
                ax.set_xlabel('t (s)')
                ax.set_ylabel('Normalized depth (m per deg)')
                ax.legend()
                pooled_depth_png = os.path.join(out_dir, 'pooled_depth_fit.png')
                plt.savefig(pooled_depth_png, dpi=200, bbox_inches='tight')
                plt.close(fig)
            except Exception as e:
                print(f'Pooled depth fit failed: {e}')
        else:
            print('No depth data left for pooled depth fit after rejection')

    # save summary CSV with acceptance flags and rejection reasons
    summary_df = pd.DataFrame(summary_rows)
    rejection_reasons = []
    accepted_flags = []
    for idx, row in summary_df.iterrows():
        reason = ''
        if abs(row.get('u_step', 0.0)) < min_u:
            reason = 'low_u_step'
        elif row.get('R2', -9999.0) < min_r2_p:
            reason = 'low_r2_pitch'
        elif has_depth and (row.get('R2_depth', -9999.0) < min_r2_z or pd.isna(row.get('R2_depth'))):
            reason = 'low_r2_depth'
        accepted = (reason == '')
        accepted_flags.append(accepted)
        rejection_reasons.append(reason if not accepted else '')

    summary_df['accepted'] = accepted_flags
    summary_df['rejection_reason'] = rejection_reasons
    summary_csv = os.path.join(out_dir, 'study_summary.csv')
    summary_df.to_csv(summary_csv, index=False)

    # Save a short text report with pooled fit and statistics
    report_path = os.path.join(out_dir, 'study_report.txt')
    with open(report_path, 'w') as f:
        f.write('Pitch PID Study Report\n')
        f.write('=======================\n')
        f.write(f'Total segments analyzed: {len(summary_rows)}\n')
        if K_pool is not None:
            f.write(f'Pooled fit: K_per_cmd = {K_pool:.4f} deg/cmd, tau = {tau_pool:.4f} s\n')
        if Kz_pool is not None:
            f.write(f'Pooled depth fit: Kz = {Kz_pool:.4f} m/deg, tau_z = {tau_z_pool:.4f} s\n')
            if abs(Kz_pool) > 1e-6:
                Kff = 1.0 / Kz_pool
                f.write(f'Recommended static feedforward (pitch_set) = {Kff:.2f} deg per meter of depth error\n')
        f.write('\nPer-segment results:\n')
        f.write(summary_df.to_string(index=False))

    print(f'Study complete. Results saved to: {out_dir}')
    return 0


if __name__ == '__main__':
    exit(main())

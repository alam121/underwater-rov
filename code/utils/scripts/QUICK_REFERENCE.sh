#!/bin/bash
# Quick Reference - System ID Commands
# Copy-paste these commands for common analysis tasks

echo "============================================"
echo "System ID Tools - Quick Reference"
echo "============================================"
echo ""

# Inspect bag first
echo "0. INSPECT BAG TOPICS (see what's available)"
echo "   python3 ~/code_bases/system_id/inspect_bag_topics.py ~/ROSBAGS/rosbag_YYYYMMDD_HHMMSS"
echo ""

# Pitch Time Constant Analysis
echo "1. PITCH TIME CONSTANT ANALYSIS (recommended for lag compensator tuning)"
echo "   Now includes: Angular velocity (pitch rate) + Depth visualization!"
echo "   Basic usage:"
echo "   python3 ~/code_bases/system_id/analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_YYYYMMDD_HHMMSS"
echo ""
echo "   With custom output:"
echo "   python3 ~/code_bases/system_id/analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_YYYYMMDD_HHMMSS --output ./pitch_results"
echo ""
echo "   Adjust detection (longer steps, stricter threshold):"
echo "   python3 ~/code_bases/system_id/analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_YYYYMMDD_HHMMSS --min-duration 5.0 --threshold 0.9"
echo ""

# Simple Plotting
echo "2. QUICK PITCH PLOT (no analysis, just visualization)"
echo "   python3 ~/code_bases/system_id/plot_pitch_vs_joystick.py ~/ROSBAGS/rosbag_YYYYMMDD_HHMMSS"
echo ""

# Multi-axis System ID
echo "3. MULTI-AXIS SYSTEM ID (roll + pitch damping and authority)"
echo "   Step 1: Extract data"
echo "   python3 ~/code_bases/system_id/extract_and_align_data.py ~/ROSBAGS/rosbag_YYYYMMDD_HHMMSS"
echo ""
echo "   Step 2: Run system ID"
echo "   cd ~/ROSBAGS/rosbag_YYYYMMDD_HHMMSS"
echo "   python3 ~/code_bases/system_id/run_system_identification.py"
echo ""

# Finding latest bag
echo "4. FIND LATEST ROSBAG"
echo "   ls -lt ~/ROSBAGS/ | head -5"
echo ""

# View results
echo "5. VIEW RESULTS"
echo "   # View time constant summary"
echo "   cat ~/ROSBAGS/rosbag_YYYYMMDD_HHMMSS/pitch_analysis/time_constant_summary.txt"
echo ""
echo "   # Open plots"
echo "   eog ~/ROSBAGS/rosbag_YYYYMMDD_HHMMSS/pitch_analysis/*.png &"
echo ""

echo "============================================"
echo "Tip: Replace 'rosbag_YYYYMMDD_HHMMSS' with your actual bag directory name"
echo "============================================"

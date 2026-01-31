"""
Drone Telemetry Analyzer
========================
Analyzes roll/pitch/yaw error vs throttle, performs FFT for vibration analysis,
and provides insights for PID tuning.

Usage:
    python throttle-error.py <csv_file> [--start TIME_MS] [--end TIME_MS]
    
Example:
    python throttle-error.py "E:\School_log\stm32\icm20602\telemetry_2026-01-28T06-33-30-393Z.csv" --throttle-min 20
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from scipy import signal
from scipy.fft import fft, fftfreq
import argparse
import sys
from pathlib import Path

# ======================== DATA LOADING ========================

def load_telemetry(csv_path):
    """Load telemetry CSV and compute errors."""
    df = pd.read_csv(csv_path)
    
    # Convert timestamp to relative time (seconds from start)
    df['time_s'] = (df['timestamp_ms'] - df['timestamp_ms'].iloc[0]) / 1000.0
    
    # Compute errors (desired - measured)
    df['error_roll'] = df['target_roll'] - df['roll']
    df['error_pitch'] = df['target_pitch'] - df['pitch']
    df['error_yaw'] = df['target_yaw'] - df['yaw']
    
    # Yaw wraparound fix
    df['error_yaw'] = df['error_yaw'].apply(lambda x: x - 360 if x > 180 else (x + 360 if x < -180 else x))
    
    # Combined error magnitude
    df['error_magnitude'] = np.sqrt(df['error_roll']**2 + df['error_pitch']**2)
    
    return df

def filter_timeframe(df, start_ms=None, end_ms=None):
    """Filter dataframe to specified time range (relative ms from start)."""
    if start_ms is not None:
        df = df[df['time_s'] >= start_ms / 1000.0]
    if end_ms is not None:
        df = df[df['time_s'] <= end_ms / 1000.0]
    return df.reset_index(drop=True)

# ======================== ANALYSIS FUNCTIONS ========================

def analyze_steady_state(df, throttle_threshold=10.0):
    """Analyze steady-state error when throttle is above threshold."""
    steady = df[df['throttle'] >= throttle_threshold]
    if len(steady) < 10:
        return None
    
    stats = {
        'roll': {
            'mean': steady['error_roll'].mean(),
            'std': steady['error_roll'].std(),
            'max': steady['error_roll'].abs().max(),
            'rms': np.sqrt((steady['error_roll']**2).mean())
        },
        'pitch': {
            'mean': steady['error_pitch'].mean(),
            'std': steady['error_pitch'].std(),
            'max': steady['error_pitch'].abs().max(),
            'rms': np.sqrt((steady['error_pitch']**2).mean())
        },
        'yaw': {
            'mean': steady['error_yaw'].mean(),
            'std': steady['error_yaw'].std(),
            'max': steady['error_yaw'].abs().max(),
            'rms': np.sqrt((steady['error_yaw']**2).mean())
        }
    }
    return stats

def compute_fft(signal_data, sample_rate):
    """Compute FFT of signal."""
    n = len(signal_data)
    if n < 8:
        return None, None
    
    # Remove DC offset
    signal_centered = signal_data - np.mean(signal_data)
    
    # Apply Hanning window to reduce spectral leakage
    window = np.hanning(n)
    windowed = signal_centered * window
    
    # Compute FFT
    yf = fft(windowed)
    xf = fftfreq(n, 1/sample_rate)[:n//2]
    magnitude = 2.0/n * np.abs(yf[0:n//2])
    
    return xf, magnitude

def estimate_sample_rate(df):
    """Estimate sample rate from timestamps."""
    dt = df['time_s'].diff().dropna()
    dt_positive = dt[dt > 0]
    if len(dt_positive) > 0:
        return 1.0 / dt_positive.median()
    return 50.0  # Default 50 Hz

def find_dominant_frequencies(freqs, magnitudes, n_peaks=5, min_freq=0.5):
    """Find dominant frequencies in FFT."""
    if freqs is None or len(freqs) < 10:
        return []
    
    # Filter out very low frequencies (DC-ish)
    mask = freqs >= min_freq
    freqs_filtered = freqs[mask]
    mags_filtered = magnitudes[mask]
    
    if len(mags_filtered) < 3:
        return []
    
    # Find peaks
    peaks, properties = signal.find_peaks(mags_filtered, height=np.max(mags_filtered)*0.1)
    
    if len(peaks) == 0:
        return []
    
    # Sort by magnitude
    peak_mags = mags_filtered[peaks]
    sorted_idx = np.argsort(peak_mags)[::-1][:n_peaks]
    
    result = []
    for idx in sorted_idx:
        peak_idx = peaks[idx]
        result.append({
            'freq': freqs_filtered[peak_idx],
            'magnitude': mags_filtered[peak_idx]
        })
    
    return result

def analyze_transient(df, throttle_change_threshold=2.0):
    """Detect and analyze transient responses (when throttle changes rapidly)."""
    df['throttle_diff'] = df['throttle'].diff().abs()
    transients = df[df['throttle_diff'] > throttle_change_threshold]
    
    if len(transients) < 2:
        return None
    
    # Find overshoot in error after throttle changes
    analysis = {
        'n_transients': len(transients),
        'max_roll_overshoot': df['error_roll'].abs().max(),
        'max_pitch_overshoot': df['error_pitch'].abs().max(),
        'settling_estimate': 'Check plots for visual settling time'
    }
    return analysis

# ======================== PLOTTING ========================

def plot_comprehensive_analysis(df, output_prefix="analysis"):
    """Generate comprehensive analysis plots."""
    
    fig = plt.figure(figsize=(16, 14))
    fig.suptitle('Drone Telemetry Analysis', fontsize=14, fontweight='bold')
    
    # ---- Plot 1: Error vs Time (zoomed) ----
    ax1 = fig.add_subplot(3, 2, 1)
    ax1.plot(df['time_s'], df['error_roll'], 'r-', label='Roll Error', alpha=0.8, linewidth=0.8)
    ax1.plot(df['time_s'], df['error_pitch'], 'g-', label='Pitch Error', alpha=0.8, linewidth=0.8)
    ax1.axhline(y=0, color='k', linestyle='--', alpha=0.3)
    
    # Mark peak errors
    roll_peak_idx = df['error_roll'].abs().idxmax()
    pitch_peak_idx = df['error_pitch'].abs().idxmax()
    ax1.scatter([df.loc[roll_peak_idx, 'time_s']], [df.loc[roll_peak_idx, 'error_roll']], 
                c='red', s=100, marker='v', zorder=5, label=f'Roll Peak: {df.loc[roll_peak_idx, "error_roll"]:.2f}°')
    ax1.scatter([df.loc[pitch_peak_idx, 'time_s']], [df.loc[pitch_peak_idx, 'error_pitch']], 
                c='green', s=100, marker='v', zorder=5, label=f'Pitch Peak: {df.loc[pitch_peak_idx, "error_pitch"]:.2f}°')
    
    ax1.set_xlabel('Time (s)')
    ax1.set_ylabel('Error (degrees)')
    ax1.set_title('Roll/Pitch Error vs Time')
    ax1.legend(loc='upper right', fontsize=8)
    ax1.grid(True, alpha=0.3)
    
    # ---- Plot 2: Error vs Throttle ----
    ax2 = fig.add_subplot(3, 2, 2)
    scatter1 = ax2.scatter(df['throttle'], df['error_roll'], c=df['time_s'], cmap='Reds', 
                           alpha=0.6, s=10, label='Roll')
    scatter2 = ax2.scatter(df['throttle'], df['error_pitch'], c=df['time_s'], cmap='Greens', 
                           alpha=0.6, s=10, label='Pitch')
    ax2.axhline(y=0, color='k', linestyle='--', alpha=0.3)
    
    # Add trend lines
    if len(df) > 10:
        z_roll = np.polyfit(df['throttle'], df['error_roll'], 1)
        z_pitch = np.polyfit(df['throttle'], df['error_pitch'], 1)
        throttle_range = np.linspace(df['throttle'].min(), df['throttle'].max(), 100)
        ax2.plot(throttle_range, np.polyval(z_roll, throttle_range), 'r--', 
                 linewidth=2, label=f'Roll (slope={z_roll[0]:.3f})')
        ax2.plot(throttle_range, np.polyval(z_pitch, throttle_range), 'g--', 
                 linewidth=2, label=f'Pitch (slope={z_pitch[0]:.3f})')
    
    ax2.set_xlabel('Throttle (%)')
    ax2.set_ylabel('Error (degrees)')
    ax2.set_title('Error vs Throttle (color = time)')
    ax2.legend(loc='upper right', fontsize=8)
    ax2.grid(True, alpha=0.3)
    
    # ---- Plot 3: Throttle and Error Magnitude vs Time ----
    ax3 = fig.add_subplot(3, 2, 3)
    ax3_twin = ax3.twinx()
    
    line1, = ax3.plot(df['time_s'], df['throttle'], 'b-', label='Throttle', linewidth=1.5)
    line2, = ax3_twin.plot(df['time_s'], df['error_magnitude'], 'r-', label='Error Magnitude', 
                           alpha=0.7, linewidth=1)
    
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Throttle (%)', color='blue')
    ax3_twin.set_ylabel('Error Magnitude (degrees)', color='red')
    ax3.set_title('Throttle & Combined Error vs Time')
    ax3.legend([line1, line2], ['Throttle', 'Error Magnitude'], loc='upper right')
    ax3.grid(True, alpha=0.3)
    
    # ---- Plot 4: FFT Analysis ----
    ax4 = fig.add_subplot(3, 2, 4)
    
    sample_rate = estimate_sample_rate(df)
    print(f"Estimated sample rate: {sample_rate:.1f} Hz")
    
    # FFT for roll error
    freqs_roll, mag_roll = compute_fft(df['error_roll'].values, sample_rate)
    freqs_pitch, mag_pitch = compute_fft(df['error_pitch'].values, sample_rate)
    
    if freqs_roll is not None:
        ax4.semilogy(freqs_roll, mag_roll, 'r-', label='Roll Error', alpha=0.8)
        ax4.semilogy(freqs_pitch, mag_pitch, 'g-', label='Pitch Error', alpha=0.8)
        
        # Mark dominant frequencies
        dom_freqs_roll = find_dominant_frequencies(freqs_roll, mag_roll)
        dom_freqs_pitch = find_dominant_frequencies(freqs_pitch, mag_pitch)
        
        for peak in dom_freqs_roll[:3]:
            ax4.axvline(x=peak['freq'], color='r', linestyle=':', alpha=0.5)
            ax4.annotate(f"{peak['freq']:.1f}Hz", xy=(peak['freq'], peak['magnitude']),
                        fontsize=8, color='red')
        
        ax4.set_xlabel('Frequency (Hz)')
        ax4.set_ylabel('Magnitude (log scale)')
        ax4.set_title(f'FFT of Error Signal (Sample Rate ≈ {sample_rate:.0f} Hz)')
        ax4.legend()
        ax4.grid(True, alpha=0.3)
        ax4.set_xlim([0, min(sample_rate/2, 50)])  # Nyquist limit or 50Hz
    
    # ---- Plot 5: Yaw Error Analysis ----
    ax5 = fig.add_subplot(3, 2, 5)
    ax5.plot(df['time_s'], df['yaw'], 'b-', label='Measured Yaw', alpha=0.8)
    ax5.plot(df['time_s'], df['target_yaw'], 'b--', label='Target Yaw', alpha=0.5)
    ax5.fill_between(df['time_s'], df['yaw'], df['target_yaw'], alpha=0.2, color='blue')
    ax5.set_xlabel('Time (s)')
    ax5.set_ylabel('Yaw (degrees)')
    ax5.set_title('Yaw Tracking')
    ax5.legend()
    ax5.grid(True, alpha=0.3)
    
    # ---- Plot 6: Error Distribution (Histogram) ----
    ax6 = fig.add_subplot(3, 2, 6)
    ax6.hist(df['error_roll'], bins=50, alpha=0.6, color='red', label='Roll Error', density=True)
    ax6.hist(df['error_pitch'], bins=50, alpha=0.6, color='green', label='Pitch Error', density=True)
    ax6.axvline(x=0, color='k', linestyle='--', alpha=0.5)
    ax6.axvline(x=df['error_roll'].mean(), color='red', linestyle='-', alpha=0.8, 
                label=f'Roll Mean: {df["error_roll"].mean():.2f}°')
    ax6.axvline(x=df['error_pitch'].mean(), color='green', linestyle='-', alpha=0.8,
                label=f'Pitch Mean: {df["error_pitch"].mean():.2f}°')
    ax6.set_xlabel('Error (degrees)')
    ax6.set_ylabel('Density')
    ax6.set_title('Error Distribution')
    ax6.legend(fontsize=8)
    ax6.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.savefig(f'{output_prefix}_plots.png', dpi=150)
    plt.show()
    
    return fig

def plot_pid_tuning_insight(df):
    """Generate plots specifically for PID tuning insights."""
    
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle('PID Tuning Insights', fontsize=14, fontweight='bold')
    
    # ---- Cross-correlation: Does roll affect pitch? ----
    ax1 = axes[0, 0]
    correlation = np.correlate(df['error_roll'] - df['error_roll'].mean(),
                               df['error_pitch'] - df['error_pitch'].mean(), mode='full')
    correlation = correlation / (len(df) * df['error_roll'].std() * df['error_pitch'].std())
    lags = np.arange(-len(df)+1, len(df))
    
    # Plot only center portion
    center = len(df) - 1
    window = min(100, len(df)//2)
    ax1.plot(lags[center-window:center+window], correlation[center-window:center+window])
    ax1.axhline(y=0, color='k', linestyle='--', alpha=0.3)
    ax1.axvline(x=0, color='r', linestyle='--', alpha=0.3)
    ax1.set_xlabel('Lag (samples)')
    ax1.set_ylabel('Cross-correlation')
    ax1.set_title('Roll-Pitch Cross-Correlation\n(High value = axes coupled)')
    ax1.grid(True, alpha=0.3)
    
    # ---- Error rate (derivative) ----
    ax2 = axes[0, 1]
    dt = df['time_s'].diff()
    error_rate_roll = df['error_roll'].diff() / dt
    error_rate_pitch = df['error_pitch'].diff() / dt
    
    ax2.plot(df['time_s'][1:], error_rate_roll[1:], 'r-', alpha=0.6, label='Roll d(error)/dt')
    ax2.plot(df['time_s'][1:], error_rate_pitch[1:], 'g-', alpha=0.6, label='Pitch d(error)/dt')
    ax2.axhline(y=0, color='k', linestyle='--', alpha=0.3)
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Error Rate (deg/s)')
    ax2.set_title('Error Rate (for D-term tuning)\nHigh oscillation = reduce D or increase filter')
    ax2.legend()
    ax2.grid(True, alpha=0.3)
    ax2.set_ylim([-50, 50])  # Clip for visibility
    
    # ---- Cumulative error (integral) ----
    ax3 = axes[1, 0]
    cumulative_roll = np.cumsum(df['error_roll']) * dt.median()
    cumulative_pitch = np.cumsum(df['error_pitch']) * dt.median()
    
    ax3.plot(df['time_s'], cumulative_roll, 'r-', label='Roll ∫error dt')
    ax3.plot(df['time_s'], cumulative_pitch, 'g-', label='Pitch ∫error dt')
    ax3.axhline(y=0, color='k', linestyle='--', alpha=0.3)
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Cumulative Error (deg·s)')
    ax3.set_title('Cumulative Error (I-term insight)\nDrift = increase Ki, Windup = decrease Ki')
    ax3.legend()
    ax3.grid(True, alpha=0.3)
    
    # ---- Phase plot: Error vs Error Rate ----
    ax4 = axes[1, 1]
    ax4.scatter(df['error_roll'][1:], error_rate_roll[1:], c=df['time_s'][1:], 
                cmap='Reds', alpha=0.5, s=5, label='Roll')
    ax4.scatter(df['error_pitch'][1:], error_rate_pitch[1:], c=df['time_s'][1:], 
                cmap='Greens', alpha=0.5, s=5, label='Pitch')
    ax4.axhline(y=0, color='k', linestyle='--', alpha=0.3)
    ax4.axvline(x=0, color='k', linestyle='--', alpha=0.3)
    ax4.set_xlabel('Error (degrees)')
    ax4.set_ylabel('Error Rate (deg/s)')
    ax4.set_title('Phase Portrait\nSpiral in = stable, Spiral out = unstable')
    ax4.set_xlim([-5, 5])
    ax4.set_ylim([-50, 50])
    ax4.legend()
    ax4.grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.savefig('pid_tuning_insight.png', dpi=150)
    plt.show()
    
    return fig

# ======================== DIAGNOSIS ========================

def print_diagnosis(df, stats):
    """Print diagnostic summary and recommendations."""
    
    print("\n" + "="*70)
    print("                    TELEMETRY ANALYSIS REPORT")
    print("="*70)
    
    # Basic info
    print(f"\n📊 DATA SUMMARY:")
    print(f"   Duration: {df['time_s'].max():.2f} seconds")
    print(f"   Samples: {len(df)}")
    print(f"   Sample rate: {estimate_sample_rate(df):.1f} Hz")
    print(f"   Throttle range: {df['throttle'].min():.1f}% - {df['throttle'].max():.1f}%")
    
    # Steady-state analysis
    if stats:
        print(f"\n📈 STEADY-STATE ERROR (throttle > 10%):")
        print(f"   {'Axis':<8} {'Mean':>10} {'Std':>10} {'RMS':>10} {'Max':>10}")
        print(f"   {'-'*48}")
        for axis in ['roll', 'pitch', 'yaw']:
            s = stats[axis]
            print(f"   {axis:<8} {s['mean']:>10.3f}° {s['std']:>10.3f}° {s['rms']:>10.3f}° {s['max']:>10.3f}°")
    
    # FFT findings
    sample_rate = estimate_sample_rate(df)
    freqs_roll, mag_roll = compute_fft(df['error_roll'].values, sample_rate)
    if freqs_roll is not None:
        dom_freqs = find_dominant_frequencies(freqs_roll, mag_roll)
        if dom_freqs:
            print(f"\n🔊 DOMINANT FREQUENCIES IN ROLL ERROR:")
            for i, peak in enumerate(dom_freqs[:5]):
                print(f"   {i+1}. {peak['freq']:.1f} Hz (magnitude: {peak['magnitude']:.4f})")
    
    # Diagnose issues
    print(f"\n🔍 DIAGNOSIS:")
    issues = []
    recommendations = []
    
    if stats:
        # Check for bias (non-zero mean error)
        if abs(stats['roll']['mean']) > 0.5:
            issues.append(f"Roll bias: {stats['roll']['mean']:.2f}° mean error")
            recommendations.append("→ Check IMU calibration or increase Roll Ki")
        
        if abs(stats['pitch']['mean']) > 0.5:
            issues.append(f"Pitch bias: {stats['pitch']['mean']:.2f}° mean error")
            recommendations.append("→ Check IMU calibration or CG balance, increase Pitch Ki")
        
        # Check for oscillation (high std relative to mean)
        if stats['roll']['std'] > 1.0:
            issues.append(f"Roll oscillation: std = {stats['roll']['std']:.2f}°")
            recommendations.append("→ Reduce Roll Kp/Kd or increase D-term filter")
        
        if stats['pitch']['std'] > 1.0:
            issues.append(f"Pitch oscillation: std = {stats['pitch']['std']:.2f}°")
            recommendations.append("→ Reduce Pitch Kp/Kd or increase D-term filter")
        
        # Check for yaw drift
        yaw_drift = df['yaw'].iloc[-1] - df['yaw'].iloc[0]
        if abs(yaw_drift) > 20:
            issues.append(f"Significant yaw drift: {yaw_drift:.1f}° over {df['time_s'].max():.1f}s")
            recommendations.append("→ Increase Yaw Ki or check for motor/prop imbalance")
    
    # Check throttle-error correlation
    throttle_roll_corr = df['throttle'].corr(df['error_roll'].abs())
    throttle_pitch_corr = df['throttle'].corr(df['error_pitch'].abs())
    
    if abs(throttle_roll_corr) > 0.3:
        issues.append(f"Roll error correlates with throttle (r={throttle_roll_corr:.2f})")
        recommendations.append("→ May indicate thrust imbalance or vibration at high RPM")
    
    if abs(throttle_pitch_corr) > 0.3:
        issues.append(f"Pitch error correlates with throttle (r={throttle_pitch_corr:.2f})")
        recommendations.append("→ Check CG position (forward/backward bias)")
    
    # Check for vibration (high frequency content)
    if freqs_roll is not None:
        dom_freqs = find_dominant_frequencies(freqs_roll, mag_roll, min_freq=10)
        if dom_freqs and dom_freqs[0]['freq'] > 15:
            issues.append(f"High-frequency vibration detected at {dom_freqs[0]['freq']:.1f} Hz")
            recommendations.append("→ Check prop balance, motor mounts, or add IMU damping")
    
    if not issues:
        print("   ✅ No major issues detected!")
    else:
        for issue in issues:
            print(f"   ⚠️  {issue}")
    
    if recommendations:
        print(f"\n💡 RECOMMENDATIONS:")
        for rec in recommendations:
            print(f"   {rec}")
    
    # PID tuning guidance
    print(f"\n🎛️  PID TUNING GUIDE:")
    print(f"   Current behavior analysis:")
    
    # Analyze error behavior
    if stats:
        if stats['roll']['rms'] < 1.0 and stats['pitch']['rms'] < 1.0:
            print(f"   ✓ RMS error is good (<1°). Fine-tuning possible.")
        else:
            print(f"   ✗ RMS error is high. Focus on reducing oscillation first.")
        
        # Estimate if P, I, or D needs adjustment
        roll_mean_err = stats['roll']['mean']
        roll_std = stats['roll']['std']
        
        if abs(roll_mean_err) > roll_std:
            print(f"   → Steady-state error dominates: INCREASE Ki")
        elif roll_std > abs(roll_mean_err) * 2:
            print(f"   → Oscillation dominates: DECREASE Kp or Kd")
        else:
            print(f"   → Balanced error profile. Try small adjustments.")
    
    print("\n" + "="*70)

# ======================== MAIN ========================

def main():
    parser = argparse.ArgumentParser(description='Drone Telemetry Analyzer')
    parser.add_argument('csv_file', help='Path to telemetry CSV file')
    parser.add_argument('--start', type=int, default=None, 
                        help='Start time in ms (relative to first sample)')
    parser.add_argument('--end', type=int, default=None,
                        help='End time in ms (relative to first sample)')
    parser.add_argument('--throttle-min', type=float, default=10.0,
                        help='Minimum throttle for steady-state analysis (default: 10%%)')
    
    args = parser.parse_args()
    
    # Load data
    print(f"Loading {args.csv_file}...")
    df = load_telemetry(args.csv_file)
    print(f"Loaded {len(df)} samples, duration: {df['time_s'].max():.2f}s")
    
    # Filter timeframe
    if args.start is not None or args.end is not None:
        df = filter_timeframe(df, args.start, args.end)
        print(f"Filtered to {len(df)} samples ({args.start or 0}ms - {args.end or 'end'}ms)")
    
    if len(df) < 10:
        print("ERROR: Not enough data points after filtering!")
        sys.exit(1)
    
    # Analyze
    stats = analyze_steady_state(df, args.throttle_min)
    
    # Print diagnosis
    print_diagnosis(df, stats)
    
    # Generate plots
    print("\nGenerating plots...")
    plot_comprehensive_analysis(df)
    plot_pid_tuning_insight(df)
    
    print("\n✅ Analysis complete! Check the generated PNG files.")

if __name__ == "__main__":
    main()

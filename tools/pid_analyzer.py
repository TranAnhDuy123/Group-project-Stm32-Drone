#!/usr/bin/env python3
"""
PID Oscillation Analyzer for Quadcopter Tuning
Analyzes telemetry data to identify:
1. High-frequency D-term oscillations (motor heating)
2. Low-frequency P-term oscillations (slow wobble)
3. I-term windup issues
4. Overall stability metrics
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from scipy import signal
from scipy.fft import fft, fftfreq
import sys
import os

def load_telemetry(filepath):
    """Load and preprocess telemetry CSV"""
    df = pd.read_csv(filepath)
    
    # Convert timestamp to relative seconds
    df['time_s'] = (df['timestamp_ms'] - df['timestamp_ms'].iloc[0]) / 1000.0
    
    # Calculate errors
    df['error_roll'] = df['target_roll'] - df['roll']
    df['error_pitch'] = df['target_pitch'] - df['pitch']
    df['error_yaw'] = df['target_yaw'] - df['yaw']
    
    # Calculate rates (numerical differentiation)
    dt = df['time_s'].diff().replace(0, np.nan).fillna(method='bfill')
    df['rate_roll'] = df['roll'].diff() / dt
    df['rate_pitch'] = df['pitch'].diff() / dt
    df['rate_yaw'] = df['yaw'].diff() / dt
    
    # Fill NaN
    df = df.fillna(0)
    
    return df

def analyze_oscillations(df, column, fs=50):
    """
    Analyze oscillations in a signal using FFT
    Returns dominant frequencies and their amplitudes
    """
    # Get signal
    sig = df[column].values
    
    # Remove DC offset
    sig = sig - np.mean(sig)
    
    # Resample to uniform sampling rate if needed
    time = df['time_s'].values
    if len(time) > 10:
        # Create uniform time base
        t_uniform = np.linspace(time[0], time[-1], len(time))
        sig_uniform = np.interp(t_uniform, time, sig)
        
        # Calculate actual sampling rate
        dt_avg = np.mean(np.diff(t_uniform))
        fs_actual = 1.0 / dt_avg if dt_avg > 0 else fs
    else:
        sig_uniform = sig
        fs_actual = fs
    
    # FFT
    n = len(sig_uniform)
    if n < 10:
        return [], [], 0
    
    yf = fft(sig_uniform)
    xf = fftfreq(n, 1/fs_actual)[:n//2]
    
    # Get magnitude spectrum
    magnitude = 2.0/n * np.abs(yf[0:n//2])
    
    # Find peaks
    peaks, properties = signal.find_peaks(magnitude, height=np.max(magnitude)*0.1, distance=2)
    
    if len(peaks) > 0:
        peak_freqs = xf[peaks]
        peak_mags = magnitude[peaks]
        # Sort by magnitude
        sorted_idx = np.argsort(peak_mags)[::-1]
        peak_freqs = peak_freqs[sorted_idx][:5]  # Top 5 peaks
        peak_mags = peak_mags[sorted_idx][:5]
    else:
        peak_freqs = []
        peak_mags = []
    
    return xf, magnitude, peak_freqs, peak_mags

def calculate_stability_metrics(df):
    """Calculate various stability metrics"""
    metrics = {}
    
    # Only analyze when throttle > 10%
    flight_df = df[df['throttle'] > 10].copy()
    
    if len(flight_df) < 10:
        print("Warning: Not enough flight data (throttle > 10%)")
        flight_df = df
    
    for axis in ['roll', 'pitch', 'yaw']:
        error_col = f'error_{axis}'
        
        # RMS Error
        metrics[f'{axis}_rms_error'] = np.sqrt(np.mean(flight_df[error_col]**2))
        
        # Max Error
        metrics[f'{axis}_max_error'] = np.max(np.abs(flight_df[error_col]))
        
        # Standard Deviation
        metrics[f'{axis}_std'] = np.std(flight_df[axis])
        
        # Oscillation count (zero crossings of error)
        error = flight_df[error_col].values
        zero_crossings = np.where(np.diff(np.signbit(error)))[0]
        duration = flight_df['time_s'].iloc[-1] - flight_df['time_s'].iloc[0]
        if duration > 0:
            metrics[f'{axis}_osc_freq_hz'] = len(zero_crossings) / (2 * duration)
        else:
            metrics[f'{axis}_osc_freq_hz'] = 0
    
    return metrics

def detect_d_term_noise(df):
    """
    Detect high-frequency noise that would cause D-term motor heating
    Returns frequency analysis focused on >10Hz range
    """
    results = {}
    
    for axis in ['roll', 'pitch']:
        rate_col = f'rate_{axis}'
        if rate_col not in df.columns:
            continue
            
        xf, mag, peak_freqs, peak_mags = analyze_oscillations(df, rate_col)
        
        if len(xf) == 0:
            continue
        
        # High frequency energy (>10Hz) vs Low frequency (<10Hz)
        hf_mask = xf > 10
        lf_mask = (xf > 0.5) & (xf <= 10)
        
        hf_energy = np.sum(mag[hf_mask]**2) if np.any(hf_mask) else 0
        lf_energy = np.sum(mag[lf_mask]**2) if np.any(lf_mask) else 0
        total_energy = hf_energy + lf_energy
        
        results[axis] = {
            'hf_energy_ratio': hf_energy / total_energy if total_energy > 0 else 0,
            'peak_freqs': peak_freqs,
            'peak_mags': peak_mags,
            'diagnosis': ''
        }
        
        # Diagnosis
        if results[axis]['hf_energy_ratio'] > 0.3:
            results[axis]['diagnosis'] = 'HIGH D-TERM NOISE - Reduce Kd or increase filter!'
        elif results[axis]['hf_energy_ratio'] > 0.15:
            results[axis]['diagnosis'] = 'Moderate D-term noise - Consider reducing Kd'
        else:
            results[axis]['diagnosis'] = 'D-term noise acceptable'
    
    return results

def plot_comprehensive_analysis(df, output_path='pid_analysis.png'):
    """Generate comprehensive analysis plots"""
    fig = plt.figure(figsize=(16, 12))
    
    # Only analyze flight data
    flight_mask = df['throttle'] > 10
    
    # 1. Attitude tracking
    ax1 = fig.add_subplot(3, 3, 1)
    ax1.plot(df['time_s'], df['roll'], 'b-', label='Roll', alpha=0.7)
    ax1.plot(df['time_s'], df['target_roll'], 'b--', label='Target Roll', alpha=0.5)
    ax1.plot(df['time_s'], df['pitch'], 'r-', label='Pitch', alpha=0.7)
    ax1.plot(df['time_s'], df['target_pitch'], 'r--', label='Target Pitch', alpha=0.5)
    ax1.set_xlabel('Time (s)')
    ax1.set_ylabel('Angle (deg)')
    ax1.set_title('Attitude Tracking')
    ax1.legend(loc='upper right', fontsize=8)
    ax1.grid(True, alpha=0.3)
    
    # 2. Error over time
    ax2 = fig.add_subplot(3, 3, 2)
    ax2.plot(df['time_s'], df['error_roll'], 'b-', label='Roll Error', alpha=0.7)
    ax2.plot(df['time_s'], df['error_pitch'], 'r-', label='Pitch Error', alpha=0.7)
    ax2.axhline(y=0, color='k', linestyle='-', alpha=0.3)
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Error (deg)')
    ax2.set_title('Tracking Error')
    ax2.legend(loc='upper right', fontsize=8)
    ax2.grid(True, alpha=0.3)
    
    # 3. Throttle
    ax3 = fig.add_subplot(3, 3, 3)
    ax3.plot(df['time_s'], df['throttle'], 'g-', label='Throttle %')
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Throttle %')
    ax3.set_title('Throttle Command')
    ax3.grid(True, alpha=0.3)
    
    # 4. Roll FFT
    ax4 = fig.add_subplot(3, 3, 4)
    xf, mag, peak_freqs, peak_mags = analyze_oscillations(df[flight_mask] if flight_mask.any() else df, 'roll')
    if len(xf) > 0:
        ax4.semilogy(xf, mag, 'b-')
        ax4.axvline(x=10, color='r', linestyle='--', alpha=0.5, label='D-term noise threshold')
        for pf, pm in zip(peak_freqs[:3], peak_mags[:3]):
            ax4.annotate(f'{pf:.1f}Hz', xy=(pf, pm), fontsize=8)
    ax4.set_xlabel('Frequency (Hz)')
    ax4.set_ylabel('Magnitude')
    ax4.set_title('Roll Angle FFT')
    ax4.set_xlim([0, 50])
    ax4.grid(True, alpha=0.3)
    
    # 5. Pitch FFT
    ax5 = fig.add_subplot(3, 3, 5)
    xf, mag, peak_freqs, peak_mags = analyze_oscillations(df[flight_mask] if flight_mask.any() else df, 'pitch')
    if len(xf) > 0:
        ax5.semilogy(xf, mag, 'r-')
        ax5.axvline(x=10, color='r', linestyle='--', alpha=0.5, label='D-term noise threshold')
        for pf, pm in zip(peak_freqs[:3], peak_mags[:3]):
            ax5.annotate(f'{pf:.1f}Hz', xy=(pf, pm), fontsize=8)
    ax5.set_xlabel('Frequency (Hz)')
    ax5.set_ylabel('Magnitude')
    ax5.set_title('Pitch Angle FFT')
    ax5.set_xlim([0, 50])
    ax5.grid(True, alpha=0.3)
    
    # 6. Rate FFT (critical for D-term noise)
    ax6 = fig.add_subplot(3, 3, 6)
    xf_r, mag_r, _, _ = analyze_oscillations(df[flight_mask] if flight_mask.any() else df, 'rate_roll')
    xf_p, mag_p, _, _ = analyze_oscillations(df[flight_mask] if flight_mask.any() else df, 'rate_pitch')
    if len(xf_r) > 0:
        ax6.semilogy(xf_r, mag_r, 'b-', label='Roll Rate', alpha=0.7)
    if len(xf_p) > 0:
        ax6.semilogy(xf_p, mag_p, 'r-', label='Pitch Rate', alpha=0.7)
    ax6.axvline(x=10, color='orange', linestyle='--', alpha=0.7, label='>10Hz = D-term noise')
    ax6.set_xlabel('Frequency (Hz)')
    ax6.set_ylabel('Magnitude')
    ax6.set_title('Rate FFT (D-term Input)')
    ax6.set_xlim([0, 50])
    ax6.legend(loc='upper right', fontsize=8)
    ax6.grid(True, alpha=0.3)
    
    # 7. Yaw
    ax7 = fig.add_subplot(3, 3, 7)
    ax7.plot(df['time_s'], df['yaw'], 'purple', label='Yaw', alpha=0.7)
    ax7.plot(df['time_s'], df['target_yaw'], 'purple', linestyle='--', label='Target Yaw', alpha=0.5)
    ax7.set_xlabel('Time (s)')
    ax7.set_ylabel('Yaw (deg)')
    ax7.set_title('Yaw Tracking')
    ax7.legend(loc='upper right', fontsize=8)
    ax7.grid(True, alpha=0.3)
    
    # 8. Error histogram
    ax8 = fig.add_subplot(3, 3, 8)
    flight_df = df[flight_mask] if flight_mask.any() else df
    ax8.hist(flight_df['error_roll'], bins=30, alpha=0.5, label='Roll Error', color='blue')
    ax8.hist(flight_df['error_pitch'], bins=30, alpha=0.5, label='Pitch Error', color='red')
    ax8.set_xlabel('Error (deg)')
    ax8.set_ylabel('Count')
    ax8.set_title('Error Distribution')
    ax8.legend(loc='upper right', fontsize=8)
    ax8.grid(True, alpha=0.3)
    
    # 9. Metrics text
    ax9 = fig.add_subplot(3, 3, 9)
    ax9.axis('off')
    
    metrics = calculate_stability_metrics(df)
    d_noise = detect_d_term_noise(df)
    
    text = "=== STABILITY METRICS ===\n\n"
    text += f"Roll RMS Error: {metrics.get('roll_rms_error', 0):.2f}°\n"
    text += f"Roll Max Error: {metrics.get('roll_max_error', 0):.2f}°\n"
    text += f"Roll Osc Freq: {metrics.get('roll_osc_freq_hz', 0):.2f} Hz\n\n"
    text += f"Pitch RMS Error: {metrics.get('pitch_rms_error', 0):.2f}°\n"
    text += f"Pitch Max Error: {metrics.get('pitch_max_error', 0):.2f}°\n"
    text += f"Pitch Osc Freq: {metrics.get('pitch_osc_freq_hz', 0):.2f} Hz\n\n"
    text += "=== D-TERM DIAGNOSIS ===\n\n"
    
    for axis in ['roll', 'pitch']:
        if axis in d_noise:
            text += f"{axis.upper()}: {d_noise[axis]['diagnosis']}\n"
            text += f"  HF Energy: {d_noise[axis]['hf_energy_ratio']*100:.1f}%\n"
    
    text += "\n=== RECOMMENDATIONS ===\n"
    
    # Generate recommendations
    recommendations = []
    
    roll_rms = metrics.get('roll_rms_error', 0)
    pitch_rms = metrics.get('pitch_rms_error', 0)
    
    if roll_rms > 5 or pitch_rms > 5:
        recommendations.append("• Increase Outer Kp (slow response)")
    
    roll_osc = metrics.get('roll_osc_freq_hz', 0)
    pitch_osc = metrics.get('pitch_osc_freq_hz', 0)
    
    if roll_osc > 5 or pitch_osc > 5:
        recommendations.append("• High oscillation freq → Reduce Inner Kd")
        recommendations.append("• Or increase D-term filter")
    
    for axis in ['roll', 'pitch']:
        if axis in d_noise and d_noise[axis]['hf_energy_ratio'] > 0.2:
            recommendations.append(f"• {axis}: HF noise → REDUCE Kd!")
    
    if not recommendations:
        recommendations.append("• System appears stable")
        recommendations.append("• Fine-tune for feel if needed")
    
    for rec in recommendations:
        text += f"{rec}\n"
    
    ax9.text(0.1, 0.9, text, transform=ax9.transAxes, fontsize=9,
             verticalalignment='top', fontfamily='monospace',
             bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
    
    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"Analysis saved to: {output_path}")
    plt.show()

def main():
    if len(sys.argv) < 2:
        print("Usage: python pid_analyzer.py <telemetry.csv>")
        sys.exit(1)
    
    filepath = sys.argv[1]
    
    if not os.path.exists(filepath):
        print(f"Error: File not found: {filepath}")
        sys.exit(1)
    
    print(f"Loading: {filepath}")
    df = load_telemetry(filepath)
    
    print(f"Loaded {len(df)} samples")
    print(f"Duration: {df['time_s'].iloc[-1]:.1f} seconds")
    
    # Calculate metrics
    print("\n=== STABILITY METRICS ===")
    metrics = calculate_stability_metrics(df)
    for key, value in metrics.items():
        print(f"  {key}: {value:.3f}")
    
    # D-term noise analysis
    print("\n=== D-TERM NOISE ANALYSIS ===")
    d_noise = detect_d_term_noise(df)
    for axis, data in d_noise.items():
        print(f"\n{axis.upper()}:")
        print(f"  HF Energy Ratio: {data['hf_energy_ratio']*100:.1f}%")
        print(f"  Diagnosis: {data['diagnosis']}")
        if len(data['peak_freqs']) > 0:
            print(f"  Peak Frequencies: {', '.join([f'{f:.1f}Hz' for f in data['peak_freqs'][:3]])}")
    
    # Generate plots
    output_dir = os.path.dirname(filepath)
    output_path = os.path.join(output_dir, 'pid_analysis.png')
    plot_comprehensive_analysis(df, output_path)

if __name__ == "__main__":
    main()

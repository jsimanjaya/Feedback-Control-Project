import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.signal import butter, sosfilt

DEFAULTS = {
    "lp_cut_hz": 5.0, # cutoff frequency
    "lp_order": 4, # 4-th order Butterworth filter
    "kp": 1.0, # propotional gain Kp
    "kd": 0.5, # derivative gain Kd
    "baseline_s": 2.0, 
    "target_duty": 0.25, # target duty cycle
    "hyst_frac": 0.30, # hysteresis fraction must be [0,1) 
    "pd_min_intensity": 0.20,
    "pd_saturation_percentile": 95.0,
    # Seconds of post-baseline data used to derive calibration statistics.
    # 0 retains the legacy behaviour of using the entire calibration trial.
    "calibration_window_s": 0.0,
}
# TACTORS = ("AP_Positive", "AP_Negative", "ML_Positive", "ML_Negative")
# Physical tactor positions
TACTORS = ("Front_Left", "Front_Right", "Back_Left", "Back_Right")

def load_angles(path):
    """Load raw one-segment workbook angles and validate their time base."""
    if path.suffix.lower() == ".xlsx":
        data = pd.read_excel(path)
        ap_column, ml_column = "Trunk_Flex_Ext_deg", "Trunk_LatBend_deg"
    else:
        raise ValueError("Input must be a one-segment .xlsx workbook.")

    time_s = data["Time_s"].to_numpy(dtype=float)
    ap_raw = data[ap_column].to_numpy(dtype=float)
    ml_raw = data[ml_column].to_numpy(dtype=float)

    dt = time_s[1] - time_s[0] # change in time
    fs = 1/ dt # sampling frequency

    return time_s, ap_raw, ml_raw, fs, {"AP": ap_column, "ML": ml_column}

def hysteresis(u, pos_on, neg_on, n0, hyst_frac):
    """Convert a signed signal into −1, 0, +1 with hysteresis"""
    pos_off = pos_on * (1 - hyst_frac)
    neg_off = neg_on * (1 - hyst_frac)

    state = np.zeros(len(u), dtype=int)

    for i in range(n0, len(u)):
        previous = state[i - 1]
        value = u[i]

        if previous == 1:
            if value >= pos_off:
                state[i] = 1
            elif value <= neg_on:
                state[i] = -1

        elif previous == -1:
            if value <= neg_off:
                state[i] = -1
            elif value >= pos_on:
                state[i] = 1

        else:
            if value >= pos_on:
                state[i] = 1
            elif value <= neg_on:
                state[i] = -1

    return state

def saturation_limits(signal, pos_on, neg_on, percentile):
    """PD magnitudes that map to maximum vibration intensity."""
    positive = signal[signal > 0]
    negative = -signal[signal < 0]
    if len(positive) == 0 or len(negative) == 0:
        raise ValueError(
            "Calibration buffer must contain both positive and negative PD values. "
            "Use a longer window or include movements in both directions."
        )

    return (
        max(float(np.percentile(positive, percentile)), pos_on * 1.01),
        max(float(np.percentile(negative, percentile)), abs(neg_on) * 1.01),
    )

"""Map an active PD error linearly from minimum to maximum intensity."""
def pd_intensity(u, state, pos_on, neg_on, pos_saturation, neg_saturation, minimum_intensity):
    intensity = np.zeros(len(u), dtype=float)

    positive = state == 1
    negative = state == -1

    positive_error = np.clip(
        (u[positive] - pos_on) / (pos_saturation - pos_on),
        0,
        1,
    )
    negative_error = np.clip(
        ((-u[negative]) - abs(neg_on)) /
        (neg_saturation - abs(neg_on)),
        0,
        1,
    )

    # Linear mapping: 0 normalized error -> minimum intensity;
    # 1 normalized error -> maximum intensity (1.0).
    intensity[positive] = minimum_intensity + (
        1.0 - minimum_intensity
    ) * positive_error

    intensity[negative] = minimum_intensity + (
        1.0 - minimum_intensity
    ) * negative_error

    return intensity

def map_directional_channels(ap_command, ml_command):
    """Map signed AP/ML commands to four corner-tactor intensities."""
    tactors = np.zeros((len(ap_command), 4), dtype=float)

    ap_positive = np.clip(ap_command, 0, None)
    ap_negative = np.clip(-ap_command, 0, None)
    ml_positive = np.clip(ml_command, 0, None)
    ml_negative = np.clip(-ml_command, 0, None)

    tactors[:, 0] = np.maximum(ap_positive, ml_negative)  # Front_Left
    tactors[:, 1] = np.maximum(ap_positive, ml_positive)  # Front_Right
    tactors[:, 2] = np.maximum(ap_negative, ml_negative)  # Back_Left
    tactors[:, 3] = np.maximum(ap_negative, ml_positive)  # Back_Right

    return tactors

def get_pd_controls(path, cfg):
    time_s, ap_raw, ml_raw, fs, _ = load_angles(path)
    n0 = int(round(cfg["baseline_s"] * fs))

    sos = butter(
        cfg["lp_order"],
        cfg["lp_cut_hz"],
        fs=fs,
        btype="low",
        output="sos",
    )

    ap_angle = sosfilt(sos, ap_raw - np.mean(ap_raw[:n0]))
    ml_angle = sosfilt(sos, ml_raw - np.mean(ml_raw[:n0]))

    ap_vel = np.diff(ap_angle, prepend=ap_angle[0]) * fs
    ml_vel = np.diff(ml_angle, prepend=ml_angle[0]) * fs

    ap_u = cfg["kp"] * ap_angle + cfg["kd"] * ap_vel
    ml_u = cfg["kp"] * ml_angle + cfg["kd"] * ml_vel

    return ap_u[n0:], ml_u[n0:]


def calibration_buffer(signal, fs, window_s, label):
    """Return a bounded, post-baseline calibration buffer.

    In a real session this represents the samples accumulated during the
    calibration period.  A zero-second setting preserves full-trial offline
    calibration for comparison with bounded-window settings.
    """
    if window_s <= 0:
        return signal

    sample_count = int(round(window_s * fs))
    if sample_count < 2:
        raise ValueError("calibration-window-s must contain at least two samples.")
    if len(signal) < sample_count:
        raise ValueError(
            f"{label} has only {len(signal) / fs:.2f} s after baseline; "
            f"cannot use a {window_s:.2f} s calibration window."
        )
    return signal[:sample_count]


def signed_thresholds(signal, percentile, noise_floor, label):
    """Derive directional thresholds and fail clearly if a buffer is incomplete."""
    positive = signal[signal > 0]
    negative = -signal[signal < 0]
    if len(positive) == 0 or len(negative) == 0:
        raise ValueError(
            f"{label} must include movements in both directions within the "
            "calibration window. Increase the window or change the protocol."
        )
    return (
        max(np.percentile(positive, percentile), noise_floor),
        -max(np.percentile(negative, percentile), noise_floor),
    )


def calibrate_thresholds(npose_path, flexext_path, latbend_path, cfg):
    ap_target_duty = cfg.get("ap_target_duty", cfg["target_duty"])
    ml_target_duty = cfg.get("ml_target_duty", cfg["target_duty"])
    q_ap = 100 * (1 - ap_target_duty)
    q_ml = 100 * (1 - ml_target_duty)
    noise_q = 99
    window_s = cfg.get("calibration_window_s", 0.0)

    # Neutral posture: axis-specific noise floor
    ap_noise, ml_noise = get_pd_controls(npose_path, cfg)
    _, _, _, npose_fs, _ = load_angles(npose_path)
    ap_noise = calibration_buffer(ap_noise, npose_fs, window_s, "N-pose calibration")
    ml_noise = calibration_buffer(ml_noise, npose_fs, window_s, "N-pose calibration")
    ap_noise_floor = np.percentile(np.abs(ap_noise), noise_q)
    ml_noise_floor = np.percentile(np.abs(ml_noise), noise_q)

    # Flexion/extension trial: AP thresholds
    ap_flex, _ = get_pd_controls(flexext_path, cfg)
    _, _, _, flex_fs, _ = load_angles(flexext_path)
    ap_flex = calibration_buffer(ap_flex, flex_fs, window_s, "Flexion/extension calibration")
    ap_pos, ap_neg = signed_thresholds(
        ap_flex, q_ap, ap_noise_floor, "Flexion/extension calibration"
    )

    # Lateral-bending trial: ML thresholds
    _, ml_lat = get_pd_controls(latbend_path, cfg)
    _, _, _, lat_fs, _ = load_angles(latbend_path)
    ml_lat = calibration_buffer(ml_lat, lat_fs, window_s, "Lateral-bending calibration")
    ml_pos, ml_neg = signed_thresholds(
        ml_lat, q_ml, ml_noise_floor, "Lateral-bending calibration"
    )

    ap_pos_sat, ap_neg_sat = saturation_limits(
        ap_flex,
        ap_pos,
        ap_neg,
        cfg["pd_saturation_percentile"],
    )

    ml_pos_sat, ml_neg_sat = saturation_limits(
        ml_lat,
        ml_pos,
        ml_neg,
        cfg["pd_saturation_percentile"],
    )

    return {
        "ap_pos_threshold": ap_pos,
        "ap_neg_threshold": ap_neg,
        "ml_pos_threshold": ml_pos,
        "ml_neg_threshold": ml_neg,
        "ap_pos_saturation": ap_pos_sat,
        "ap_neg_saturation": ap_neg_sat,
        "ml_pos_saturation": ml_pos_sat,
        "ml_neg_saturation": ml_neg_sat,
        "calibration_window_s": window_s,
    }

def simulate(time_s, ap_raw, ml_raw, fs, cfg, thresholds):
    n0 = int(round(cfg["baseline_s"] * fs)) # how many beginning samples make up the neutral baseline period
    sos = butter( 
        cfg["lp_order"],
        cfg["lp_cut_hz"], 
        fs=fs, 
        btype="low",
        output="sos"
    )
    
    """ Subtracts  the average neutral angle from all samples then smooths the signal """
    ap_angle = sosfilt(sos, ap_raw - np.mean(ap_raw[:n0])) 
    ml_angle = sosfilt(sos, ml_raw - np.mean(ml_raw[:n0]))

    ap_vel = np.diff(ap_angle, prepend=ap_angle[0]) * fs
    ml_vel = np.diff(ml_angle, prepend=ml_angle[0]) * fs

    """ PD controller """
    ap_u = cfg["kp"] * ap_angle + cfg["kd"] * ap_vel
    ml_u = cfg["kp"] * ml_angle + cfg["kd"] * ml_vel

    # """ Derive one positive and one negative threshold per axis """
    # q = 100 * (1 - cfg["target_duty"]) # use 75th percentile

    # ap_posterior = ap_u[n0:]
    # ml_posterior = ml_u[n0:]

    # """
    # AP positive: flexion -> +1
    # AP negative: extension -> -1
    # ML positive: right bend -> +1
    # ML negative: left bend -> -1
    # """
    # ap_pos_threshold = np.percentile(ap_posterior[ap_posterior > 0], q)
    # ap_neg_threshold = -np.percentile(-ap_posterior[ap_posterior < 0], q) # selects negative values -> calculates the percentile -> convert to negative

    # ml_pos_threshold = np.percentile(ml_posterior[ml_posterior > 0], q)
    # ml_neg_threshold = -np.percentile(-ml_posterior[ml_posterior < 0], q)

    ap_pos_threshold = thresholds["ap_pos_threshold"]
    ap_neg_threshold = thresholds["ap_neg_threshold"]
    ml_pos_threshold = thresholds["ml_pos_threshold"]
    ml_neg_threshold = thresholds["ml_neg_threshold"]

    # PD signal crosses the threshold -> signed hysteresis state.
    ap_state = hysteresis(
        ap_u,
        ap_pos_threshold,
        ap_neg_threshold,
        n0,
        cfg["hyst_frac"],
    )

    ml_state = hysteresis(
        ml_u,
        ml_pos_threshold,
        ml_neg_threshold,
        n0,
        cfg["hyst_frac"],
    )

    # Convert active PD magnitude above threshold to intensity from 0 to 1
    ap_magnitude = pd_intensity(
        ap_u,
        ap_state,
        ap_pos_threshold,
        ap_neg_threshold,
        thresholds["ap_pos_saturation"],
        thresholds["ap_neg_saturation"],
        cfg["pd_min_intensity"],
    )

    ml_magnitude = pd_intensity(
        ml_u,
        ml_state,
        ml_pos_threshold,
        ml_neg_threshold,
        thresholds["ml_pos_saturation"],
        thresholds["ml_neg_saturation"],
        cfg["pd_min_intensity"],
    )

    """
    Restore the direction sign since pd_intensity() outputs only a positive magnitude then map_directional_channels function reads the sign to decide which physical tactors receive that intensity
    """
    ap_command = np.sign(ap_state)* ap_magnitude
    ml_command = np.sign(ml_state)* ml_magnitude

    # No cue during baseline
    ap_command[:n0] = 0
    ml_command[:n0] = 0
    ap_state[:n0] = 0
    ml_state[:n0] = 0

    # Tactor activation logic moved to map_directional_channels function
    tactors = map_directional_channels(ap_command, ml_command)

    return {
        "baseline_count": n0, 
        "ap_angle": ap_angle, 
        "ml_angle": ml_angle,
        "ap_velocity": ap_vel, 
        "ml_velocity": ml_vel, 
        "ap_control": ap_u,
        "ml_control": ml_u, 
        "ap_state": ap_state,
        "ml_state": ml_state,
        "ap_pos_threshold": ap_pos_threshold,
        "ap_neg_threshold": ap_neg_threshold,
        "ml_pos_threshold": ml_pos_threshold,
        "ml_neg_threshold": ml_neg_threshold,
        "tactors": tactors,
    }


def save_results(time_s, ap_raw, ml_raw, result, cfg, output_dir, label, input_mapping):
    output_dir.mkdir(parents=True, exist_ok=True)
    stem = output_dir / label
    table = np.column_stack((time_s, ap_raw, ml_raw, result["ap_angle"], result["ml_angle"],
                             result["ap_velocity"], result["ml_velocity"], result["ap_control"],
                             result["ml_control"], result["tactors"]))
    np.savetxt(f"{stem}_channels.csv", table, delimiter=",", fmt="%.6f",
               header=("Time_s,AP_Raw_deg,ML_Raw_deg,AP_Filtered_deg,ML_Filtered_deg,"
                       "AP_Velocity_deg_s,ML_Velocity_deg_s,AP_PD_u,ML_PD_u,"
                       "Front_Left,Front_Right,Back_Left,Back_Right"), comments="")

    # Three signal panels plus one separate, time-aligned panel per corner
    # tactor.  Separate panels make activation overlap and chatter visible.
    fig, axes = plt.subplots(6, 1, figsize=(10, 10), sharex=True, constrained_layout=True)
    baseline_end = time_s[result["baseline_count"] - 1]
    axes[0].plot(time_s, result["ap_angle"], label="AP: flexion/extension", color="#005A9C")
    axes[0].plot(time_s, result["ml_angle"], label="ML: lateral bending", color="#D55E00")
    axes[0].axvspan(0, baseline_end, color="0.93", label="Neutral baseline")
    axes[0].set(ylabel="Filtered angle (deg)")
    axes[0].legend(loc="upper right", ncol=3, frameon=False)

    axes[1].plot(time_s, result["ap_control"], label="AP PD", color="#0072B2")
    axes[1].plot(time_s, result["ml_control"], label="ML PD", color="#E69F00")
    axes[1].axhline(0, color="0.5", linewidth=0.7)
    axes[1].set(ylabel="Signed PD control")
    axes[1].axhline(result["ap_pos_threshold"], color="#0072B2",
                linestyle="--", label="AP positive threshold")
    axes[1].axhline(result["ap_neg_threshold"], color="#0072B2",
                    linestyle=":", label="AP negative threshold")

    axes[1].axhline(result["ml_pos_threshold"], color="#E69F00",
                    linestyle="--", label="ML positive threshold")
    axes[1].axhline(result["ml_neg_threshold"], color="#E69F00",
                    linestyle=":", label="ML negative threshold")
    axes[1].legend(loc="upper right", frameon=False, ncol=2)

    colors = ("#009E73", "#CC79A7", "#56B4E9", "#E69F00")
    for axis, channel, tactor, color in zip(
        axes[2:], result["tactors"].T, TACTORS, colors
    ):
        # Graded PD intensity: 0 to 1 PWM-ready command
        axis.step(
            time_s,
            channel,
            where="post",
            color=color,
            linewidth=1.5,
            label="PD intensity",
        )

        # Binary equivalent: 1 whenever that tactor has any cue
        binary_gate = (channel > 0).astype(float)
        axis.step(
            time_s,
            binary_gate,
            where="post",
            color=color,
            linestyle="--",
            linewidth=1.0,
            alpha=0.45,
            label="Binary gate",
        )

        axis.set(
            yticks=[0, 1],
            ylim=(-0.12, 1.12),
            ylabel=tactor.replace("_", "\n"),
        )
        axis.grid(axis="x", alpha=0.25)
        axis.legend(loc="upper right", fontsize=7, frameon=False)
    axes[-1].set(xlabel="Time (s)")
    fig.suptitle(f"Four-direction vibrotactile feedback | +AP = front, −AP = back | +ML = right, −ML = left")
    fig.savefig(f"{stem}.png", dpi=220, facecolor="white")
    fig.savefig(f"{stem}.svg", facecolor="white")
    plt.close(fig)

    active = result["tactors"][result["baseline_count"]:]
    summary = {
        "input_mapping": input_mapping,
        # "mapping": {
        #     "positive_AP": "flexion -> Front_Left + Front_Right",
        #     "negative_AP": "extension -> Back_Left + Back_Right",
        #     "positive_ML": "right bend -> Front_Right + Back_Right",
        #     "negative_ML": "left bend -> Front_Left + Back_Left",
        # },
        "mapping": {
            "positive_AP": "flexion -> Front_Left + Front_Right",
            "negative_AP": "extension -> Back_Left + Back_Right",
            "positive_ML": "right bend -> Front_Right + Back_Right",
            "negative_ML": "left bend -> Front_Left + Back_Left",
        },
        "controller": cfg,
        "ap_pos_threshold": float(result["ap_pos_threshold"]),
        "ap_neg_threshold": float(result["ap_neg_threshold"]),
        "ml_pos_threshold": float(result["ml_pos_threshold"]),
        "ml_neg_threshold": float(result["ml_neg_threshold"]),
        "post_baseline_duty_pct": {
            name: float(100 * (active[:, i] > 0).mean())
            for i, name in enumerate(TACTORS)
        },
        "total_active_cue_pct": float(100 * np.any(active, axis=1).mean()),
    }
    with open(f"{stem}_summary.json", "w", encoding="utf-8") as file:
        json.dump(summary, file, indent=2)
    return summary

def main():
    """Command line argument parser for fine tuning"""
    parser = argparse.ArgumentParser(description="Simulate a four-direction trunk-feedback belt.")
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, default=Path("outputs/four_direction_feedback"))
    parser.add_argument("--kp", type=float, default=DEFAULTS["kp"])
    parser.add_argument("--kd", type=float, default=DEFAULTS["kd"])
    parser.add_argument("--lp-cut-hz", type=float, default=DEFAULTS["lp_cut_hz"])
    parser.add_argument("--target-duty", type=float, default=DEFAULTS["target_duty"])
    parser.add_argument(
        "--calibration-window-s",
        type=float,
        default=DEFAULTS["calibration_window_s"],
        help="Post-baseline seconds retained from each calibration trial (0 = full trial).",
    )
    parser.add_argument("--hyst-frac", type=float, default=DEFAULTS["hyst_frac"])
    parser.add_argument("--calibration-npose", type=Path, required=True)
    parser.add_argument("--calibration-flexext", type=Path, required=True)
    parser.add_argument("--calibration-latbend", type=Path, required=True)
    
    args = parser.parse_args()
    if not 0 <= args.hyst_frac < 1:
        raise ValueError("hyst-frac must be in [0, 1).")
    if not 0 < args.target_duty <= 1:
        raise ValueError("target-duty must be in (0, 1].")
    if args.calibration_window_s < 0:
        raise ValueError("calibration-window-s must be non-negative.")
    time_s, ap_raw, ml_raw, fs, input_mapping = load_angles(args.input)
    cfg = {**DEFAULTS, "kp": args.kp, "kd": args.kd, "lp_cut_hz": args.lp_cut_hz,
           "target_duty": args.target_duty,
           "calibration_window_s": args.calibration_window_s,
           "hyst_frac": args.hyst_frac
        }

    thresholds = calibrate_thresholds(
        args.calibration_npose,
        args.calibration_flexext,
        args.calibration_latbend,
        cfg,
    )

    result = simulate(time_s, ap_raw, ml_raw, fs, cfg, thresholds)
    summary = save_results(time_s, ap_raw, ml_raw, result, cfg, args.output_dir,
                           args.input.stem, input_mapping)
    print(
        f"Sample rate: {fs:.1f} Hz | "
        f"AP thresholds: {summary['ap_neg_threshold']:.3f}, "
        f"{summary['ap_pos_threshold']:.3f} | "
        f"ML thresholds: {summary['ml_neg_threshold']:.3f}, "
        f"{summary['ml_pos_threshold']:.3f}"
    )
    print("Post-baseline duty (%): " + ", ".join(f"{key}={value:.1f}" for key, value in summary["post_baseline_duty_pct"].items()))
    print(f"Wrote four-direction figure, channel CSV, and summary to {args.output_dir}")

if __name__ == "__main__":
    main()

"""Simulates a drone flying towards the radar and tracks it."""

import matplotlib.pyplot as plt
import numpy as np

from fmcw_radar import (N_CHIRPS, N_SAMPLES, RANGE_STEP, VELOCITY_STEP,
                        measure, range_doppler_map, simulate_frame)
from kalman_filter import KalmanFilter

SNR_DB = -20            # the echo is weaker than the noise in the raw samples
DT = 0.1                # time between two frames (s)
N_FRAMES = 100

rng = np.random.default_rng(0)

# The drone starts 120 m away, comes closer and slowly brakes.
time = np.arange(N_FRAMES) * DT
true_velocity = -10 + 0.6 * time
true_range = 120 - 10 * time + 0.3 * time**2

measured, tracked = [], []
kalman = None
for k in range(N_FRAMES):
    frame = simulate_frame(true_range[k], true_velocity[k], SNR_DB, rng)
    power_db = range_doppler_map(frame)
    measurement = np.array(measure(power_db))

    if kalman is None:
        first_map = power_db
        kalman = KalmanFilter(measurement, DT, range_std=0.3, velocity_std=0.1, accel_std=1.0)
    else:
        kalman.predict()
        kalman.update(measurement)

    measured.append(measurement)
    tracked.append(kalman.x)

measured, tracked = np.array(measured), np.array(tracked)
truth = np.column_stack([true_range, true_velocity])


def rms_error(values):
    return np.sqrt(np.mean((values - truth) ** 2, axis=0))


print("First frame: true %.1f m, %.1f m/s  measured %.1f m, %.1f m/s" % (*truth[0], *measured[0]))
print("RMS error of the measurements:  %.2f m  %.3f m/s" % tuple(rms_error(measured)))
print("RMS error of the Kalman filter: %.2f m  %.3f m/s" % tuple(rms_error(tracked)))

# Plot 1: range-Doppler map of the first frame
v_max = N_CHIRPS / 2 * VELOCITY_STEP
plt.figure(figsize=(8, 4.5))
plt.imshow(first_map - np.median(first_map), aspect="auto", origin="lower", vmin=-10, vmax=25,
           extent=[0, N_SAMPLES * RANGE_STEP, -v_max, v_max])
plt.colorbar(label="Power above the noise (dB)")
plt.xlabel("Range (m)")
plt.ylabel("Velocity (m/s)")
plt.title("Range-Doppler map of the first frame")
plt.tight_layout()
plt.savefig("results/range_doppler_map.png", dpi=120)

# Plot 2: error of the measurements and of the Kalman filter
fig, axes = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
for i, (ax, label) in enumerate(zip(axes, ["Range error (m)", "Velocity error (m/s)"])):
    ax.plot(time, measured[:, i] - truth[:, i], ".", color="0.6", label="Radar measurement")
    ax.plot(time, tracked[:, i] - truth[:, i], lw=2, label="Kalman filter")
    ax.axhline(0, color="k", lw=0.8)
    ax.set_ylabel(label)
    ax.grid(alpha=0.3)
axes[0].set_title("Error compared with the true path of the drone")
axes[0].set_ylim(-0.65, 1.0)
axes[0].legend(loc="upper right")
axes[1].set_xlabel("Time (s)")
plt.tight_layout()
plt.savefig("results/tracking_error.png", dpi=120)

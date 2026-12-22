"""Basic FMCW radar: simulate the received signal and measure range and velocity."""

import numpy as np

# Radar settings
C = 3e8                 # speed of light (m/s)
CARRIER = 77e9          # carrier frequency (Hz)
BANDWIDTH = 150e6       # frequency sweep of one chirp (Hz)
CHIRP_TIME = 50e-6      # duration of one chirp (s)
N_SAMPLES = 256         # samples per chirp
N_CHIRPS = 128          # chirps per frame

WAVELENGTH = C / CARRIER
RANGE_STEP = C / (2 * BANDWIDTH)                             # 1 m
VELOCITY_STEP = WAVELENGTH / (2 * N_CHIRPS * CHIRP_TIME)     # about 0.3 m/s


def simulate_frame(distance, velocity, snr_db, rng):
    """Returns the received samples of one frame, one row per chirp."""
    sample_time = np.arange(N_SAMPLES) * CHIRP_TIME / N_SAMPLES
    chirp_start = np.arange(N_CHIRPS)[:, None] * CHIRP_TIME

    # The echo is delayed, so its frequency differs from the chirp being sent.
    # A larger distance gives a larger difference.
    beat_frequency = BANDWIDTH / CHIRP_TIME * 2 * distance / C
    # A moving target also changes the phase from one chirp to the next.
    doppler_frequency = 2 * velocity / WAVELENGTH

    phase = 2 * np.pi * (beat_frequency * sample_time + doppler_frequency * chirp_start)
    signal = 10 ** (snr_db / 20) * np.exp(1j * phase)

    noise = rng.standard_normal(signal.shape) + 1j * rng.standard_normal(signal.shape)
    return signal + noise / np.sqrt(2)


def range_doppler_map(frame):
    """Returns the power in dB, with velocity in the rows and range in the columns."""
    # The windows lower the sidelobes of the FFT.
    frame = frame * np.hanning(N_SAMPLES) * np.hanning(N_CHIRPS)[:, None]
    range_fft = np.fft.fft(frame, axis=1)           # along each chirp: distance
    doppler_fft = np.fft.fft(range_fft, axis=0)     # across the chirps: velocity
    # Moves zero velocity to the middle row.
    doppler_fft = np.fft.fftshift(doppler_fft, axes=0)
    return 20 * np.log10(np.abs(doppler_fft))


def measure(power_db):
    """Takes the strongest cell of the map as the target."""
    row, column = np.unravel_index(np.argmax(power_db), power_db.shape)
    distance = column * RANGE_STEP
    velocity = (row - N_CHIRPS // 2) * VELOCITY_STEP
    return distance, velocity

# FMCW Radar Simulation with a Kalman Filter

A small Python simulation of an FMCW radar that measures the distance and velocity of a drone
and follows it with a Kalman filter. I made it to learn the basics of radar signal processing. My
background is in audio and communications signal processing, and the FFT and windowing I know
from there are also the main tools here.

## FMCW radar (`fmcw_radar.py`)

The radar sends chirps, which are signals with a rising frequency. The echo from the drone comes
back delayed, so its frequency is slightly different from the chirp being sent at that moment.
The difference is called the beat frequency, and it grows with the distance.

- **Distance:** an FFT along one chirp finds the beat frequency.
- **Velocity:** when the drone moves, the phase of the echo changes a little from chirp to
  chirp. A second FFT across the 128 chirps finds how fast it changes.

The result is a range-Doppler map. In the raw samples the echo is 20 dB weaker than the noise, but
the two FFTs collect its energy in a few cells, so it stands out clearly. The strongest cell is
taken as the drone.

![Range-Doppler map](results/range_doppler_map.png)

With 150 MHz bandwidth, one cell is 1 m wide. With 128 chirps of 50 µs at 77 GHz, one velocity cell
is about 0.3 m/s.

## Kalman filter (`kalman_filter.py`)

The measurements jump in steps of one cell. The Kalman filter makes the path smoother by
repeating two steps for every frame:

1. **Predict:** the drone moves on with its current velocity, and the uncertainty grows.
2. **Update:** the prediction is corrected with the new measurement. How much it is corrected
   depends on which of the two is more uncertain.

![Tracking error](results/tracking_error.png)

| RMS error | Range | Velocity |
|---|---|---|
| Radar measurement | 0.28 m | 0.090 m/s |
| Kalman filter | 0.03 m | 0.070 m/s |

The range improves a lot, because the filter combines many frames and also uses the measured
velocity. The velocity improves only a little, and its error is mostly negative. The filter assumes
constant velocity, but the drone is braking all the time, so the estimate is always slightly behind.

## Running it

```bash
pip install -r requirements.txt
python main.py
```

## Limitations

- The data is simulated, with one drone and no reflections from the ground or buildings.
- The strongest cell is always taken as the drone. With several targets or an empty sky, a real
  detector such as CFAR would be needed.
- The distance is kept constant during one frame, which lasts only 6.4 ms.

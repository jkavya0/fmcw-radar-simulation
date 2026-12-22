# FMCW Radar Simulation with a Kalman Filter

This is a small learning project. I study digital signal processing and have mostly worked with
audio signals, and I wanted to understand how a radar can find a drone and follow it. I knew the
theory of radar from my courses, but I wanted to see it working in code.

I had two questions:

1. How can a radar get distance **and** speed from the same signal?
2. What does a Kalman filter do with measurements that are not exact?

To answer them, I simulate one drone that flies towards the radar and slowly brakes. Everything is
in Python with NumPy.

## What I understood about FMCW radar

The radar sends a chirp, a signal whose frequency keeps rising. The echo comes back a bit later, and
by then the radar is already sending a higher frequency. The difference between the two
frequencies tells me the distance: the further away the drone is, the bigger the difference.

So finding the distance means finding a frequency, and that is what an FFT does. This is the same
tool I use for audio.

For the speed, one chirp is not enough. The radar sends 128 chirps in a row. The drone moves
only about half a millimetre between two chirps, but the wavelength at 77 GHz is just 3.9 mm, so
the phase of the echo changes clearly. A second FFT across the chirps shows how fast the phase
changes, and this gives the speed.

With both FFTs together I get a range-Doppler map:

![Range-Doppler map](results/range_doppler_map.png)

The bright point is the drone, at 120 m and -10 m/s. Minus means that it comes closer. In the raw
samples the echo is 20 dB weaker than the noise, so it can't be seen there. The FFTs collect the
energy of the drone in a few cells, while the noise is spread over the whole map.

The code for this part is in `fmcw_radar.py`.

## What I understood about the Kalman filter

The map has cells of 1 m and about 0.3 m/s, so the measured values jump from cell to cell. The
Kalman filter makes a better estimate from them. It repeats two steps:

- **Predict:** where should the drone be now, if it kept its speed?
- **Update:** compare this with the new measurement and correct the prediction.

The important part is how much to correct. The filter keeps track of how uncertain it is. If
the prediction is uncertain, it trusts the measurement more, and the other way round.

![Tracking error](results/tracking_error.png)

| Average error (RMS) | Distance | Speed |
|---|---|---|
| Radar measurement | 0.28 m | 0.090 m/s |
| Kalman filter | 0.03 m | 0.070 m/s |

The distance gets much better. The speed improves only a little, and in the plot its error is
mostly below zero. The reason is that the filter expects a constant speed, but my drone brakes all
the time, so the filter is always a bit late.

The code for this part is in `kalman_filter.py`.

## What I tried

I changed one value at a time and looked at what happens:

| Change | Result | Why |
|---|---|---|
| Bandwidth from 150 to 300 MHz | The distance error of the radar goes from 0.28 to 0.15 m | Twice the bandwidth makes the range cells half as wide |
| `accel_std` from 1.0 to 0.1 | The speed error of the filter goes from 0.07 to 0.50 m/s | The filter trusts its constant-speed model too much and doesn't notice the braking |
| `accel_std` from 1.0 to 5.0 | The speed error goes from 0.07 to 0.09 m/s, the same as the raw measurement | The filter now just follows the measurements |
| Echo 10 dB weaker | The tracking fails completely | The strongest cell in the map is often noise and not the drone |

The last one shows the biggest weakness of my version. I always take the strongest cell as the
drone, even if there is no drone. Real radars first check if a cell is clearly above the noise
around it. This is called CFAR detection, and it is the next thing I want to learn.

## Run it

```bash
pip install -r requirements.txt
python main.py
```

It prints the errors and saves the two plots in `results/`. The settings to play with are at the top
of `fmcw_radar.py` and `main.py`.

## What is simplified

This is only a simulation with one drone. There are no reflections from the ground or from
buildings, and the radar doesn't measure the direction.

# GPS recovery replays

Two versions of a simulated controller drive the same route with the same noise. GPS drops out at 5 s and returns at 15 s, and the wheel-speed sensor reads 0.4 m/s low throughout the outage. The clips run from 2.5 s before the first accepted GPS fix to 11.5 s after it.

- **Round 4** is the earlier controller. It holds speed down for several seconds after GPS returns.
- **Guarded** is the next revision. It steers back toward the route and releases speed sooner, with extra limits on speed and steering reversals.

These controllers belong to the eight-state Python MPC research. That code is on the `archive/ctrv-lab` branch and is not part of the runnable C++ release on `main`.

## Chase cameras

![Chase-camera replay of both controllers after GPS returns](media/gps-recovery-chase.gif)

The bar beside each car shows its distance from the centerline and turns orange beyond 2 m. [Full 1080p video](media/gps-recovery-chase.mp4)

## Map view

![Map replay with tracking and position error for both controllers](media/gps-recovery-map.gif)

The gold ring is the estimated position. Both controllers estimate position about equally well after the fix, so the gap comes from how they drive. [Full 1080p video](media/gps-recovery-map.mp4)

## How typical is this case?

The clips show the validation pair with the largest gap in time outside tolerance. "Outside" is time spent more than 2 m from the route or with more than 2 m of position error, during the first 10 s after the fix.

| Outage | Seed | Wheel-speed fault | Outside, Round 4 → Guarded | Route time, Round 4 → Guarded |
| --- | --- | --- | ---: | ---: |
| 5–15 s | 6000 | None | 4.1 → 0.0 s | 67.9 → 56.9 s |
| **5–15 s** | **6000** | **Constant −0.4 m/s (shown)** | **4.4 → 0.0 s** | **64.0 → 56.5 s** |
| 5–15 s | 6001 | Brief slip | 1.9 → 0.0 s | 61.5 → 60.9 s |
| 5–15 s | 6001 | Delayed +0.4 m/s | 0.5 → 0.0 s | 62.5 → 60.4 s |
| 15–25 s | 6000 | Brief slip | 0.0 → 0.0 s | 66.7 → 59.7 s |
| 15–25 s | 6000 | Delayed +0.4 m/s | 0.0 → 0.0 s | 66.4 → 60.5 s |
| 15–25 s | 6001 | None | 0.0 → 0.0 s | 63.7 → 59.2 s |
| 15–25 s | 6001 | Constant −0.4 m/s | 0.0 → 0.0 s | 61.6 → 59.0 s |

Both controllers passed all eight cases. Guarded was not better everywhere: on the older seeds 5800 and 5801 it passed 15 of 16 cases and Round 4 passed all 16. A later round revised the speed and yaw control again. All of this is simulation on one synthetic course.

## Render the clips again

[`media/source`](media/source) holds the original scripts and the recorded states they draw. The vehicle motion comes from the saved simulation run `validation5-5e02d4a`, not from Blender physics. Copy the folder somewhere else first, because the scripts write frames next to themselves.

```sh
blender --background --factory-startup --python-exit-code 2 --python build_chase.py -- full
python overlay.py full
ffmpeg -framerate 24 -i stack/frame-%04d.png -framerate 24 -i guard/frame-%04d.png -framerate 24 -i hud/hud-%04d.png \
  -filter_complex "[0:v]format=rgba,pad=1920:1080:54:206:color=black[a];[a][1:v]overlay=978:206[b];[b][2:v]overlay=0:0,scale=out_color_matrix=bt709,format=yuv420p" \
  -c:v libx264 -crf 21 -movflags +faststart gps-recovery-chase.mp4
```

For the map view, run `render_replay.py` the same way and encode `frames/ctrv-%04d.png`. Use `-- preview` in place of `-- full` to check a single frame. The scripts expect Blender 4.5, an NVIDIA RTX 3060, and Windows fonts under `/mnt/c/Windows/Fonts` for the overlay. Change the device name and font paths in the scripts for another machine.

<p align="center">
  <img src="docs/banner.png" alt="Ground lock" width="920">
</p>

<p align="center">
  <b>English</b>
  &nbsp;&nbsp;·&nbsp;&nbsp;
  <a href="README.ru.md">Русский</a>
  &nbsp;&nbsp;·&nbsp;&nbsp;
  <a href="README.zh-CN.md">中文</a>
</p>

<p align="center">
  A downward camera remembers one piece of ground.<br>
  Loiter holds that piece. The error does not grow with the hour.
</p>

<br>

<table>
  <tr>
    <td align="center" width="33%"><b>No satellite</b><br>The point comes from the ground under the aircraft.</td>
    <td align="center" width="33%"><b>No drift</b><br>The same patch is found again. Velocity is never added up.</td>
    <td align="center" width="33%"><b>One setup</b><br>Identical airframes share one file. Compass and radio stay their own.</td>
  </tr>
</table>

## The idea

The camera looks down. When Loiter is selected, the center of the picture is stored once. Every later frame searches for that same patch. Height comes from the barometer, heading from the compass, and the shift becomes meters north and east.

ArduPilot’s EKF3 takes that position. Loiter flies it. If the patch leaves the frame, quality falls to zero after a short grace. The aircraft does not keep flying on a guess.

```mermaid
flowchart LR
  cam[Downward camera] --> patch[One patch]
  compass[Compass] --> patch
  baro[Barometer] --> meters[Meters north and east]
  patch --> meters
  meters --> ekf[EKF3]
  ekf --> loiter[Loiter]
```

This is not optical flow from frame to frame. A running flow would walk the point away over a long hover. The stored patch is never replaced.

## A small program

| | |
|---|---|
| `hold/tracker.py` | Stores the center square and finds it again |
| `hold/geometry.py` | Turns pixels, height, and tilt into meters |
| `hold/mavlink_io.py` | Sends `ODOMETRY` and reads the flight controller |
| `hold/app.py` | Locks on the Loiter switch and talks to Mission Planner |
| `probe.py` | Camera check on the ground, with no hold |
| `watch.py` | A picture in the browser. Leave it off in flight |

Before a lock, Mission Planner repeats one line: `LOCK OK`, `LOCK NO ALT`, `LOCK NO TILT`, or `LOCK NO TEX`. After the lock it says `HOLD ON`.

## Four open doors

The hold is deliberately strict. A good change keeps that strictness and makes the picture easier to recognize.

1. Search a narrow band around the barometer height, about ±15%. Close to the ground, height noise resizes the patch and the match falls away.
2. Distrust the edge of a wide lens. Straighten the frame, or accept a match only near the center.
3. Send the roll and pitch from the moment the frame was taken, not from the moment the search finished.
4. Add features across the whole frame as a second vote. Send a position only when those features agree with the square.

The template should still never be updated in flight, and points should still not be chased from frame to frame.

## Install

```text
pip install -r requirements.txt
python -m hold --selftest
```

The self-test draws its own picture. It does not open a camera or a flight controller.

On a Raspberry Pi:

```text
sudo apt install python3-opencv python3-numpy python3-yaml python3-serial
python3 -m pip install --break-system-packages pymavlink
```

`pi/hold.service` is the autostart unit. Put your own user and directory in it. Do not power the Pi from the flight controller’s 5 V pad.

## Flight controller

Load `ardupilot/hold_external_nav.param` once in Mission Planner, then reboot.

| | |
|---|---|
| `VISO_TYPE = 1` | Position arrives over MAVLink |
| `EK3_SRC1_POSXY = 6` | Horizontal position from this program |
| `EK3_SRC1_VELXY = 0` | Camera velocity is not used |
| `EK3_SRC1_POSZ = 1` | Height from the barometer |
| `EK3_SRC1_YAW = 1` | Heading from the compass |
| `VISO_QUAL_MIN = 10` | Messages before a lock never enter the filter |
| `VISO_DELAY_MS = 150` | Room for a late RTSP picture |
| `FS_EKF_ACTION = 2` | A lost picture returns to AltHold |
| `SERIAL2` | MAVLink2 at 921600, on TELEM2 |

On startup the program reads the required values and refuses to run if they differ.

The camera faces down. The top of the image is the nose. A rotated mount changes only `camera.mount_yaw_deg`. `camera.hfov_deg` is the horizontal field of view at the resolution you actually stream.

## In the air

1. Start `python -m hold --config config.yaml`
2. Climb in AltHold over ground that has a real pattern
3. Wait for `LOCK OK`, then select Loiter

The flight controller will not enter Loiter until a position exists, so the program locks the ground first and then asks for the mode. Leaving the switch for AltHold forgets the patch. The next Loiter, somewhere else, remembers the new ground.

On the bench, `output.show: true` opens a window. `L` locks and releases, `Q` quits. `altitude.override_m` stands in for the barometer and must be `0` before a flight.

Check the mount once. Raise the nose ten degrees without sliding: north and east stay near zero. Slide the aircraft a meter forward, nose north: north grows by about a meter.

At 400 m with a 60° lens, one pixel of a 1280×720 frame is about 0.4 m of ground. A large contrasting patch holds. A blank field, water, snow, or darkness drops the lock.

## License

MIT. Take one of the four doors and make the patch easier to keep.

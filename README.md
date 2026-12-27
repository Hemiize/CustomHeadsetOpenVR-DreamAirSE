# CustomHeadsetOpenVR for the Pimax Dream Air SE

This is a modified version of [CustomHeadsetOpenVR](https://github.com/sboys3/CustomHeadsetOpenVR) by **sboys3**, the SteamVR driver that runs Pimax and other headsets natively in SteamVR, without Pimax's own compositor. The driver, the GUI, the lens profiles and nearly everything else in here is their work. If it is useful to you, [support them](https://github.com/sboys3/CustomHeadsetOpenVR#donations-and-affiliates), not me.

I use it with a Dream Air SE with inside-out (SLAM) tracking and wanted three things fixed: the view drifting when I turn my head, controllers that shake, and controllers that jump or fly away when the cameras lose them. A number of other bugs turned up along the way.

It is based on release **1.3.1** and has sboys3's changes up to 21 December 2026 merged in. Their original README is kept as [README.upstream.md](README.upstream.md).

## Before you use it

- Only tested on one headset, a Dream Air SE with SLAM tracking through Pimax EVO's Open Port. Other Pimax headsets with SLAM tracking go through the same code, but I can't test them. Lighthouse versions and other brands only get the fixes that have nothing to do with tracking.
- The filters are tuned on 3.7 hours of one person playing, and checked on two other recordings of the same person.
- Most of the numbers below come from replaying recordings, the rest from a simulated headset. The current version has been run in SteamVR with the simulated headset, but not judged yet by someone wearing the real one.
- The compiled driver is not included, you have to build it.
- This is not an official version. Please don't report problems with it to sboys3.

## What is different from the original

Compare the code yourself: [`34f1fdd...main`](../../compare/34f1fdd...main), where `34f1fdd` is sboys3's last commit in here.

### Prediction

SteamVR draws every device where it will be a few hundredths of a second later, using the velocity and turn rate the driver reports. The original passes on what Pimax's runtime says, and that has several faults.

| Fault | What this version does |
|---|---|
| Pimax rotates the turn rate by the angle of the last recenter. After a recenter by 90°, nodding is reported as tilting. | Learns the twist from how the device really turns and undoes it. ([`PoseTurnRate.h`](CustomHeadsetOpenVR/src/Helpers/PoseTurnRate.h)) |
| On some headsets the runtime reports a position as velocity ([#150](https://github.com/sboys3/CustomHeadsetOpenVR/issues/150)), which puts still devices centimeters off. | Checks whether the velocity fits the movement and measures its own if it doesn't. ([`PoseVelocity.h`](CustomHeadsetOpenVR/src/Helpers/PoseVelocity.h)) |
| The headset's velocity belongs to a point 6 cm away from its position, so turning the head looks like moving it. | Learns that offset and removes it. ([`PoseVelocityOffset.h`](CustomHeadsetOpenVR/src/Helpers/PoseVelocityOffset.h)) |
| Velocities are 6 to 14 ms older than the pose they come with. | Learns the delay for each controller and allows for it. For the headset it adds acceleration instead. ([`PoseAcceleration.h`](CustomHeadsetOpenVR/src/Helpers/PoseAcceleration.h)) |

Headset, replayed from a recording of a real Dream Air SE, average error (rms) of the predicted pose:

| | Original | This version |
|---|---|---|
| Turning, 24 ms ahead | 2.96° | 0.25° |
| Turning, 40 ms ahead | 4.92° | 0.59° |
| Moving, 24 ms ahead | 1.2 mm | 0.4 mm |
| Moving, 40 ms ahead | 2.0 mm | 0.8 mm |

Position and orientation then go through a filter that was fitted to 3.7 hours of play. It decides how much of each of Pimax's corrections to show and how the current speed goes on, depending on how fast the headset moves. Compared to the version before it, the position jitters about 30 % less and the orientation up to 20 %, without falling behind the movement. The table is from before that filter. ([`PoseFilter.h`](CustomHeadsetOpenVR/src/Helpers/PoseFilter.h))

How far off the original is when turning depends on the angle of the last recenter. In this recording the turn rate was twisted by 116°. If the angle happens to be near zero there is little to gain.

### Controllers

- **Jitter.** Pimax tracks a controller with its motion sensors and corrects it by camera about twenty times a second. Those corrections are the shaking. They are now spread over a short moment, while movement felt by the sensors goes through without delay. How exactly was fitted to 3.7 hours of play: a weighted sum of what happened in the last 0.3 seconds, with a small neural network that adjusts the weights to how the hand is moving. See [`fit_filter.py`](test-rig/fit_filter.py). ([`PoseFilter.h`](CustomHeadsetOpenVR/src/Helpers/PoseFilter.h), and [`PoseNudgeSmoother.h`](CustomHeadsetOpenVR/src/Helpers/PoseNudgeSmoother.h) for very quick turns and controllers with other delays)
- **Jumps.** When a lost controller is found again it glides to the right place instead of snapping there. Only when Pimax's coordinates change after a lost connection, it is there at once, instead of flying through the whole room. ([`PoseJumpSmoother.h`](CustomHeadsetOpenVR/src/Helpers/PoseJumpSmoother.h))
- **Stopping in mid-air.** Pimax often hands out the same controller pose again although the hand is moving, usually for 4 to 20 ms and sometimes for up to 0.1 s. The hand stopped and then caught up with a step. Now it goes on at its last speed for up to 50 ms. In a 3.7 hour session that took away 9 to 13 % of the shaking left at normal hand speed, and 22 to 38 % of the steps over 1 cm. ([`PosePause.h`](CustomHeadsetOpenVR/src/Helpers/PosePause.h))
- **Flying away.** Now and then Pimax lets a lost controller drift off by meters. One that leaves arm's reach faster than 1 m/s is held for up to 2 seconds until the cameras find it. ([`PoseReachLimit.h`](CustomHeadsetOpenVR/src/Helpers/PoseReachLimit.h))
- Buttons and sticks are read 200 instead of about 48 times a second, on a thread of their own.
- Buttons are released when the connection to Pimax drops. Before, whatever was pressed stayed pressed.
- A controller that is switched off no longer flickers between connected and disconnected, or shows up at the origin.

Both controllers, 24 ms ahead, from the 3.7 hour session. The error is the distance to the path that the controller took as seen afterwards, with Pimax's corrections smoothed over 0.04 s. Jitter is how much that error changes from one frame to the next at 72 Hz:

| Hand speed | Error, original | Error, this version | Jitter, original | Jitter, this version |
|---|---|---|---|---|
| below 0.05 m/s | 1.37 mm | **1.45 mm** | 1.28 mm | 0.56 mm |
| 0.05 to 0.3 m/s | 2.65 mm | **2.72 mm** | 2.26 mm | 1.20 mm |
| 0.3 to 0.8 m/s | 3.71 mm | 3.62 mm | 2.91 mm | 1.75 mm |
| 0.8 to 1.6 m/s | 5.29 mm | 4.99 mm | 3.89 mm | 2.48 mm |
| above 1.6 m/s | 10.8 mm | 9.5 mm | 6.16 mm | 6.08 mm |

| Turning speed | Error, original | Error, this version | Jitter, original | Jitter, this version |
|---|---|---|---|---|
| below 0.3 rad/s | 0.27° | 0.18° | 0.16° | 0.10° |
| 0.3 to 1 rad/s | 1.3° | 0.5° | 0.48° | 0.33° |
| 1 to 2 rad/s | 3.0° | 0.8° | 0.88° | 0.59° |
| 2 to 5 rad/s | 6.6° | 1.3° | 1.43° | 0.99° |
| above 5 rad/s | 14.9° | 2.3° | 2.52° | 1.79° |

The bold values are the only ones that are worse than the original, by less than 0.1 mm. 40 ms ahead none are. Single visible steps matter more than the average jitter: 30 ms ahead, 127,000 of the 1.7 million frames had one of more than 5 mm with the original, now it is 12,000. Of those with more than 1 cm 700 are left of 28,000.

The filter was fitted to this same session. On two recordings that it has never seen, the error 24 ms ahead is between 0.3 mm above and 4.2 mm below the original for hands up to 1.6 m/s, with 30 to 57 % less jitter. In the longer one there are only 40 frames of quicker movement and those are 2 mm worse, in the other one quicker movement is better.

Three things it can't do. What a hand does in the next moments can't be known, so some error and jitter always remains: a filter trained for nothing but less jitter still keeps about 80 % of what is left here and is about twice as far off in normal movement. When Pimax itself has the controller in the wrong place, this driver only softens the way back. And the simulated headset swings its hands in perfect curves, where the version before this filter is about 1 mm better. In the recordings people don't move like that, and in their longest swings the new filter is 28 to 36 % more accurate than the original.

### Connection, starting and closing

- The playspace stays where it is when the connection to Pimax drops and comes back. Pimax starts every connection in the coordinates of its room map, which on my headset is 5 m away and turned by 83°. The original shows that for 2 seconds and then recenters on wherever your head is, so in a game you end up somewhere else. This version remembers the first recenter and repeats it at once. If Pimax's service itself was restarted and has another map, it continues from the last place of the headset instead. ([`PoseOrigin.h`](CustomHeadsetOpenVR/src/Helpers/PoseOrigin.h))
- SteamVR could hang when the connection to Pimax was lost at the wrong moment, because two threads waited for each other.
- SteamVR could crash while closing, because the driver's threads kept using interfaces that were already gone.
- Two threads could both create a Pimax session at startup.
- While reconnecting, other threads could call Pimax's runtime with a session that wasn't ready yet.
- While Pimax is still starting it already names the headset but reports no display size. The driver now waits for the real values, at most 10 seconds.
- When the connection is lost, headset and controllers are reported as not tracked. Before, they could freeze in place as if nothing had happened.
- A lost connection no longer counts as taking the headset off.
- Empty poses without tracking data are no longer passed on as valid.
- Gaze that hasn't changed for 3 seconds is reported as invalid instead of staying fixed on one spot.
- Passthrough no longer uses an image that was never delivered.

### Settings and files

- A change to the settings could be missed when several files changed at once, or when two changes came within one frame.
- A malformed message to the settings pipe could end SteamVR.
- The hidden area mesh was missing if the headset connected late.
- Every change of the lens profile leaked memory.
- `diagnostic.json` is only written when something in it has changed, not four times a second.
- Building no longer needs the Pimax SDK in `C:\Program Files`.

The driver needs a little more CPU time than the original, about 1.9 instead of 1.1 % of one core with the simulated headset. Most of that is the filter. Part of the extra work is made up for by asking Pimax less often for things that rarely change, such as the battery level and the IPD, and by a cheaper lock.

### New settings

These go into the block of your headset, for example `dreamAirSE`, in `%APPDATA%\CustomHeadset\settings.json`. The GUI doesn't show them.

| Setting | Default | |
|---|---|---|
| `smoothControllerJumps` | `true` | Everything under "Jitter", "Jumps", "Stopping in mid-air" and "Flying away" above. |
| `controllerSmoothing` | `1` | How much of the jitter is taken out, from 0 to 1. At 0.8 the position is more accurate than the original at all speeds, for about 10 % more jitter in slow hands. At 0.5 it is about 40 % more. |
| `usePimaxVelocity` | `false` | Uses Pimax's velocities and turn rates unchanged, like the original. For comparing. |
| `hiddenArea.lensAngle` | `0` (off) | Games skip everything further than this many degrees from the lens center. Hides 9 % of the image at 48 and 15 % at 46 with my field of view. With `hiddenArea.testMode` you see only the part that would be hidden. |

## What it can't fix

If the cameras don't see a controller, nobody knows where it is. The driver softens what happens then, but good light and no mirrors help more. I tried guessing the position during such gaps, and nothing was better than waiting. That includes bringing the controller back to where the cameras last saw it. That looked good on two short recordings and was in here for a few hours, but in 3.7 hours of normal use it was more often wrong than right.

The jump at the end can't be seen coming either. I checked 266 jumps of more than 5 cm, and neither the small corrections before a jump nor the movement of the hand said where it would go. A longer glide hides more of it, but leaves the hand in the wrong place for longer.

The floor can be at another height from one day to the next, because Pimax's room map drifts. Mine moved by more than a meter between sessions. The driver doesn't correct this. Run SteamVR's Room Setup again, or use the Pi button helper below: put a controller on the floor and hold its Pi button until it vibrates. Pimax also looks for the floor itself, but its answer sometimes jumps between two heights a meter apart, so for now the driver only writes it to SteamVR's log (`Pimax sees the floor at`).

## Building and installing

You need Visual Studio 2022 or its Build Tools with C++.

```
git clone --recurse-submodules https://github.com/Hemiize/CustomHeadsetOpenVR-DreamAirSE.git
cd CustomHeadsetOpenVR-DreamAirSE
msbuild CustomHeadsetOpenVR\CustomHeadsetOpenVR.vcxproj /p:Configuration=Release /p:Platform=x64 /p:SolutionDir=%CD%\ /p:SkipPostBuild=true
```

Run this in the "x64 Native Tools Command Prompt". Without `SkipPostBuild` the build copies the driver into SteamVR's own folder.

1. Install sboys3's [release 1.3.1](https://github.com/sboys3/CustomHeadsetOpenVR/releases/tag/1.3.1) as described there and check that it works.
2. Close SteamVR.
3. In the folder of that release, back up `CustomHeadsetOpenVR\bin\win64\driver_CustomHeadsetOpenVR.dll` and replace it with the one from `output\CustomHeadsetOpenVR\bin\win64`. Do the same with `resources\shaders\d3d11\distort_ps_layered.hlsl`, the new one is in `CustomHeadsetOpenVR\DriverFiles`. It is only used if you turn on the custom shader.

To go back, copy the old file back. Installing a new release from sboys3 also replaces it.

As with any build from source, the closed-source part of the original for the Dream Air's DRM is missing. With Pimax EVO's Open Port you don't need it.

## What else is in here

**[tools](tools)**, small helpers for using the headset this way. They need Python on Windows and have no other dependencies.

- `pi-recenter/pi_recenter.py` recenters SteamVR when you press the Pi button, which the driver ignores. Holding it for 2 seconds sets the floor to where the controller lies and saves that height for the next start of SteamVR.
- `eye-osc/eye_osc_bridge.py` sends the eye tracking to VRChat. Pimax's own option only works with Pimax's compositor. It also restarts the eye tracker when it hangs, the same way as jcooray's PimaxEyeTrackingMonitor.
- `ovras-bindings` has a binding for OVR Advanced Settings that puts space drag on the left Y button and nothing else.
- `display-timing/find_timing.py` finds the right value for "Seconds From VSync to Photons" by eye. That is how long after the start of a frame the panel lights up. The Dream Air SE uses the value of another headset, and if it is wrong, the world moves a little whenever you turn your head. You change it with the grip buttons while looking around, without seeing the number, and it only suggests a value if several rounds agree. Not tried with a real person yet.

**[test-rig](test-rig)**, which runs the driver in a real SteamVR server against a simulated Pimax runtime, with dropped connections, tracking glitches and controllers that are switched off. The `*_test.cmd` files check the filters on their own. See its [README](test-rig/README.md).

## License

sboys3's driver is under the GPLv2, so this version is too, see [LICENCE.md](LICENCE.md). You may use, change and share it, but keep the copyright notices, say what you changed, and publish your source under the same license if you share a build.

My changes and the files marked with my name are Copyright (C) 2026 hemiize. The scripts in `tools` don't contain any of the driver's code and are under the [MIT license](tools/LICENSE): do what you like with them, but keep my name in it.

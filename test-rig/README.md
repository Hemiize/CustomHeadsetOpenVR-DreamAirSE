# Test rig

Everything here needs Windows and Visual Studio 2022 or its Build Tools with C++. The `.cmd` files find the compiler themselves.

## Filters on their own

`smoother_test.cmd`, `turn_test.cmd`, `offset_test.cmd`, `nudge_test.cmd`, `reach_test.cmd`, `pause_test.cmd`, `origin_test.cmd`, `mask_test.cmd` and `filter_test.cmd` compile the driver's headers into a small program and check them on made-up movement. SteamVR isn't needed.

Some also replay recordings of a real headset and skip that part if the file is missing. The recordings show how a person moves, so they are not in the repository. To make your own, start Pimax's software, put the headset on and run:

```
record.cmd recording-dream-air-se.txt 60
```

`replay.cmd` prints how far off the prediction is on that recording: without prediction, with Pimax's values as in the original driver, and with this driver. The limits in `nudge_test` were set on my recording, so yours may miss one without anything being wrong. `turn_test` uses a recording attached to [issue #150](https://github.com/sboys3/CustomHeadsetOpenVR/issues/150), saved as `recording-crystal-og.txt`.

`origin_test.cmd real` checks with Pimax's service and the real headset whether the playspace would survive a lost connection. Close SteamVR and leave the headset lying still.

## Logging a session

```
session_log.cmd <folder>
```

Start it before or while playing. It ends when SteamVR closes and writes everything into a new folder with the date: the poses Pimax reports, the poses SteamVR shows, the timing of every frame, events, battery and CPU load. Pressing both sticks for a second sets a marker, for moments you want to look at later. It takes about 3 % of one core and 0.45 GB per hour, and ends by itself when less than 8 GB are free. It only reads.

At the end `session_report.py` turns that into `report.md`: frame rates, how far off the controllers were each time Pimax's tracking jumped, with and without this driver's corrections, and what happened before each marker. You can also run it on a session that is still going. `session_report.py <folder> text <file> <from> <seconds>` writes a part of the session in the format of `record.cmd`, for the tests above. Like the recordings, the logs show how you move, so think before you share them.

## Fitting the filter

```
python fit_filter.py <session folder>
```

This makes `PoseFilterWeights.h` from a logged session. It should have a few hours, with everything you usually do. It needs numpy and scipy, about 12 GB of memory and 10 minutes. The comment at the top of the script says how it works. The delays in it are those of a Dream Air SE, measure them first if yours is another headset.

## The whole driver

```
build.cmd
python run.py <driver folder> [seconds] [NAME=VALUE ...]
```

This starts SteamVR's server with a copy of the driver, in which the name of Pimax's DLL is replaced by a simulated one (`mock.cpp`). SteamVR's settings, logs and `%APPDATA%` are redirected to the folder `box`, so your own setup isn't touched. SteamVR must be closed. At the end it prints how far the poses SteamVR hands out are from the simulated truth.

`<driver folder>` is the one containing `driver.vrdrivermanifest`.

| Option | |
|---|---|
| `MOCK_VEL=true` | Real velocities, as on the Dream Air SE. Without it the simulated runtime has the fault from issue #150. |
| `MOCK_AGE=11` | Velocities are this many ms older than the pose. |
| `MOCK_GLITCH=1`, `2` | Controller tracking glitches and snaps back. |
| `MOCK_LOST=1`, `MOCK_RUNAWAY=1` | A controller loses tracking, or flies away. |
| `MOCK_PAUSE=ms` | Pimax repeats the state of the moving controllers for that long, twice a second. |
| `MOCK_FAR=1` | The controllers are 11 m away in other coordinates for 2 of every 8 s. |
| `MOCK_BLIND=1` | The cameras lose the controllers and the sensors let them drift for half a second. |
| `MOCK_OFF=1` | A controller is switched off and on. |
| `MOCK_OUT=12`, `MOCK_DROP=s` | The connection to the runtime drops. |
| `MOCK_MAP=1`, `2` | Every connection starts in the coordinates of a room map, as on the real headset. With `2` it is another map after the first one. Use with `MOCK_OUT`. |
| `MOCK_FLOOR=1.5` | Pimax finds a floor that many meters below the headset. |
| `ROOM=<file>` | Start with a copy of that `chaperone_info.vrchap`, for tests that move the playspace. |
| `MOCK_STALL=60` | The runtime answers late by this many ms. |
| `BADPIPE=1` | Malformed messages to the settings pipe. |
| `QUIT=1` | Lets the server close by itself and checks how it ends. |

There are more, look at the `extra.pop` lines in `run.py` and the calls to `Env` in `mock.cpp`. `REAL=1` uses the real headset instead.

`cpu.py` takes the same arguments with a label after the folder and shows the CPU time by thread.

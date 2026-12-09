# Workshop demo aliases

The aliases in `src/maris_dataviz/scripts/demo_aliases.bash` are shortcuts for
the commands of `src/maris_dataviz/scripts/demo_taller.sh`. They can be used
from any folder.

## Installation

```bash
echo 'source ~/maris_dataviz_ws/src/maris_dataviz/scripts/demo_aliases.bash' >> ~/.bashrc
source ~/.bashrc          # or open a new terminal
```

## Overview

The demo has two independent parts. Each one runs on its own ROS master and
in its own tmux session, so it can be started, stopped or restarted without
affecting the other one:

| Part | ROS master | tmux session | Contents |
|---|---|---|---|
| Simulation | `localhost:11311` | `maris_sim` | COLA2 Sparus II simulation, rosbridge (port 9091), IQUAview |
| Replay | `localhost:11312` | `maris_replay` | Replay of the recorded mission in RViz |

| Alias | Equivalent command | Typical duration |
|---|---|---|
| `maris_prepare` | `demo_taller.sh prepare` | 1–5 min (once) |
| `maris_sim` | `demo_taller.sh start sim` | ~5 s (+ ~30 s until IQUAview is shown) |
| `maris_replay_layers` | `demo_taller.sh start replay` + `play` | ~15–20 s |
| `maris_replay_paused` | `demo_taller.sh start replay` | ~15–20 s |
| `maris_replay_camera` | `DATASET=optical PROFILE=camera demo_taller.sh start replay` + `play` | ~15–20 s |
| `maris_replay_multibeam` | `DATASET=optical PROFILE=multibeam demo_taller.sh start replay` + `play` | ~15–20 s |
| `maris_replay_sss [cabrera\|wrecks\|pipe\|harbour]` | `DATASET=sss\|wrecks\|pipe\|harbour PROFILE=sss demo_taller.sh start replay` + `play` | ~15–20 s |
| `maris_start` | `demo_taller.sh start all` | ~20 s |
| `maris_play` | `demo_taller.sh play` | immediate (data ~2 s later) |
| `maris_pause` | `demo_taller.sh pause` | immediate |
| `maris_restart` | `demo_taller.sh restart` | ~15–20 s |
| `maris_status` | `demo_taller.sh status` | immediate |
| `maris_sim_stop` | `demo_taller.sh stop sim` | ~15 s |
| `maris_replay_stop` | `demo_taller.sh stop replay` | up to ~15 s |
| `maris_stop` | `demo_taller.sh stop all` | ~15–30 s |
| `maris_record_replay` | `demo_taller.sh record-replay` | ~15 min |
| `maris_record_screen` | `demo_taller.sh record-screen` | as requested (180 s by default) |

## Preparation

### `maris_prepare`

Prepares everything the demo needs so that it can then run without network.
Run it once, with network, on the computer used for the presentation, and
again if the mission or the screen resolution changes. Steps:

1. Checks the requirements: mission folder with `sparus2_*.bag` files, ROS
   packages (`maris_dataviz`, `cola2_sparus2`, `sparus2_description`,
   `rosbridge_server`), IQUAview sources and the tools `tmux`, `ffmpeg`,
   `xdpyinfo` and `ssh`.
2. Exports the mission executed at sea (`export_mission.py`) to
   `~/.ros/maris_dataviz_cache/workshop_demo/mission.xml`, without the payload
   actions and with park steps capped at 10 s (`MAX_PARK`). It also writes
   `sim_params.yaml`: NED origin of the dive, initial pose 15 m before the
   first waypoint and simulated seafloor depth.
3. Copies the mission to the missions folder of `cola2_sparus2` as
   `workshop_demo.xml`, where the COLA2 captain loads it.
4. Runs a short replay without RViz to download the aerial orthophoto and
   cache it (`~/.ros/maris_dataviz_cache/satellite/`).
5. Writes the orthophoto as a GeoTIFF and a QGIS project for IQUAview with the
   orthophoto and the mission. With `BASEMAP=1` (default) the project also
   gets an offline aerial base map of Mallorca and Cabrera
   (`export_basemap.py`, PNOA tiles at zoom `BASEMAP_ZOOM`, 15 by default:
   ~4.8 m/px; the first run downloads for ~10–20 min, later runs reuse the
   file in `~/.ros/maris_dataviz_cache/basemap/`).
6. Creates a separate IQUAview configuration in
   `~/.ros/maris_dataviz_cache/workshop_demo/iquaview_home` (the user's
   IQUAview settings are not modified): vehicle at `127.0.0.1`, missions
   folder of `cola2_sparus2`, map centred on the mission, antenna
   `127.0.0.1`, and an `ntpdate` wrapper that reports a zero clock offset for
   the local simulated vehicle. It adds the host key of `127.0.0.1` to
   `~/.ssh/known_hosts` if missing and checks passwordless `ssh 127.0.0.1`
   (IQUAview transfers missions by SFTP).
7. Writes the RViz configuration sized to the current screen
   (`$DISPLAY`, or `SCREEN=WIDTHxHEIGHT`).

It also caches the side-scan surveys of `maris_replay_sss` (Cabrera and the
three Portopí surveys) when their bags are present.

It ends with `demo_taller: ready.`.

## Part 1: simulation + IQUAview

### `maris_sim`

Starts the simulation part in the tmux session `maris_sim`:

- window `sim`: `demo_sim.launch`, that is, the standard COLA2 simulation of
  `cola2_sparus2` with rosbridge for IQUAview, aligned with the recorded dive
  (parameters of `sim_params.yaml`). The vehicle waits at the surface, 15 m
  before the first waypoint.
- window `iquaview`: IQUAview, once rosbridge accepts connections. It opens
  the orthophoto of Andratx with the mission `workshop_demo` drawn on it.

Indicators: *Master* and *COLA2* green; *Vehicle* red (it monitors a server of
the real vehicle computer that is not part of the simulation).

Flow in IQUAview: *Vehicle > Monitor AUV Pose* → *Vehicle > Enable Thrusters*
→ select the `workshop_demo` layer → *Vehicle > Execute Mission > Transfer and
Execute Mission* (or *Execute Remote Mission...* > `workshop_demo.xml`). New
missions (*Mission > New Mission*) are run the same way.

It refuses to start if `maris_prepare` has not been run, if the session is
already running or if port 11311 is in use.

The mission is executed from IQUAview. Emergency fallback without IQUAview
(no alias): `demo_taller.sh execute` enables the thrusters and starts
`workshop_demo.xml` directly.

### `maris_sim_stop`

Stops IQUAview and the simulation (Ctrl-C to every window of `maris_sim`,
waits up to 15 s, closes the session and kills what is left). The replay is
not affected.

## Part 2: replay

### `maris_replay_layers`

Starts the replay part in the tmux session `maris_replay` and plays it: the
replay of the Andratx mission at 5x (`RATE`) in RViz, full screen. It
fast-forwards to the start of the sensor data (~15 s) and then plays; the
layers fill in as the data arrive.

### `maris_replay_camera`

Camera replay of Andratx (`replay_camera.launch`): each image is projected on
the seafloor as the vehicle acquires it, building the photo mosaic, with the
vehicle, the camera footprint, the live camera image and the Mission data panel.

### `maris_replay_multibeam`

Multibeam layer view of Andratx (`replay_multibeam.launch`): the multibeam
bathymetry mesh (top, true depth) and the raw soundings coloured by
intensity (below), both built while the data are acquired, with the vehicle,
the live swath and the Mission data panel.

### `maris_replay_paused`

Same as `maris_replay_layers` but waits **paused** at the start of the data, ready
for the talk; `maris_play` starts it. The view is almost empty until then.

Default view (`PROFILE=layers`, `replay_layers.launch`): the data products of
the same area stacked in z, from top to bottom:

1. Bathymetry textured with the camera images (fusion of both sensors).
2. Multibeam bathymetry (3D, coloured by depth).
3. Multibeam backscatter (acoustic return intensity).
4. Camera images projected on the seafloor.

With the vehicle, its trail, the live multibeam swath and, on the right, the
camera image. `PROFILE=demo maris_replay_layers` shows instead the data at their true
depth on the satellite orthophoto.

It refuses to start if the session is already running or port 11312 is in use.

### `maris_replay_sss [cabrera|wrecks|pipe|harbour]`

Starts and plays the replay of a side-scan sonar survey, with the view of
`config/sss.rviz`: side-scan mosaic on the satellite orthophoto, the
waterfall and the mission data on the right.

- `cabrera` (default): survey of 28 Oct 2025 in Cabrera
  (`bagfiles/cabrera/2025_10_28/10_56_48`).
- `wrecks`: survey of shipwrecks in Portopí, 7 May 2026
  (`bagfiles/portopi/2026_05_07/07_11_17`, navigation and side-scan bags).
  It starts at second 180 of the bags, just before the first wreck (the
  side-scan records from ~150 s). Several hulls appear on the port side
  between ~195 s and ~590 s of the bags.
- `pipe`: survey along an underwater pipeline in Portopí, 4 May 2026
  (`bagfiles/portopi/2026_05_04/09_48_57`). The longest survey (~31 min of
  side-scan); the pipeline shows as a long line during the first ~9 min
  and again at the end, flat seafloor in between.
- `harbour`: lawnmower survey of a harbour basin in Portopí, 6 May 2026
  (`bagfiles/portopi/2026_05_06/11_07_51`), an example of a harbour
  mission: quay walls and objects on the seafloor of the basin (~12 min).
  Its lines overlap a lot (50 m range in a narrow basin), so it is shown as
  a fused mosaic (`sss_mosaic:=fused`): each spot of the seafloor keeps the
  sample nearest to a track line, turns and the nadir zone are left out, and
  only the first 30 m from the track are used.

`maris_restart` keeps the survey chosen.

### Mission data panel

The image panel at the bottom right (`stats_panel.py`) shows the figures of
the mission as it is replayed, only those with data: mission time,
distance travelled, depth, altitude above the seafloor, seafloor mapped by
the multibeam and soundings received, camera images and area photographed,
side-scan pings and area covered. It is rendered at the size of its dock.

### Full screen

The RViz window opens full screen, without the tool bar (`FULLSCREEN=1`).
**F11** in the RViz window toggles full screen. With an extended desktop
(projector not mirrored) set the size of the projector: `SCREEN=1920x1080`.

### Space / Enter in RViz

While the RViz window has the focus (click on it once), **Space** or
**Enter** toggles the replay between paused and playing, like
`maris_play` / `maris_pause`. The keys are captured only in the RViz window
(window `keys` of the `maris_replay` session, `replay_keys.py`); in IQUAview
or any other window they work as usual.

### `maris_play` / `maris_pause`

Resume / pause the replay (service `pause_playback` of the player). The data
appear ~2 s after `maris_play`. They report an error if the replay is still
opening the bags or has finished (then use `maris_restart`).

### `maris_restart`

Restarts the replay from the start of the data, paused, regenerating the RViz
configuration. Wait for `replay restarted (paused)`. The simulation is not
affected.

### `maris_replay_stop`

Stops the replay and RViz. The simulation is not affected.

## Both parts

### `maris_start`

`maris_sim` followed by `maris_replay_paused` (the setup for the talk).

### `maris_stop`

`maris_sim_stop` followed by `maris_replay_stop`.

### `maris_status`

Shows the tmux sessions and their windows, the number of nodes of each ROS
master and whether rosbridge is up. Example with everything running:

```
demo_taller: tmux maris_sim: control sim iquaview
demo_taller: tmux maris_replay: control replay keys
demo_taller: master 11311: <N> nodes
demo_taller: master 11312: <N> nodes
demo_taller: rosbridge: up
```

To watch the output of a part: `tmux attach -t maris_sim` (or `maris_replay`);
detach with Ctrl-b d.

## Plan B videos

### `maris_record_replay [OUT.mp4]`

Records the replay of the whole mission to a video of ~105 s (`REC_SECONDS`)
with the current view (`PROFILE`). RViz runs in a nested X server (Xephyr,
display `:5`) with its own ROS master (port 11313), so it can run alongside
the demo and other windows do not appear in the video. Default output:
`bagfiles/videos/workshop_replay.mp4`, H.264 1280x720 (~20 MB).

### `maris_record_screen [OUT.mp4] [SECONDS]`

Records the screen (`$DISPLAY`) at 15 fps, e.g. while doing the IQUAview flow
in a rehearsal. Defaults: `bagfiles/videos/workshop_iquaview.mp4`, 180 s;
Ctrl-C stops earlier.

## Settings

Environment variables read by all the aliases (defaults in brackets), e.g.
`RATE=10 maris_replay_layers`:

| Variable | Description |
|---|---|
| `DATASET` (`optical`) / `MISSION_DIR` | Mission to use: `optical` (Andratx), `sss` (Cabrera), `wrecks`, `pipe`, `harbour` (Portopí) |
| `RATE` (5) | Replay rate |
| `START` (0; 180 with `wrecks`) | Seconds skipped at the start of the bags |
| `PROFILE` (`layers`) | Replay view: `layers`, `demo`, `optical`, `full` |
| `SCREEN` (size of `$DISPLAY`) | `WIDTHxHEIGHT` of the RViz window |
| `REPLAY_ARGS` (empty; fused range 35 m with `wrecks`, 30 m with `harbour`) | Extra arguments of the replay launch file |
| `IMAGE_FRACTION` (0.28 with `layers`, 0.34 otherwise) | Width fraction of the image panels on the right |
| `FULLSCREEN` (1) | RViz full screen, without tool bar |
| `BASEMAP` (1) / `BASEMAP_ZOOM` (15) | Offline base map of the IQUAview project and its zoom |
| `MAX_PARK` (10) | Cap of the park steps of the simulated mission, seconds |
| `REC_SECONDS` (105) | Length of the replay video, seconds |

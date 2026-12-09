# maris_dataviz_ws

ROS Noetic workspace to replay raw bagfiles of the Orat (Sparus II) AUV and
visualize them in RViz in 3D:

- **Navigation**: vehicle model, travelled trail, altitude line and telemetry.
- **Mission plan**: COLA2 mission (goto / section / park) with altitude-referenced
  legs placed over the measured seafloor.
- **Camera**: down-looking stereo images undistorted, colour-enhanced and
  projected on the seafloor as a growing textured photomosaic.
- **Side-scan sonar**: slant-range corrected, gain-normalised pings projected on
  the seafloor as a textured mosaic, plus a scrolling waterfall.
- **Multibeam**: incremental hill-shaded bathymetry grid, live swath and beam fan.
- **Textured bathymetry**: camera images projected onto the multibeam surface
  (3D photomosaic of the real seafloor relief).
- **Satellite layer**: aerial orthophoto of the area draped below
  the measured seafloor, as a reference background.

**Optical profile** — camera photomosaic and multibeam bathymetry (Andratx, lawnmower survey):

![Optical profile](docs/images/optical.jpg)

**SSS profile** — side-scan sonar mosaic and waterfall (Cabrera):

![SSS profile](docs/images/sss.jpg)

**Mission areas from afar** — satellite layer under the data (Andratx, Cabrera):

![Optical mission area](docs/images/optical_overview.jpg)

![SSS mission area](docs/images/sss_overview.jpg)

The RViz layout adapts to the data in the mission (`sss`, `optical` or `full`).
The camera stays fixed on the mission area (TF frame `mission_view`, centre of
the mission) while the vehicle moves and the maps are built; set the view's
Target Frame to `sparus2/base_link` to follow the vehicle instead.
In the optical layout the flat photo mosaic is disabled in favour of the
textured bathymetry (it can be re-enabled from the Displays panel),
and the part of the mission before data collection starts is fast-forwarded.

## Contents

| Path | Description |
|---|---|
| `src/maris_dataviz` | Replay and visualization package |
| `src/sparus2_stack` | COLA2 packages of the Sparus II and IQUAview (third-party, cloned locally, not versioned) |

## Requirements

- Ubuntu 20.04, ROS Noetic (`rviz`, `rosbag`, `tf2_ros`, `compressed_image_transport`)
- Python 3: `numpy`, `scipy`, `opencv-python`, `PyYAML`
- For video recording: `ffmpeg` and `xserver-xephyr`

Vendor message packages (COLA2, sonar drivers) are **not** required for the
replay: custom messages are decoded with the definitions stored in the bags.
The vehicle model is the mesh of `sparus2_description`. The
[workshop demo](#workshop-demo) also needs the COLA2 simulation of the
Sparus II and IQUAview.

## Build

```bash
git clone git@github.com:martorelltorres/maris_dataviz_ws.git
cd maris_dataviz_ws
```

The Sparus II packages of COLA2 (release 24.01) go to `src/sparus2_stack`,
following the [COLA2 installation guide](https://bitbucket.org/iquarobotics/cola2_wiki/src/master/basic_installation.md)
(`cola2_lib` is a system library installed separately, as described there):

```bash
mkdir -p src/sparus2_stack && cd src/sparus2_stack
for r in cola2_core cola2_lib_ros cola2_msgs cola2_sparus2 sparus2_description; do
  git clone -b release/24.01 https://bitbucket.org/iquarobotics/$r.git
done
git clone https://bitbucket.org/iquarobotics/iquaview.git   # workshop demo only
touch iquaview/CATKIN_IGNORE
cd ../..
sudo apt install ros-noetic-rosbridge-server ros-noetic-joy
source /opt/ros/noetic/setup.bash
catkin build
source devel/setup.bash
```

For the replay alone, `sparus2_description` and `cola2_lib_ros` are enough.

## Data layout

Bagfiles are not versioned. Each mission is a folder with the bags recorded by
the vehicle:

```
bagfiles/<site>/<date>/<mission>/
  sparus2_<stamp>_0.bag                 navigation, mission, TF (required)
  sparus2_sidescan_<stamp>_0.bag        side-scan sonar
  sparus2_multibeam_<stamp>_0.bag       multibeam
  sparus2_stereo_camera_<stamp>_N.bag   stereo camera (may be split)
  sparus2_<stamp>_0_latlon.csv          optional, used to detect when the vehicle starts moving
```

## Usage

```bash
roslaunch maris_dataviz replay_mission.launch mission_dir:=/path/to/mission_folder
```

Predefined datasets (relative to `bagfiles/`):

```bash
roslaunch maris_dataviz replay_mission.launch dataset:=sss       # cabrera/2025_10_28/10_56_48
roslaunch maris_dataviz replay_mission.launch dataset:=optical   # andratx/2026_07_02/13_52_22
```

Layer view of the camera + multibeam mission: the data products of the same
area stacked in z (bathymetry textured with the camera images, multibeam
bathymetry, multibeam backscatter, camera images), with the vehicle, the live
swath and the camera image (`config/layers.rviz`):

```bash
roslaunch maris_dataviz replay_layers.launch            # dataset:=optical by default
roslaunch maris_dataviz replay_layers.launch rate:=5 layer_spacing:=20
```

Multibeam layer view: the bathymetry mesh and the raw soundings coloured by
intensity stacked in z, both built while the data are acquired, with the
vehicle and the live swath (`config/multibeam.rviz`):

```bash
roslaunch maris_dataviz replay_multibeam.launch         # dataset:=optical by default
```

Camera replay: the images projected on the seafloor as they are acquired,
with the vehicle, the camera footprint and the live image (`config/camera.rviz`):

```bash
roslaunch maris_dataviz replay_camera.launch            # dataset:=optical by default
```

Main arguments:

| Argument | Default | Description |
|---|---|---|
| `rate` | `1.0` | Playback rate |
| `start` / `duration` | `0` | Seconds to skip / to play (0 = all) |
| `skip_to_data` | `true` | Fast-forward (navigation only) until sensor data collection starts |
| `wait_motion` | `true` | Also wait until the vehicle starts moving |
| `ff_rate` | `20` | Fast-forward rate |
| `profile` | `auto` | RViz layout: `auto`, `sss`, `optical`, `full` |
| `camera` / `sss` / `multibeam` | `true` | Enable each sensor |
| `textured_bathymetry` | `true` | Texture the bathymetry with the camera images (needs camera and multibeam) |
| `satellite` | `true` | Aerial orthophoto under the seafloor data (needs internet the first time) |
| `layers` | `false` | Exploded view: textured bathymetry, bathymetry, backscatter and camera images stacked in z (`layer_spacing`, `layer_images_gap`, `layer_label_*`) |
| `camera_side` | `port` | Stereo camera used for projection |
| `mission_line_width` | `0.25` | Width of the mission legs (m) |
| `loop` / `pause` | `false` | Loop playback / start paused |
| `sss_mosaic` | `fused` | Side-scan mosaic: `strips` (strips in order of arrival) or `fused` (each grid cell keeps the sample nearest to a track line; turns, no-signal samples and the nadir zone left out) |
| `sss_fused_range` | `0` | With `fused`, ground range used from the track, m (0 = whole range) |
| `sss_fused_cell` | `0.12` | With `fused`, grid cell size, m |
| `stats` | `true` | Panel with the mission data, image topic `/maris_dataviz/stats/image` (`stats_width` × `stats_height`, 640 × 470 px) |

Pause and resume:

```bash
rosservice call /player/pause_playback true
rosservice call /player/pause_playback false
```

## Recording a video

```bash
rosrun maris_dataviz record_mission.sh OUTPUT.mp4 PROFILE [launch args]
rosrun maris_dataviz record_mission.sh ~/videos/sss.mp4 sss dataset:=sss duration:=600
```

RViz runs in a nested X server (Xephyr) with its own ROS master, so the
recording is independent of the desktop. Bags are played at `REC_RATE`
(default 0.5) and the video is re-timed to `REC_SPEEDUP` times the real mission
speed (default 1). Other settings: `REC_SIZE` (1920x1080), `REC_SCALE` (height of the final video, default `REC_SIZE`), `REC_FPS` (30), `REC_CRF` (14),
`REC_RVIZ` (RViz config to use instead of the profile's), `REC_LAUNCH`
(launch file; `replay_layers.launch` for the `layers` profile,
`replay_mission.launch` otherwise).

```bash
REC_RATE=1 REC_SPEEDUP=10 rosrun maris_dataviz record_mission.sh ~/videos/sss_x10.mp4 sss dataset:=sss
```

## Nodes

| Node | Role |
|---|---|
| `play_mission.py` | Finds the mission bags and plays them with `rosbag play --clock` |
| `nav_relay.py` | TF tree (world, world_ned, vehicle, sensors), vehicle model, trail, altitude |
| `mission_viz.py` | Mission plan markers (legs on a separate topic), sea surface and `mission_view` frame |
| `camera_projector.py` | Seafloor photomosaic and camera footprint |
| `sss_projector.py` | Side-scan mosaic and waterfall |
| `multibeam_mapper.py` | Bathymetry grid, swath fan, raw soundings and backscatter mosaic |
| `satellite_layer.py` | Aerial orthophoto mesh under the mission area |
| `textured_bathymetry.py` | Multibeam bathymetry textured with camera keyframes |
| `rviz_profile.py` | Starts RViz with the configuration matching the data |
| `export_mission.py` | Mission of a dive as IQUAview / COLA2 XML, and simulator parameters aligned with it |
| `export_orthophoto.py` | Cached orthophoto of a mission as a GeoTIFF (and QGIS project) |

Projections assume a flat seafloor below the vehicle at the measured altitude.
Mosaic tiles are written to `~/.ros/maris_dataviz_cache/`.

## Multibeam

Besides the bathymetry mesh, `multibeam_mapper.py` publishes two products of
the same swaths, available in the Multibeam group of the optical and full
layouts (disabled by default; enable them from the Displays panel):

- **Raw soundings** (`/maris_dataviz/multibeam/points`): the soundings in the
  world frame, accumulated as the vehicle advances, thinned by
  `~points_swath_decimation` (4) and `~points_beam_decimation` (2). Two
  displays show them coloured by depth or by intensity.
- **Backscatter** (`/maris_dataviz/multibeam/backscatter`): mosaic of the
  acoustic return intensity, gridded like the bathymetry and draped over it.
  Intensities are normalised by beam angle, so the mosaic shows the seafloor
  type (rock, sand, seagrass) rather than the across-track trend.

Both use the same colour scale (dark purple: weak return, light yellow:
strong return). The raw soundings are heavy for RViz without GPU acceleration.

## Satellite layer

`satellite_layer.py` (disable with `satellite:=false`) downloads the map tiles covering the
mission area plus a margin (`~margin`, 100 m), stitches them (highest zoom up to
`~max_zoom` 19 that fits a `~max_texture` of 4096 px) and publishes a textured mesh
that follows the seafloor measured during the mission (depth + altitude),
`~depth_offset` (3 m) below it so mosaics and bathymetry stay on top. Tiles are
cached in `~/.ros/maris_dataviz_cache/satellite/`.

The default source is the PNOA orthophoto (Spain only), "PNOA cedido por
© Instituto Geográfico Nacional", CC BY 4.0. Other XYZ sources can be set with
`~tile_url` (`{z}`, `{x}`, `{y}` placeholders), subject to their own terms. The image
shows the sea surface: the seabed is only visible in clear, shallow water.

## Workshop demo

`scripts/demo_taller.sh` runs a live demo in two independent parts, each in
its own tmux session and ROS master:

- **`sim`: simulation + IQUAview** (master 11311, session `maris_sim`): the
  COLA2 simulation of the Sparus II (`cola2_sparus2`, unmodified) and
  IQUAview, with the mission executed at sea loaded on the orthophoto of the
  area. The simulation is aligned with the recorded dive: same NED origin,
  vehicle starting at the surface 15 m before the first waypoint, flat
  simulated seafloor at the mean depth of the dive. Missions of any type
  can be planned in IQUAview and executed in the simulation.
- **`replay`: recorded data** (master 11312, session `maris_replay`): the
  replay of the same mission in RViz, full screen, paused until the
  presenter starts it. The default view (`PROFILE=layers`) is the layer view
  of `replay_layers.launch`; `PROFILE=demo` shows the data at true depth on
  the satellite layer. `DATASET=sss` (Cabrera), `wrecks` (Portopí
  shipwrecks), `pipe` (Portopí pipeline) or `harbour` (Portopí harbour basin)
  with `PROFILE=sss` replay a side-scan survey. A panel shows
  the mission data (time, distance, depth, area mapped, images, soundings,
  pings) as the replay advances.

Both masters run on `localhost`; no network is needed after `prepare`.

```bash
cd ~/maris_dataviz_ws
src/maris_dataviz/scripts/demo_taller.sh prepare        # once, with network
src/maris_dataviz/scripts/demo_taller.sh start          # both parts (or: start sim / start replay)
src/maris_dataviz/scripts/demo_taller.sh play           # replay: play / pause / restart
src/maris_dataviz/scripts/demo_taller.sh stop           # both parts (or: stop sim / stop replay)
```

Shell aliases for every command (`maris_sim`, `maris_replay_layers`, `maris_play`,
...; described in `docs/demo_aliases.md`):

```bash
echo 'source ~/maris_dataviz_ws/src/maris_dataviz/scripts/demo_aliases.bash' >> ~/.bashrc
```

| Command | Description |
|---|---|
| `prepare` | Exports the mission and simulator parameters, fills the satellite / seafloor caches, writes the orthophoto GeoTIFF, the offline base map, an IQUAview configuration and the full-screen RViz configuration |
| `start [sim\|replay\|all]` | Starts a part (default both) |
| `stop [sim\|replay\|all]` | Stops a part (default both) |
| `execute` | Runs the mission in the simulation without IQUAview (fallback) |
| `play` / `pause` / `restart` | Controls the replay (Space / Enter in the RViz window also toggle pause, F11 full screen) |
| `status` | Shows what is running |
| `record-replay [OUT.mp4]` | Video of the replay of the whole mission in ~`REC_SECONDS` (105 s) |
| `record-screen [OUT.mp4] [SECONDS]` | Screen recording (e.g. IQUAview during a rehearsal) |

Settings (environment variables): `DATASET` (`optical`; `sss`, `wrecks`, `pipe`, `harbour`) or `MISSION_DIR`,
`RATE` (5), `START` (0; 180 with `wrecks`), `PROFILE` (`layers`; or `demo`, `optical`, `full`),
`MAX_PARK` (10 s, cap of the park steps of the simulated mission), `SCREEN`
(`WIDTHxHEIGHT` of the RViz window, default the size of `$DISPLAY`),
`IMAGE_FRACTION` (width of the image panels: 0.28 with `layers`, 0.34 otherwise),
`FULLSCREEN` (1: RViz full screen without tool bar), `BASEMAP` (1: offline
aerial base map of Mallorca and Cabrera in the IQUAview project, built by
`export_basemap.py`) and `BASEMAP_ZOOM` (15).

IQUAview opens a project with the orthophoto and the mission
(`workshop_demo.xml`). To run it: *Vehicle > Monitor AUV Pose* (connects to
the simulation), *Vehicle > Enable Thrusters*, *Vehicle > Execute Mission >
Execute Remote Mission...* and select `workshop_demo.xml`. A mission
planned or edited in IQUAview (*Mission > New Mission*, or the loaded one) is
sent and run by selecting its layer and *Vehicle > Execute Mission >
Transfer and Execute Mission*. IQUAview runs with its own settings in
`~/.ros/maris_dataviz_cache/workshop_demo/iquaview_home` (vehicle at
127.0.0.1, missions folder of `cola2_sparus2`, map of the mission area), so
the user's IQUAview configuration is not modified.

Notes:

- The payload actions of the recorded mission (camera, multibeam and logging
  services) do not exist in the simulation: `export_mission.py` drops them
  unless `--keep-actions` is given.
- The simulation raises the teleoperation link timeout of the safety
  supervisor (`teleoperation_link_timeout`, 24 h instead of 60 s) so that the
  idle vehicle does not abort before IQUAview connects.
- IQUAview checks the clock of the vehicle with `ntpdate -q VEHICLE_IP`.
  The simulated vehicle shares the clock of the computer, so IQUAview gets an
  `ntpdate` wrapper that reports a zero offset for 127.0.0.1 (other hosts
  use the real `ntpdate`).
- The *Vehicle* indicator of IQUAview stays red: it monitors
  `iquaview_server` on the vehicle computer, which is not part of the
  simulation. *Master* (ping to the antenna, set to 127.0.0.1) and *COLA2*
  (rosbridge) are green.

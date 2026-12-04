# Workshop demo checklist

Script: `src/maris_dataviz/scripts/demo_taller.sh` (see README, "Workshop demo").
`D=~/maris_dataviz_ws/src/maris_dataviz/scripts/demo_taller.sh`

## Days before (with network)

- [ ] `catkin build` succeeds; `rospack find cola2_sparus2 sparus2_description rosbridge_server` resolve.
- [ ] `$D prepare` ends with `ready.`. It exports the mission, the simulator
      parameters, the orthophoto (GeoTIFF) and the IQUAview / RViz configurations.
- [ ] Passwordless `ssh 127.0.0.1` works (IQUAview lists the vehicle missions by SFTP).
- [ ] Full rehearsal on the presentation laptop: `$D start`, IQUAview flow,
      `$D play`, `$D stop`.
- [ ] Plan B videos recorded and played once (H.264, < 20 MB each):
  - [ ] Replay: `$D record-replay` (~1:45, `bagfiles/videos/workshop_replay.mp4`).
  - [ ] IQUAview: `$D record-screen bagfiles/videos/workshop_iquaview.mp4 180`
        while doing the IQUAview flow.
- [ ] Copy of the videos on a USB drive.

## At the venue (no network needed)

- [ ] Projector connected and resolution set **before** `start`
      (the RViz window is sized to the screen; or `SCREEN=1280x720 $D start`).
- [ ] Screen blanking and notifications off.
- [ ] `$D start` (~15 s until `started`). `$D status`: both masters up, rosbridge up.
- [ ] IQUAview window shows the orthophoto of the mission area; RViz shows
      the satellite layer and the mission legs, replay paused.
- [ ] Windows placed: IQUAview for demo 1, RViz for demo 2.

## Demo 1: IQUAview + simulation (3 min)

1. Open the mission file `~/.ros/maris_dataviz_cache/workshop_demo/mission.xml`
   in IQUAview; show the legs and the parameters (altitude 3 m, 0.5 m/s, lawnmower).
2. Connect to the vehicle; enable thrusters.
3. Execute mission `workshop_demo.xml`; confirm the time synchronisation dialog.
4. The vehicle moves within ~5 s and reaches the first waypoint in ~25 s.
- Fallback if IQUAview fails: `$D execute` (same mission, without IQUAview).

## Demo 2: replay (3 min)

1. `$D play` (data appear ~2 s later). `$D pause` / `$D play` to comment.
2. Toggle displays only if needed (textured bathymetry, backscatter).
- `$D restart` returns to the start of the data (paused; wait for `replay restarted`).
- Fallback: play `workshop_replay.mp4`.

## After

- [ ] `$D stop` (~15 s).

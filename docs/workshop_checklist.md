# Workshop demo checklist

Script: `src/maris_dataviz/scripts/demo_taller.sh` (see README, "Workshop demo").
`D=~/maris_dataviz_ws/src/maris_dataviz/scripts/demo_taller.sh`
Aliases (`scripts/demo_aliases.bash`, see `docs/demo_aliases.md`): `maris_sim`,
`maris_replay_layers` (starts playing), `maris_replay_paused`,
`maris_replay_sss [cabrera|wrecks|pipe|harbour]`, `maris_start` (sim + paused
replay), `maris_play`, `maris_pause`, `maris_restart`, `maris_status`,
`maris_sim_stop`, `maris_replay_stop`, `maris_stop`.

## Days before (with network)

- [ ] `catkin build` succeeds; `rospack find cola2_sparus2 sparus2_description rosbridge_server` resolve.
- [ ] `$D prepare` ends with `ready.`. It exports the mission, the simulator
      parameters, the orthophoto (GeoTIFF) and the IQUAview / RViz configurations.
- [ ] Passwordless `ssh 127.0.0.1` works (IQUAview transfers and lists the
      vehicle missions by SFTP).
- [ ] Full rehearsal on the presentation laptop: `$D start`, IQUAview flow,
      `$D play`, `$D stop`.
- [ ] Plan B videos recorded and played once (H.264, < 20 MB each):
  - [ ] Replay: `$D record-replay` (~1:45, `bagfiles/videos/workshop_replay.mp4`).
  - [ ] IQUAview: `$D record-screen bagfiles/videos/workshop_iquaview.mp4 180`
        while doing the IQUAview flow.
- [ ] Copy of the videos on a USB drive.

## At the venue (no network needed)

- [ ] Projector connected and resolution set **before** `start`
      (the RViz window is sized to the screen; or `SCREEN=1280x720 $D start`;
      with an extended desktop, always `SCREEN=` the projector size).
- [ ] RViz full screen (F11 toggles it).
- [ ] Screen blanking and notifications off.
- [ ] `$D start` (~20 s until `replay started`). `$D status`: both masters up, rosbridge up.
      Each part can also be started / stopped alone: `$D start sim`, `$D stop replay`, ...
- [ ] IQUAview shows the orthophoto and the mission `workshop_demo`;
      indicators Master and COLA2 green (Vehicle stays red in simulation).
- [ ] RViz shows the layer view, replay paused.
- [ ] Windows placed: IQUAview for demo 1, RViz for demo 2.

## Demo 1: IQUAview + simulation (3 min)

1. Show the mission on the map and its parameters (altitude 3 m, 0.5 m/s, lawnmower).
2. *Vehicle > Monitor AUV Pose*: depth, altitude, battery and heading appear;
   time sync `Yes`.
3. *Vehicle > Enable Thrusters*.
4. Select the `workshop_demo` layer, *Vehicle > Execute Mission > Transfer and
   Execute Mission* (or *Execute Remote Mission...* > `workshop_demo.xml`).
5. Status `Executing mission, waypoint 1/37`; the vehicle moves within ~5 s
   and reaches the first waypoint in ~25 s.
- Optional: plan a new mission (*Mission > New Mission*) and run it the same way.
- Fallback if IQUAview fails: `$D execute` (same mission, without IQUAview).

## Demo 2: replay (3 min)

1. Click once on RViz, then **Space** (or Enter) to play / pause; or
   `maris_play` / `maris_pause`. Data appear ~2 s after playing.
2. Layers, top to bottom: bathymetry + images (fusion), multibeam bathymetry,
   multibeam backscatter, camera images; camera image on the right.
- Mission data panel (bottom right): area mapped, images, soundings grow live.
- `$D restart` returns to the start of the data (paused; wait for `replay restarted`).
- Side-scan: `maris_replay_stop`, then `maris_replay_sss wrecks` (shipwrecks
  of Portopí), `pipe` (pipeline), `harbour` (harbour basin) or `cabrera`.
- Fallback: play `workshop_replay.mp4`.

## After

- [ ] `$D stop` (~15 s).

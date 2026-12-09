#!/usr/bin/env bash
# Live demo of a recorded Sparus II mission, in two independent parts:
#   sim     COLA2 simulation of the vehicle + IQUAview (ROS master 11311,
#           tmux session maris_sim): the mission executed at sea is loaded in
#           IQUAview and in the simulator, aligned with the real dive (same
#           NED origin, start next to the first waypoint). New missions can be
#           planned in IQUAview and sent to the simulated vehicle.
#   replay  Replay of the recorded data in RViz (ROS master 11312, tmux
#           session maris_replay), paused until `play`. Default view: the
#           data layers stacked in z (textured bathymetry, bathymetry,
#           backscatter, camera images).
# Both masters are local (ROS_HOSTNAME=localhost): no network is needed once
# `prepare` has filled the caches.
#
# Usage: demo_taller.sh COMMAND
#   prepare        export the mission, fill the caches, write the configs
#                  (run once, with network, before the demo)
#   start [PART]   start a part (sim | replay | all, default all); with
#                  DATASET=sss (Cabrera), wrecks (Portopi shipwrecks), pipe
#                  (Portopi pipeline) or harbour (Portopi harbour basin) and
#                  PROFILE=sss, start replay replays a side-scan survey
#   execute        enable thrusters and run the mission in the simulator
#                  without IQUAview (fallback)
#   play | pause   resume / pause the replay (or Space / Enter in the RViz window)
#   restart        restart the replay from the beginning (paused)
#   stop [PART]    stop a part (sim | replay | all, default all)
#   status         show what is running
#   record-replay [OUT.mp4]   recorded video of the replay (plan B)
#   record-screen [OUT.mp4] [SECONDS]   screen recording, e.g. of IQUAview
#                  during a rehearsal (plan B)
#
# Configuration (environment variables, defaults below).

DATASET=${DATASET:-optical}          # optical | sss | wrecks | pipe | harbour (ignored if MISSION_DIR is set)
MISSION_DIR=${MISSION_DIR:-}         # folder with the sparus2_*.bag files of a mission
RATE=${RATE:-5}                      # replay rate
REPLAY_ARGS=${REPLAY_ARGS:-}              # extra arguments of the replay launch file
START=${START:-}                     # seconds skipped at the start of the bags (default 0; wrecks 180)
PROFILE=${PROFILE:-layers}           # RViz view: layers (stacked data layers) | multibeam (bathymetry + raw soundings layers) | camera (photo mosaic) | demo | optical | full
MAX_PARK=${MAX_PARK:-10}             # cap of park (wait) steps in the simulated mission, seconds
MISSION_NAME=${MISSION_NAME:-workshop_demo.xml}
VEHICLE_PACKAGE=${VEHICLE_PACKAGE:-cola2_sparus2}
IQUAVIEW_DIR=${IQUAVIEW_DIR:-}       # IQUAview source folder (default: src/sparus2_stack/iquaview)
IQUAVIEW_CONFIG=${IQUAVIEW_CONFIG:-$HOME/.iquaview/app.config}
AUV_CONFIG=${AUV_CONFIG:-}           # IQUAview vehicle config (default: last_auv_config_xml of IQUAVIEW_CONFIG)
IMAGE_FRACTION=${IMAGE_FRACTION:-}   # width fraction of the camera image panel (default 0.28 layers, 0.34 others)
BASEMAP=${BASEMAP:-1}                # 1: prepare also builds the offline base map for IQUAview
BASEMAP_ZOOM=${BASEMAP_ZOOM:-15}     # zoom of the base map (15 = ~4.8 m/px, ~250 MB)
FULLSCREEN=${FULLSCREEN:-1}          # 1: RViz full screen, without tool bar (F11 in RViz toggles)
SCREEN=${SCREEN:-}                   # WIDTHxHEIGHT of the RViz window (default: primary monitor)
REC_SECONDS=${REC_SECONDS:-105}      # target length of the plan B replay video
SIM_PORT=11311
REPLAY_PORT=11312
SIM_SESSION=maris_sim
REPLAY_SESSION=maris_replay

set -eo pipefail
[ -n "$IMAGE_FRACTION" ] || { [[ "$PROFILE" =~ ^(layers|multibeam)$ ]] && IMAGE_FRACTION=0.28 || IMAGE_FRACTION=0.34; }
WS=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
CACHE=$HOME/.ros/maris_dataviz_cache/workshop_demo
IQ_HOME=$CACHE/iquaview_home
STATE=$CACHE/replay_state            # paused | playing (absent while the replay is not ready)
REPLAY_ENV=$CACHE/replay_env         # settings of the running replay (used by restart)
BASEMAP_TIF=$HOME/.ros/maris_dataviz_cache/basemap/mallorca_z$BASEMAP_ZOOM.tif  # Mallorca and Cabrera
SSS_DIR=$WS/bagfiles/cabrera/2025_10_28/10_56_48
WRECKS_DIR=$WS/bagfiles/portopi/2026_05_07/07_11_17  # side-scan survey of shipwrecks
PIPE_DIR=$WS/bagfiles/portopi/2026_05_04/09_48_57    # side-scan survey along a pipeline
HARBOUR_DIR=$WS/bagfiles/portopi/2026_05_06/11_07_51 # side-scan survey of a harbour basin
IQUAVIEW_DIR=${IQUAVIEW_DIR:-$WS/src/sparus2_stack/iquaview}
case "$DATASET" in
  sss) DEFAULT_DIR=$SSS_DIR ;;
  wrecks) DEFAULT_DIR=$WRECKS_DIR; START=${START:-180}  # side-scan data from ~150 s
    REPLAY_ARGS=${REPLAY_ARGS:-sss_mosaic:=fused sss_fused_range:=35} ;;
  pipe) DEFAULT_DIR=$PIPE_DIR ;;
  harbour) DEFAULT_DIR=$HARBOUR_DIR  # overlapping lines: fused mosaic, 30 m from the track
    REPLAY_ARGS=${REPLAY_ARGS:-sss_mosaic:=fused sss_fused_range:=30} ;;
  optical) DEFAULT_DIR=$WS/bagfiles/andratx/2026_07_02/13_52_22 ;;
  *) DEFAULT_DIR= ;;
esac
MISSION_DIR=${MISSION_DIR:-$DEFAULT_DIR}
START=${START:-0}

say() { echo "demo_taller: $*"; }
die() { echo "demo_taller: ERROR: $*" >&2; exit 1; }

# Clean ROS environment: only ROS Noetic and this workspace.
clean_env() {
  env -i HOME="$HOME" USER="$USER" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin TERM="${TERM:-xterm}" \
    DISPLAY="${DISPLAY:-:0}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" LANG="${LANG:-C.UTF-8}" \
    ROS_HOSTNAME=localhost DISABLE_ROS1_EOL_WARNINGS=1 "$@"
}
ros() {  # ros PORT COMMAND...: run a command against one of the local masters
  local port=$1; shift
  clean_env ROS_MASTER_URI="http://localhost:$port" bash --norc --noprofile -c \
    "source '$WS/devel/setup.bash' && $*"
}
window() {  # window SESSION NAME PORT COMMAND: run a command in a tmux window
  local session=$1 name=$2 port=$3 cmd=$4
  local line="source '$WS/devel/setup.bash' && $cmd; echo; echo '[$name exited, Enter to close]'; read -r"
  tmux has-session -t "$session" 2>/dev/null || tmux new-session -d -s "$session" -n control
  tmux new-window -d -t "$session" -n "$name" \
    "env -i HOME='$HOME' USER='$USER' PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin TERM=xterm-256color \
     DISPLAY='${DISPLAY:-:0}' XAUTHORITY='${XAUTHORITY:-$HOME/.Xauthority}' LANG='${LANG:-C.UTF-8}' \
     ROS_HOSTNAME=localhost ROS_MASTER_URI=http://localhost:$port DISABLE_ROS1_EOL_WARNINGS=1 \
     bash --norc --noprofile -c \"$line\""
}
wait_for() {  # wait_for SECONDS DESCRIPTION TEST...
  local t=$1 what=$2; shift 2
  for _ in $(seq "$t"); do "$@" >/dev/null 2>&1 && return 0; sleep 1; done
  die "timeout waiting for $what"
}
port_open() { (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null; }
screen_size() {
  if [ -n "$SCREEN" ]; then echo "$SCREEN"; return; fi
  # RViz opens at the origin: size of the primary monitor (an extended desktop
  # is as wide as all the monitors together), else of the whole screen.
  local size
  size=$(xrandr -d "${DISPLAY:-:0}" 2>/dev/null | awk '/ connected primary / {sub(/\+.*/, "", $4); print $4; exit}')
  [ -n "$size" ] || size=$(xdpyinfo -display "${DISPLAY:-:0}" 2>/dev/null | awk '/dimensions:/ && !d {print $2; d = 1}')
  echo "$size"
}

rviz_config() {  # full-screen RViz config for the current screen
  local size src fs=
  [ "$FULLSCREEN" = 1 ] && fs=--fullscreen
  size=$(screen_size); [ -n "$size" ] || size=1920x1080
  src=$WS/src/maris_dataviz/config/$PROFILE.rviz
  [ -f "$src" ] || die "no RViz config $src"
  ros 0 "python3 '$WS/src/maris_dataviz/scripts/demo_rviz_config.py' '$src' '$CACHE/demo.rviz' \
         ${size%x*} ${size#*x} --image-fraction $IMAGE_FRACTION --stats --stats-size '$CACHE/stats_size' $fs" 2>/dev/null
  echo "$CACHE/demo.rviz"
}

replay_cmd() {
  local launch=replay_mission.launch
  [ "$PROFILE" = layers ] && launch=replay_layers.launch
  [ "$PROFILE" = multibeam ] && launch=replay_multibeam.launch
  [ "$PROFILE" = camera ] && launch=replay_camera.launch
  local w=640 h=470
  [ -f "$CACHE/stats_size" ] && read -r w h < "$CACHE/stats_size"
  echo "roslaunch -p $REPLAY_PORT maris_dataviz $launch mission_dir:='$MISSION_DIR' \
        rate:=$RATE start:=$START pause:=true rviz_config:='$CACHE/demo.rviz' \
        stats_width:=$w stats_height:=$h keys:=false $REPLAY_ARGS"
}

pause_service() {
  ros "$REPLAY_PORT" "rosservice list 2>/dev/null | grep '/pause_playback\$' | head -1"
}

# The replay is ready once the main playback (after the fast-forward to the
# data) has opened its bags and waits paused; the pause service of the
# fast-forward phase must not be used.
replay_ready() {
  tmux capture-pane -p -J -S -3000 -t "$REPLAY_SESSION:replay" 2>/dev/null \
    | awk '/play_mission: playing/ {p = 1} p && /Hit space to toggle paused/ {r = 1} END {exit !r}'
}
wait_replay() {
  local t0=$SECONDS
  for _ in $(seq 240); do replay_ready && return 0; sleep 1; done
  die "the replay is not ready after $((SECONDS - t0)) s (tmux attach -t $REPLAY_SESSION)"
}

# ---------------------------------------------------------------- prepare
iquaview_home() {
  # IQUAview runs with its own HOME so the user's IQUAview settings are not
  # touched: a copy of the app and vehicle configs pointing to the local
  # simulator (127.0.0.1, this user, missions of the vehicle package).
  [ -f "$IQUAVIEW_CONFIG" ] || die "no IQUAview config $IQUAVIEW_CONFIG (run IQUAview once)"
  local auv vpkg
  auv=${AUV_CONFIG:-$(sed -n 's/^last_auv_config_xml: *//p' "$IQUAVIEW_CONFIG")}
  auv=${auv/#\~/$HOME}
  [ -f "$auv" ] || die "no IQUAview vehicle config $auv (set AUV_CONFIG)"
  vpkg=$(ros 0 "rospack find $VEHICLE_PACKAGE")
  mkdir -p "$IQ_HOME/.iquaview" "$IQ_HOME/auv_configs"
  ln -sfn "$HOME/.ssh" "$IQ_HOME/.ssh"
  if [ -d "$HOME/.iquaview/default" ] && [ ! -d "$IQ_HOME/.iquaview/default" ]; then
    cp -a "$HOME/.iquaview/default" "$IQ_HOME/.iquaview/"
  fi
  chmod -R u+w "$IQ_HOME/.iquaview"
  # IQUAview checks the clock of the vehicle with `ntpdate -q VEHICLE_IP`.
  # The simulated vehicle runs on this computer (same clock): answer a zero
  # offset for it and use the real ntpdate for any other host.
  mkdir -p "$IQ_HOME/bin"
  cat > "$IQ_HOME/bin/ntpdate" <<'NTP'
#!/bin/sh
case "$*" in
  "-q 127.0.0.1"|"-q localhost")
    echo "server 127.0.0.1, stratum 1, offset 0.000000, delay 0.00000"
    echo "$(date '+%e %b %H:%M:%S') ntpdate[$$]: adjust time server 127.0.0.1 offset 0.000000 sec" ;;
  *) exec /usr/sbin/ntpdate "$@" ;;
esac
NTP
  chmod +x "$IQ_HOME/bin/ntpdate"
  sed -e "s|<vehicle_ip>[^<]*</vehicle_ip>|<vehicle_ip>127.0.0.1</vehicle_ip>|" \
      -e "s|<user>[^<]*</user>|<user>$USER</user>|" \
      -e "s|<remote_vehicle_package>[^<]*</remote_vehicle_package>|<remote_vehicle_package>$vpkg</remote_vehicle_package>|" \
      "$auv" > "$IQ_HOME/auv_configs/$(basename "$auv")"
  python3 - "$IQUAVIEW_CONFIG" "$IQ_HOME/.iquaview/app.config" "$IQ_HOME/auv_configs" \
            "$IQ_HOME/auv_configs/$(basename "$auv")" "$CACHE/sim_params.yaml" "$IQ_HOME/workshop.qgs" <<'EOF'
import sys, yaml
src, dst, cfg_dir, auv, sim, project = sys.argv[1:]
c = yaml.safe_load(open(src))
nav = yaml.safe_load(open(sim))['navigator']
c.update({'configs_path': cfg_dir, 'last_auv_config_xml': auv, 'last_open_project': project,
          'map_latitude': nav['ned_latitude'], 'map_longitude': nav['ned_longitude'],
          'master_antenna_ip': '127.0.0.1'})  # "Master" indicator: no antenna in simulation
yaml.safe_dump(c, open(dst, 'w'), sort_keys=False)
EOF
  # SFTP from IQUAview to the local "vehicle" needs a known host key.
  if ! ssh-keygen -F 127.0.0.1 >/dev/null 2>&1; then
    say "adding the host key of 127.0.0.1 to ~/.ssh/known_hosts"
    ssh-keyscan -H 127.0.0.1 2>/dev/null >> "$HOME/.ssh/known_hosts"
  fi
  ssh -o BatchMode=yes -o ConnectTimeout=3 127.0.0.1 true \
    || say "WARNING: passwordless ssh to $USER@127.0.0.1 fails (IQUAview cannot list the missions)"
}

fill_caches() {  # fill_caches MISSION_DIR
  # Short headless replay: downloads the satellite tiles and caches the
  # seafloor samples, so that `start` needs no network and no slow step.
  local dir=$1 port=11319 log=$CACHE/prepare_replay.log ok=0
  say "filling the satellite / seafloor caches (headless replay)"
  clean_env ROS_MASTER_URI=http://localhost:$port bash --norc --noprofile -c \
    "source '$WS/devel/setup.bash' && exec roslaunch -p $port maris_dataviz replay_mission.launch \
     mission_dir:='$dir' rviz:=false pause:=true camera:=false sss:=false multibeam:=false stats:=false" \
    > "$log" 2>&1 &
  local pid=$!
  wait_for 30 "the ROS master on port $port" port_open $port
  # The satellite layer is latched: it is received once it has been built.
  ros $port "timeout 300 rostopic echo -n1 /maris_dataviz/satellite/layer/markers[0]/mesh_resource" \
    >/dev/null 2>&1 && ok=1
  # $! is the subshell of the background job: stop roslaunch itself
  # (SIGTERM: background jobs ignore SIGINT).
  pkill -TERM -f "[r]oslaunch -p $port " 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
  [ $ok = 1 ] || die "satellite layer not ready after 300 s (network?), see $log"
  say "satellite layer cached ($(basename "$(dirname "$(dirname "$dir")")"))"
}

cmd_prepare() {
  mkdir -p "$CACHE"
  [ -d "$MISSION_DIR" ] || die "mission folder not found: $MISSION_DIR"
  ls "$MISSION_DIR"/sparus2_*.bag >/dev/null 2>&1 || die "no sparus2_*.bag in $MISSION_DIR"
  for p in maris_dataviz "$VEHICLE_PACKAGE" sparus2_description rosbridge_server; do
    ros 0 "rospack find $p" >/dev/null 2>&1 || die "ROS package $p not found (build the workspace)"
  done
  [ -f "$IQUAVIEW_DIR/iquaview/src/__main__.py" ] || die "IQUAview not found in $IQUAVIEW_DIR"
  for t in tmux ffmpeg xdpyinfo ssh; do command -v $t >/dev/null || die "$t not installed"; done

  say "exporting the mission of $MISSION_DIR"
  ros 0 "rosrun maris_dataviz export_mission.py '$MISSION_DIR' '$CACHE/mission.xml' \
         --max-park $MAX_PARK --sim-params '$CACHE/sim_params.yaml'" | sed 's/^/  /'
  local missions
  missions=$(ros 0 "rospack find $VEHICLE_PACKAGE")/missions
  mkdir -p "$missions"
  cp "$CACHE/mission.xml" "$missions/$MISSION_NAME"
  say "mission copied to $missions/$MISSION_NAME"

  fill_caches "$MISSION_DIR"
  local dir
  for dir in "$SSS_DIR" "$WRECKS_DIR" "$PIPE_DIR" "$HARBOUR_DIR"; do  # maris_replay_sss
    if [ -d "$dir" ] && [ "$dir" != "$MISSION_DIR" ]; then fill_caches "$dir"; fi
  done
  # Mission loaded by IQUAview with its project (a copy: edits in IQUAview
  # do not change the exported mission).
  mkdir -p "$IQ_HOME/missions"
  cp "$CACHE/mission.xml" "$IQ_HOME/missions/$MISSION_NAME"
  if [ "$BASEMAP" = 1 ] && [ ! -f "$BASEMAP_TIF" ]; then
    say "base map for IQUAview (zoom $BASEMAP_ZOOM; first time ~10-20 min of downloads)"
    ros 0 "rosrun maris_dataviz export_basemap.py '$BASEMAP_TIF' --zoom $BASEMAP_ZOOM" | sed 's/^/  /'
  fi
  local basemap_arg=
  [ "$BASEMAP" = 1 ] && [ -f "$BASEMAP_TIF" ] && basemap_arg="--basemap '$BASEMAP_TIF'"
  ros 0 "rosrun maris_dataviz export_orthophoto.py '$MISSION_DIR' '$CACHE/orthophoto.tif' \
         --project '$IQ_HOME/workshop.qgs' --mission '$IQ_HOME/missions/$MISSION_NAME' $basemap_arg" 2>/dev/null \
    | sed 's/^/  /'
  iquaview_home
  say "RViz config: $(rviz_config) ($(screen_size))"
  say "ready. Mission file for IQUAview: $CACHE/mission.xml"
}

# ---------------------------------------------------------------- start/stop
running() { tmux has-session -t "$1" 2>/dev/null; }

start_sim() {
  [ -f "$CACHE/sim_params.yaml" ] && [ -f "$IQ_HOME/.iquaview/app.config" ] || die "run '$0 prepare' first"
  running "$SIM_SESSION" && die "sim already running (tmux attach -t $SIM_SESSION, or '$0 stop sim')"
  port_open $SIM_PORT && die "a ROS master is already running on port $SIM_PORT"
  local t0=$SECONDS
  window "$SIM_SESSION" sim $SIM_PORT "roslaunch -p $SIM_PORT maris_dataviz demo_sim.launch \
    vehicle_package:=$VEHICLE_PACKAGE sim_params:='$CACHE/sim_params.yaml'"
  wait_for 60 "rosbridge (port 9091)" port_open 9091
  window "$SIM_SESSION" iquaview $SIM_PORT "cd '$IQUAVIEW_DIR' && HOME='$IQ_HOME' PYTHONUSERBASE='$HOME/.local' \
    PATH='$IQ_HOME/bin':/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    python3 -u iquaview/src/__main__.py"
  say "sim started in $((SECONDS - t0)) s (tmux attach -t $SIM_SESSION)"
  say "IQUAview: mission '$MISSION_NAME' loaded; connect, enable thrusters, Execute"
  say "  fallback without IQUAview: '$0 execute'"
}

start_replay() {
  [ -d "$MISSION_DIR" ] || die "mission folder not found: $MISSION_DIR"
  running "$REPLAY_SESSION" && die "replay already running (tmux attach -t $REPLAY_SESSION, or '$0 stop replay')"
  port_open $REPLAY_PORT && die "a ROS master is already running on port $REPLAY_PORT"
  local t0=$SECONDS
  mkdir -p "$CACHE"
  rm -f "$STATE"
  declare -p DATASET MISSION_DIR PROFILE RATE START IMAGE_FRACTION FULLSCREEN SCREEN REPLAY_ARGS > "$REPLAY_ENV"
  rviz_config >/dev/null
  window "$REPLAY_SESSION" replay $REPLAY_PORT "$(replay_cmd)"
  # Space / Enter in the RViz window toggle pause, F11 full screen.
  local fs=
  [ "$FULLSCREEN" = 1 ] && fs=--fullscreen
  window "$REPLAY_SESSION" keys $REPLAY_PORT "rosrun maris_dataviz replay_keys.py '$STATE' $fs"
  say "waiting for the replay to reach the data"
  wait_replay
  echo paused > "$STATE"
  say "replay started in $((SECONDS - t0)) s, paused ('$0 play', or Space / Enter in RViz)"
}

descendants() {  # descendants PID...: the PIDs and all their child processes
  local p
  for p in "$@"; do echo "$p"; descendants $(pgrep -P "$p"); done
}
stop_session() {  # stop_session SESSION PORT
  # Ctrl-C first (clean exit); roslaunch would wait up to 15 s for each node
  # that ignores it, so after a few seconds the whole tree is terminated.
  local pids
  if running "$1"; then
    for w in $(tmux list-windows -t "$1" -F '#W'); do tmux send-keys -t "$1:$w" C-c 2>/dev/null || true; done
    for _ in $(seq 6); do pgrep -f "[r]oslaunch -p $2 " >/dev/null || break; sleep 0.5; done
  fi
  pids=$(descendants $(pgrep -f "[r]oslaunch -p $2 "))
  if [ -n "$pids" ]; then
    kill -TERM $pids 2>/dev/null || true
    for _ in $(seq 4); do ps -p "${pids//$'\n'/,}" >/dev/null || break; sleep 0.5; done
    kill -KILL $pids 2>/dev/null || true
  fi
  running "$1" && tmux kill-session -t "$1"
  return 0
}

part() {  # part ARG: validated part name
  case "${1:-all}" in sim|replay|all) echo "${1:-all}" ;; *) die "unknown part '$1' (sim | replay | all)" ;; esac
}

cmd_start() {
  local p; p=$(part "$1")
  [ "$p" = replay ] || start_sim
  [ "$p" = sim ] || start_replay
}

cmd_stop() {
  local p; p=$(part "$1")
  if [ "$p" != replay ]; then stop_session "$SIM_SESSION" $SIM_PORT; pkill -f "[i]quaview/src/__main__.py" 2>/dev/null || true; say "sim stopped"; fi
  if [ "$p" != sim ]; then
    stop_session "$REPLAY_SESSION" $REPLAY_PORT; rm -f "$STATE"; say "replay stopped"
  fi
}

cmd_restart() {
  running "$REPLAY_SESSION" || die "replay not running ('$0 start replay')"
  # Same mission and view as the running replay.
  [ -f "$REPLAY_ENV" ] && source "$REPLAY_ENV"
  rm -f "$STATE"
  tmux send-keys -t "$REPLAY_SESSION:replay" C-c 2>/dev/null || true
  for _ in $(seq 15); do pgrep -f "[r]oslaunch -p $REPLAY_PORT " >/dev/null || break; sleep 1; done
  tmux kill-window -t "$REPLAY_SESSION:replay" 2>/dev/null || true
  rviz_config >/dev/null
  window "$REPLAY_SESSION" replay $REPLAY_PORT "$(replay_cmd)"
  say "waiting for the replay to reach the data"
  wait_replay
  echo paused > "$STATE"
  say "replay restarted (paused)"
}

cmd_pause() {  # cmd_pause true|false
  local srv
  replay_ready || die "the replay is still opening the bags, retry in a few seconds"
  srv=$(pause_service)
  [ -n "$srv" ] || die "replay player not found (playback finished? '$0 restart')"
  ros "$REPLAY_PORT" "rosservice call $srv 'data: $1'" >/dev/null
  if [ "$1" = true ]; then echo paused > "$STATE"; else echo playing > "$STATE"; fi
  say "replay $([ "$1" = true ] && echo paused || echo playing)"
}

cmd_execute() {
  ros "$SIM_PORT" "rosservice call /sparus2/controller/enable_thrusters '{}' >/dev/null && \
    rosservice call /sparus2/captain/enable_mission \"mission: '$MISSION_NAME'\""
}

cmd_status() {
  for t in "$SIM_SESSION" "$REPLAY_SESSION"; do
    running "$t" && say "tmux $t: $(tmux list-windows -t "$t" -F '#W' | tr '\n' ' ')" || say "tmux $t: not running"
  done
  for p in $SIM_PORT $REPLAY_PORT; do
    if port_open "$p"; then say "master $p: $(ros "$p" 'rosnode list 2>/dev/null | wc -l') nodes"
    else say "master $p: down"; fi
  done
  port_open 9091 && say "rosbridge: up" || say "rosbridge: down"
}

# ---------------------------------------------------------------- plan B
cmd_record_replay() {
  local out=${1:-$WS/bagfiles/videos/workshop_replay.mp4} speedup
  # Speed-up so that the mission (planned duration) lasts ~REC_SECONDS.
  speedup=$(ros 0 "rosrun maris_dataviz export_mission.py '$MISSION_DIR' '$CACHE/full_mission.xml'" \
            | awk -v t="$REC_SECONDS" '/Est. duration/ {printf "%.1f", $4 * 60 / t}')
  [ -n "$speedup" ] || die "could not estimate the mission duration"
  say "recording replay at x$speedup -> $out"
  mkdir -p "$CACHE"
  ros 0 "python3 '$WS/src/maris_dataviz/scripts/demo_rviz_config.py' \
         '$WS/src/maris_dataviz/config/$PROFILE.rviz' '$CACHE/record.rviz' 1920 1080 --image-fraction $IMAGE_FRACTION --stats" 2>/dev/null
  ros 0 "REC_RVIZ='$CACHE/record.rviz' REC_SPEEDUP=$speedup REC_CRF=\${REC_CRF:-30} REC_SCALE=\${REC_SCALE:-720} \
         REC_RATE=\${REC_RATE:-2} '$WS/src/maris_dataviz/scripts/record_mission.sh' '$out' $PROFILE \
         mission_dir:='$MISSION_DIR'"
  ffprobe -v error -show_entries format=duration,size -of default=nw=1 "$out" | sed 's/^/  /'
}

cmd_record_screen() {
  local out=${1:-$WS/bagfiles/videos/workshop_iquaview.mp4} secs=${2:-180} size
  size=$(screen_size)
  mkdir -p "$(dirname "$out")"
  say "recording ${DISPLAY:-:0} ($size) for $secs s -> $out (Ctrl-C to stop earlier)"
  ffmpeg -hide_banner -loglevel error -y -f x11grab -video_size "$size" -framerate 15 -t "$secs" \
    -i "${DISPLAY:-:0}.0" -vf "scale='min(1920,iw)':-2" -c:v libx264 -preset veryfast -crf 30 \
    -pix_fmt yuv420p -movflags +faststart "$out" || true
  ffprobe -v error -show_entries format=duration,size -of default=nw=1 "$out" | sed 's/^/  /'
}

case "${1:-}" in
  prepare) cmd_prepare ;;
  start) cmd_start "${2:-}" ;;
  stop) cmd_stop "${2:-}" ;;
  restart) cmd_restart ;;
  play) cmd_pause false ;;
  pause) cmd_pause true ;;
  execute) cmd_execute ;;
  status) cmd_status ;;
  record-replay) cmd_record_replay "${2:-}" ;;
  record-screen) cmd_record_screen "${2:-}" "${3:-}" ;;
  *) sed -n '2,29p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac

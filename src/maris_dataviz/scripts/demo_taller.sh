#!/usr/bin/env bash
# Live demo of a recorded Sparus II mission, in a tmux session:
#   1. COLA2 simulation of the vehicle + IQUAview (ROS master 11311): the
#      mission executed at sea is loaded and run in the simulator, aligned
#      with the real dive (same NED origin, start next to the first waypoint).
#   2. Replay of the recorded data in RViz (ROS master 11312), paused until
#      `play`.
# Both masters are local (ROS_HOSTNAME=localhost): no network is needed once
# `prepare` has filled the caches.
#
# Usage: demo_taller.sh COMMAND
#   prepare        export the mission, fill the caches, write the configs
#                  (run once, with network, before the demo)
#   start          start simulation, IQUAview and the paused replay
#   execute        enable thrusters and run the mission in the simulator
#                  without IQUAview (fallback)
#   play | pause   resume / pause the replay
#   restart        restart the replay from the beginning (paused)
#   stop           stop everything
#   status         show what is running
#   record-replay [OUT.mp4]   recorded video of the replay (plan B)
#   record-screen [OUT.mp4] [SECONDS]   screen recording, e.g. of IQUAview
#                  during a rehearsal (plan B)
#
# Configuration (environment variables, defaults below).

DATASET=${DATASET:-optical}          # sss | optical (ignored if MISSION_DIR is set)
MISSION_DIR=${MISSION_DIR:-}         # folder with the sparus2_*.bag files of a mission
RATE=${RATE:-5}                      # replay rate
START=${START:-0}                    # seconds skipped at the start of the bags
PROFILE=${PROFILE:-demo}             # RViz config: demo | optical | sss | full
MAX_PARK=${MAX_PARK:-10}             # cap of park (wait) steps in the simulated mission, seconds
MISSION_NAME=${MISSION_NAME:-workshop_demo.xml}
VEHICLE_PACKAGE=${VEHICLE_PACKAGE:-cola2_sparus2}
IQUAVIEW_DIR=${IQUAVIEW_DIR:-}       # IQUAview source folder (default: src/sparus2_stack/iquaview)
IQUAVIEW_CONFIG=${IQUAVIEW_CONFIG:-$HOME/.iquaview/app.config}
AUV_CONFIG=${AUV_CONFIG:-}           # IQUAview vehicle config (default: last_auv_config_xml of IQUAVIEW_CONFIG)
SCREEN=${SCREEN:-}                   # WIDTHxHEIGHT of the RViz window (default: size of $DISPLAY)
REC_SECONDS=${REC_SECONDS:-105}      # target length of the plan B replay video
SIM_PORT=11311
REPLAY_PORT=11312
SESSION=maris_demo

set -eo pipefail
WS=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
CACHE=$HOME/.ros/maris_dataviz_cache/workshop_demo
IQ_HOME=$CACHE/iquaview_home
IQUAVIEW_DIR=${IQUAVIEW_DIR:-$WS/src/sparus2_stack/iquaview}
case "$DATASET" in
  sss) DEFAULT_DIR=$WS/bagfiles/cabrera/2025_10_28/10_56_48 ;;
  optical) DEFAULT_DIR=$WS/bagfiles/andratx/2026_07_02/13_52_22 ;;
  *) DEFAULT_DIR= ;;
esac
MISSION_DIR=${MISSION_DIR:-$DEFAULT_DIR}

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
window() {  # window NAME PORT COMMAND: run a command in a tmux window
  local name=$1 port=$2 cmd=$3
  local line="source '$WS/devel/setup.bash' && $cmd; echo; echo '[$name exited, Enter to close]'; read -r"
  tmux new-window -d -t "$SESSION" -n "$name" \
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
  if [ -n "$SCREEN" ]; then echo "$SCREEN"; else
    xdpyinfo -display "${DISPLAY:-:0}" 2>/dev/null | awk '/dimensions:/ && !d {print $2; d = 1}'
  fi
}

rviz_config() {  # full-screen RViz config for the current screen
  local size src
  size=$(screen_size); [ -n "$size" ] || size=1920x1080
  src=$WS/src/maris_dataviz/config/$PROFILE.rviz
  [ -f "$src" ] || die "no RViz config $src"
  ros 0 "python3 '$WS/src/maris_dataviz/scripts/demo_rviz_config.py' '$src' '$CACHE/demo.rviz' \
         ${size%x*} ${size#*x}" 2>/dev/null
  echo "$CACHE/demo.rviz"
}

replay_cmd() {
  echo "roslaunch -p $REPLAY_PORT maris_dataviz replay_mission.launch mission_dir:='$MISSION_DIR' \
        rate:=$RATE start:=$START pause:=true rviz_config:='$CACHE/demo.rviz'"
}

pause_service() {
  ros "$REPLAY_PORT" "rosservice list 2>/dev/null | grep '/pause_playback\$' | head -1"
}

# The replay is ready once the main playback (after the fast-forward to the
# data) has opened its bags and waits paused; the pause service of the
# fast-forward phase must not be used.
replay_ready() {
  tmux capture-pane -p -J -S -3000 -t "$SESSION:replay" 2>/dev/null \
    | awk '/play_mission: playing/ {p = 1} p && /Hit space to toggle paused/ {r = 1} END {exit !r}'
}
wait_replay() {
  local t0=$SECONDS
  for _ in $(seq 240); do replay_ready && return 0; sleep 1; done
  die "the replay is not ready after $((SECONDS - t0)) s (tmux attach -t $SESSION)"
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
          'map_latitude': nav['ned_latitude'], 'map_longitude': nav['ned_longitude']})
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

fill_caches() {
  # Short headless replay: downloads the satellite tiles and caches the
  # seafloor samples, so that `start` needs no network and no slow step.
  local port=11319 log=$CACHE/prepare_replay.log ok=0
  say "filling the satellite / seafloor caches (headless replay)"
  clean_env ROS_MASTER_URI=http://localhost:$port bash --norc --noprofile -c \
    "source '$WS/devel/setup.bash' && exec roslaunch -p $port maris_dataviz replay_mission.launch \
     mission_dir:='$MISSION_DIR' rviz:=false pause:=true camera:=false sss:=false multibeam:=false" \
    > "$log" 2>&1 &
  local pid=$!
  wait_for 30 "the ROS master on port $port" port_open $port
  # The satellite layer is latched: it is received once it has been built.
  ros $port "timeout 300 rostopic echo -n1 /maris_dataviz/satellite/layer/markers[0]/mesh_resource" \
    >/dev/null 2>&1 && ok=1
  kill -TERM "$pid" 2>/dev/null || true  # (background jobs ignore SIGINT)
  wait "$pid" 2>/dev/null || true
  [ $ok = 1 ] || die "satellite layer not ready after 300 s (network?), see $log"
  say "satellite layer cached"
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

  fill_caches
  mkdir -p "$IQ_HOME"
  ros 0 "rosrun maris_dataviz export_orthophoto.py '$MISSION_DIR' '$CACHE/orthophoto.tif' \
         --project '$IQ_HOME/workshop.qgs'" 2>/dev/null | sed 's/^/  /'
  iquaview_home
  say "RViz config: $(rviz_config) ($(screen_size))"
  say "ready. Mission file for IQUAview: $CACHE/mission.xml"
}

# ---------------------------------------------------------------- start/stop
cmd_start() {
  [ -f "$CACHE/sim_params.yaml" ] && [ -f "$IQ_HOME/.iquaview/app.config" ] || die "run '$0 prepare' first"
  tmux has-session -t "$SESSION" 2>/dev/null && die "already running (tmux attach -t $SESSION, or '$0 stop')"
  port_open $SIM_PORT && die "a ROS master is already running on port $SIM_PORT"
  port_open $REPLAY_PORT && die "a ROS master is already running on port $REPLAY_PORT"
  local t0=$SECONDS
  rviz_config >/dev/null
  tmux new-session -d -s "$SESSION" -n control
  window sim $SIM_PORT "roslaunch -p $SIM_PORT maris_dataviz demo_sim.launch \
    vehicle_package:=$VEHICLE_PACKAGE sim_params:='$CACHE/sim_params.yaml'"
  window replay $REPLAY_PORT "$(replay_cmd)"
  wait_for 60 "rosbridge (port 9091)" port_open 9091
  window iquaview $SIM_PORT "cd '$IQUAVIEW_DIR' && HOME='$IQ_HOME' PYTHONUSERBASE='$HOME/.local' \
    python3 -u iquaview/src/__main__.py"
  say "waiting for the replay to reach the data"
  wait_replay
  say "started in $((SECONDS - t0)) s (tmux attach -t $SESSION)"
  say "IQUAview: connect, enable thrusters, Mission > Execute '$MISSION_NAME'"
  say "  (mission file to show: $CACHE/mission.xml); fallback: '$0 execute'"
  say "replay paused: '$0 play'"
}

cmd_stop() {
  if tmux has-session -t "$SESSION" 2>/dev/null; then
    for w in iquaview replay sim; do tmux send-keys -t "$SESSION:$w" C-c 2>/dev/null || true; done
    for _ in $(seq 15); do
      pgrep -f "[r]oslaunch -p ($SIM_PORT|$REPLAY_PORT) " >/dev/null || break
      sleep 1
    done
    tmux kill-session -t "$SESSION"
  fi
  pkill -f "[r]oslaunch -p ($SIM_PORT|$REPLAY_PORT) " 2>/dev/null || true
  say "stopped"
}

cmd_restart() {
  tmux has-session -t "$SESSION" 2>/dev/null || die "not running ('$0 start')"
  tmux send-keys -t "$SESSION:replay" C-c 2>/dev/null || true
  for _ in $(seq 15); do pgrep -f "[r]oslaunch -p $REPLAY_PORT " >/dev/null || break; sleep 1; done
  tmux kill-window -t "$SESSION:replay" 2>/dev/null || true
  window replay $REPLAY_PORT "$(replay_cmd)"
  say "waiting for the replay to reach the data"
  wait_replay
  say "replay restarted (paused)"
}

cmd_pause() {  # cmd_pause true|false
  local srv
  replay_ready || die "the replay is still opening the bags, retry in a few seconds"
  srv=$(pause_service)
  [ -n "$srv" ] || die "replay player not found (playback finished? '$0 restart')"
  ros "$REPLAY_PORT" "rosservice call $srv 'data: $1'" >/dev/null
  say "replay $([ "$1" = true ] && echo paused || echo playing)"
}

cmd_execute() {
  ros "$SIM_PORT" "rosservice call /sparus2/controller/enable_thrusters '{}' >/dev/null && \
    rosservice call /sparus2/captain/enable_mission \"mission: '$MISSION_NAME'\""
}

cmd_status() {
  tmux list-windows -t "$SESSION" 2>/dev/null || say "tmux session $SESSION not running"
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
         '$WS/src/maris_dataviz/config/$PROFILE.rviz' '$CACHE/record.rviz' 1920 1080" 2>/dev/null
  ros 0 "REC_RVIZ='$CACHE/record.rviz' REC_SPEEDUP=$speedup REC_CRF=\${REC_CRF:-26} \
         REC_RATE=\${REC_RATE:-2} '$WS/src/maris_dataviz/scripts/record_mission.sh' '$out' optical \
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
  start) cmd_start ;;
  stop) cmd_stop ;;
  restart) cmd_restart ;;
  play) cmd_pause false ;;
  pause) cmd_pause true ;;
  execute) cmd_execute ;;
  status) cmd_status ;;
  record-replay) cmd_record_replay "${2:-}" ;;
  record-screen) cmd_record_screen "${2:-}" "${3:-}" ;;
  *) sed -n '2,25p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac

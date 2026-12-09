# Shell aliases for the workshop demo (scripts/demo_taller.sh).
# Load them from ~/.bashrc:
#   source ~/maris_dataviz_ws/src/maris_dataviz/scripts/demo_aliases.bash
#
#   maris_prepare          export mission, fill caches, write configs (once, with network)
#   maris_start            start both parts          maris_stop      stop both parts
#   maris_sim              start sim + IQUAview      maris_sim_stop  stop sim + IQUAview
#   maris_replay_layers    start the replay (layer view) and play it
#   maris_replay_paused    start the replay paused (resume with maris_play)
#   maris_replay_multibeam start the multibeam layer view (Andratx: bathymetry
#                          mesh and raw soundings by intensity) and play it
#   maris_replay_camera    start the camera replay (Andratx: images projected on
#                          the seafloor as they are acquired) and play it
#   maris_replay_sss [cabrera|wrecks|pipe|harbour]
#                          start a side-scan survey replay and play it (cabrera:
#                          default; Portopi: wrecks = shipwrecks, pipe =
#                          pipeline, harbour = harbour basin)
#   maris_replay_stop      stop the replay
#   maris_play / maris_pause / maris_restart         control the replay
#   maris_status           show what is running
#   maris_record_replay    plan B video of the replay
#   maris_record_screen    plan B screen recording (e.g. IQUAview)

_maris_demo="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/demo_taller.sh"

alias maris_prepare="'$_maris_demo' prepare"
alias maris_start="'$_maris_demo' start all"
alias maris_stop="'$_maris_demo' stop all"
alias maris_sim="'$_maris_demo' start sim"
alias maris_sim_stop="'$_maris_demo' stop sim"
unalias maris_replay 2>/dev/null  # older name of maris_replay_layers
alias maris_replay_layers="'$_maris_demo' start replay && '$_maris_demo' play"
alias maris_replay_paused="'$_maris_demo' start replay"
alias maris_replay_camera="DATASET=optical PROFILE=camera '$_maris_demo' start replay && '$_maris_demo' play"
alias maris_replay_multibeam="DATASET=optical PROFILE=multibeam '$_maris_demo' start replay && '$_maris_demo' play"
alias maris_replay_stop="'$_maris_demo' stop replay"
alias maris_play="'$_maris_demo' play"
alias maris_pause="'$_maris_demo' pause"
alias maris_restart="'$_maris_demo' restart"
alias maris_status="'$_maris_demo' status"
alias maris_record_replay="'$_maris_demo' record-replay"
alias maris_record_screen="'$_maris_demo' record-screen"


_MARIS_DEMO=$_maris_demo
unalias maris_replay_sss 2>/dev/null  # older versions defined it as an alias
function maris_replay_sss {  # maris_replay_sss [cabrera|wrecks|pipe|harbour]
  local dataset
  case "${1:-cabrera}" in
    cabrera) dataset=sss ;;
    wrecks|pipe|harbour) dataset=$1 ;;
    *) echo "usage: maris_replay_sss [cabrera|wrecks|pipe|harbour]" >&2; return 1 ;;
  esac
  DATASET=$dataset PROFILE=sss "$_MARIS_DEMO" start replay && "$_MARIS_DEMO" play
}

unset _maris_demo

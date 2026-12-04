# Shell aliases for the workshop demo (scripts/demo_taller.sh).
# Load them from ~/.bashrc:
#   source ~/maris_dataviz_ws/src/maris_dataviz/scripts/demo_aliases.bash
#
#   maris_prepare          export mission, fill caches, write configs (once, with network)
#   maris_start            start both parts          maris_stop      stop both parts
#   maris_sim              start sim + IQUAview      maris_sim_stop  stop sim + IQUAview
#   maris_replay           start the replay and play it
#   maris_replay_paused    start the replay paused (resume with maris_play)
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
alias maris_replay="'$_maris_demo' start replay && '$_maris_demo' play"
alias maris_replay_paused="'$_maris_demo' start replay"
alias maris_replay_stop="'$_maris_demo' stop replay"
alias maris_play="'$_maris_demo' play"
alias maris_pause="'$_maris_demo' pause"
alias maris_restart="'$_maris_demo' restart"
alias maris_status="'$_maris_demo' status"
alias maris_record_replay="'$_maris_demo' record-replay"
alias maris_record_screen="'$_maris_demo' record-screen"

unset _maris_demo

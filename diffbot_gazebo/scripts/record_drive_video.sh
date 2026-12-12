#!/usr/bin/env bash
# Records a short video of DiffBot driving in Gazebo, without a screen and without a GPU, as on
# CI's runners. DiffBot drives the simulation test's commands (test/test_drive.py) once more, in a
# run of its own: the video shows what the test's drive looks like, not a test run, and this
# script checks nothing about the drive. CI's workflow "Simulation video"
# (.github/workflows/sim_video.yml) runs it on request.
#
# Usage, in the dev container (.devcontainer/noetic), with the workspace built and loaded:
#   rosrun diffbot_gazebo record_drive_video.sh [OUTPUT_FOLDER]
# OUTPUT_FOLDER must be new or empty, so everything in it comes from this run. Without it, the
# script creates ~/.ros/sim_video/<date>-<time>. After a successful run, the folder holds:
#   diffbot_drive.mp4   the video: H.264, 960x540, 30 frames per second of simulation time
#   diffbot_drive.json  model, commit, commands, the image's software and the settings
#   wheel.LICENSE.md    the wheel model's credit from diffbot_description
#   record.log          this script's messages
#   simulation.log      the messages of roslaunch, Gazebo and the controllers
#   xvfb.log            the messages of Xvfb, the virtual display
# Keep wheel.LICENSE.md with the video. A failed recording retains this run's logs.
# The output filesystem must support directory locks and hard links.
#
# The steps:
# 1. make_video_world.py writes a copy of the test's world (worlds/diffbot_empty.world) with a
#    camera, which saves every frame it renders as a JPEG file, and a floor grid
# 2. Xvfb, a virtual X server, is the display that the Gazebo server needs to render the camera.
#    Mesa renders on the CPU (llvmpipe)
# 3. roslaunch starts the Gazebo server with lockstep, and the controllers
#    (launch/sim_video.launch). With lockstep, the physics wait for the camera, so the camera
#    saves a frame every 1/30 s of simulation time, however slowly the computer renders
# 4. drive_for_video.py waits until the simulation, the controller and the camera are ready,
#    drives, and notes how many frames the camera had saved when the drive started and ended
# 5. The simulation stops
# 6. encode_drive_video.py cuts the frames to the drive, encodes the MP4, checks it and writes the
#    JSON file
# 7. Publish the wheel credit, JSON file and checked video together
set -euo pipefail

readonly MODEL=diffbot
readonly VIDEO_NAME=${MODEL}_drive
# Simulation time (s) with the robot at rest, before and after the drive
readonly PAD=0.5
# The ROS master's and the Gazebo server's ports. Not the defaults (11311 and 11345), which a
# simulation open in the dev container may use, nor the simulation tests' Gazebo ports (11351 to
# 11354, in test/sim_drive_*.test and test/sim_ekf_*.test)
readonly ROS_PORT=11361
readonly GAZEBO_PORT=11362
# Wall time limits (s)
readonly DISPLAY_TIMEOUT=10   # for Xvfb to start
readonly DRIVE_TIMEOUT=600    # for drive_for_video.py, which also waits for Gazebo to start
readonly STOP_TIMEOUT=60      # for roslaunch to stop the nodes, after SIGINT
readonly ENCODE_TIMEOUT=300   # for encode_drive_video.py

script_dir=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
out_dir=
work_dir=
stage_dir=
tee_pid=
xvfb_pid=
supervisor_pid=
driver_pid=
encoder_pid=
encoder_group=

log() {
    echo "record_drive_video.sh: $*"
}

fail() {
    log "error: $*" >&2
    exit 1
}

# Return whether the process runs. A child that has ended but isn't reaped yet (a zombie) counts
# as ended
process_running() {
    local state
    state=$(ps -o stat= -p "$1") || return 1
    [[ ${state// /} != Z* ]]
}

# Whether a process of the process group still runs (zombies don't count)
group_running() {
    ps -e -o pgid=,stat= | awk -v group="$1" '$1 == group && $2 !~ /^Z/ { found = 1 }
        END { exit !found }'
}

# Send SIGTERM to every process of the process group, give them some seconds to end, and kill
# those that haven't. For processes whose parent has already ended, such as ffmpeg after its
# encoder was killed
end_group() {
    local group=$1 seconds=$2 tenths=0
    kill -s TERM -- "-$group" 2> /dev/null || true
    while group_running "$group" && ((tenths < seconds * 10)); do
        sleep 0.1
        tenths=$((tenths + 1))
    done
    if group_running "$group"; then
        log "process group $group didn't end within $seconds s of SIGTERM, killing it"
        kill -s KILL -- "-$group" 2> /dev/null || true
    fi
}

# Send the process a signal, give it some seconds to end, kill it if it hasn't, and reap it
end_process() {
    local pid=$1 signal=$2 seconds=$3 tenths=0
    kill -s "$signal" "$pid" 2> /dev/null || true
    while process_running "$pid" && ((tenths < seconds * 10)); do
        sleep 0.1
        tenths=$((tenths + 1))
    done
    if process_running "$pid"; then
        log "process $pid didn't end within $seconds s of SIG$signal, killing it"
        kill -s KILL "$pid" 2> /dev/null || true
    fi
    wait "$pid" 2> /dev/null || true
}

# Return whether something on this computer listens on the TCP port
port_in_use() {
    (: < "/dev/tcp/127.0.0.1/$1") 2> /dev/null
}

# Lock the directory itself before checking for entries. Keep the descriptor open through
# cleanup. -q prints even a name consisting entirely of newlines as nonempty text.
prepare_output() {
    local entries
    out_dir=${1:-${ROS_HOME:-$HOME/.ros}/sim_video/$(date +%Y%m%d-%H%M%S)}
    mkdir -p -- "$out_dir"
    out_dir=$(readlink -f -- "$out_dir")
    exec {output_fd}< "$out_dir" || fail "cannot open $out_dir"
    flock -n "$output_fd" || fail "cannot lock $out_dir for this recording"
    entries=$(ls -Aq -- "$out_dir") || fail "cannot list $out_dir"
    [[ -z $entries ]] || fail "$out_dir isn't empty: give a new or empty folder"
}

# The private copies stay on the destination filesystem. ln -T fails if the name already
# exists, even for a directory or a dangling symlink. Write through the private name.
open_log() {
    : > "$stage_dir/$1"
    ln -T -- "$stage_dir/$1" "$out_dir/$1"
}

publish_recording() {
    local description_dir name
    description_dir=$(rospack find diffbot_description)
    cp -- "$description_dir/meshes/components/wheel.LICENSE.md" "$stage_dir/"
    for name in wheel.LICENSE.md "$VIDEO_NAME.json" "$VIDEO_NAME.mp4"; do
        ln -T -- "$stage_dir/$name" "$out_dir/$name"
    done
}

# On a partial publication, unlink only names still pointing at this run's files.
roll_back_recording() {
    local name
    for name in "$VIDEO_NAME.mp4" "$VIDEO_NAME.json" wheel.LICENSE.md; do
        if [[ ! -L $out_dir/$name && $out_dir/$name -ef $stage_dir/$name ]]; then
            rm -- "$out_dir/$name"
        fi
    done
}

# Start Xvfb on a display number of its own, with a new cookie (the secret that X programs need
# to use a display) that only this script's programs get through XAUTHORITY
start_display() {
    local display_number tries=0
    open_log xvfb.log
    export XAUTHORITY=$work_dir/xauthority
    touch "$XAUTHORITY"
    for display_number in $(seq 99 199); do
        # Skip numbers in use. The dev container shares the host's X socket folder
        # /tmp/.X11-unix, but not its lock files /tmp/.X<n>-lock: Xvfb would replace the socket
        # of a host's display that has no lock file in the container
        if [[ -e /tmp/.X$display_number-lock || -e /tmp/.X11-unix/X$display_number ]]; then
            continue
        fi
        xauth -q -f "$XAUTHORITY" add ":$display_number" . "$(mcookie)"
        # setsid: Xvfb gets a session of its own, so a Ctrl+C in the terminal reaches only this
        # script, which then stops the simulation before the display. -displayfd 3: Xvfb writes
        # the display number to file descriptor 3 once it accepts programs
        setsid Xvfb ":$display_number" -auth "$XAUTHORITY" -screen 0 640x480x24 -nolisten tcp \
            -displayfd 3 3> "$work_dir/display_ready" >> "$stage_dir/xvfb.log" 2>&1 &
        xvfb_pid=$!
        local tenths=0
        while [[ ! -s $work_dir/display_ready ]] && process_running "$xvfb_pid" \
            && ((tenths < DISPLAY_TIMEOUT * 10)); do
            sleep 0.1
            tenths=$((tenths + 1))
        done
        if [[ -s $work_dir/display_ready ]]; then
            export DISPLAY=:$display_number
            log "Xvfb runs on display $DISPLAY"
            return 0
        fi
        # Another X server may use the number without a socket file, through an abstract socket
        end_process "$xvfb_pid" KILL 5
        xvfb_pid=
        tries=$((tries + 1))
        ((tries < 5)) || break
    done
    fail "Xvfb didn't start, see $out_dir/xvfb.log"
}

start_simulation() {
    local stop_seconds=$1
    log "Starting Gazebo with lockstep and the controllers (launch/sim_video.launch)"
    open_log simulation.log
    # roslaunch gives each node a separate session. The supervisor adopts even nodes left
    # behind by an early roslaunch exit, so shutdown doesn't depend on a node's directory.
    setsid python3 "$script_dir/supervise_simulation.py" "$stop_seconds" \
        roslaunch -p "$ROS_PORT" diffbot_gazebo sim_video.launch model:="$MODEL" \
        world_name:="$work_dir/video.world" gazebo_port:="$GAZEBO_PORT" \
        extra_gazebo_args:=--lockstep > "$stage_dir/simulation.log" 2>&1 &
    supervisor_pid=$!
}

stop_simulation() {
    [[ -n $supervisor_pid ]] || return 0
    local status=0
    # Bash can already have reaped a supervisor whose launcher exited during the drive.
    # Only signal a job that Bash still tracks as running.
    if jobs -pr | grep -Fxq "$supervisor_pid"; then
        kill -TERM "$supervisor_pid" 2> /dev/null || true
    fi
    wait "$supervisor_pid" || status=$?
    supervisor_pid=
    return "$status"
}

# Runs at every exit: stop what this script started, delete the frames, and on failure delete
# the video and its JSON file, so a failed run leaves only its logs
cleanup() {
    local status=$?
    trap '' INT TERM
    set +e
    if [[ -n $driver_pid ]]; then
        end_process "$driver_pid" TERM 10
    fi
    # The encoder's process group: timeout, encode_drive_video.py and its ffmpeg. After timeout
    # has ended, a process of the group may still run, so the group gets a deadline of its own
    if [[ -n $encoder_pid ]]; then
        end_process "$encoder_pid" TERM 10
    fi
    if [[ -n $encoder_group ]]; then
        end_group "$encoder_group" 10
    fi
    stop_simulation
    if [[ -n $xvfb_pid ]]; then
        end_process "$xvfb_pid" TERM 10
    fi
    if [[ -n $work_dir ]]; then
        rm -r -- "$work_dir"
    fi
    if ((status != 0)) && [[ -n $stage_dir ]]; then
        roll_back_recording
        if [[ -s $stage_dir/simulation.log ]]; then
            log "the end of simulation.log:"
            tail -n 20 "$stage_dir/simulation.log"
        fi
        log "FAILED with exit status $status. See the logs in $out_dir" >&2
    fi
    # Close the output to tee and give tee a moment to write the rest of it to record.log
    if [[ -n $tee_pid ]]; then
        exec 1>&- 2>&-
        local tenths=0
        while process_running "$tee_pid" && ((tenths < 50)); do
            sleep 0.1
            tenths=$((tenths + 1))
        done
    fi
    if [[ -n $stage_dir ]]; then
        rm -r -- "$stage_dir"
    fi
    exit "$status"
}

check_tools() {
    local tool
    for tool in Xvfb xauth mcookie setsid flock timeout ffmpeg ffprobe roslaunch rospack python3; do
        command -v "$tool" > /dev/null || fail "$tool is missing, run this in the dev container"
    done
}

start_recording() {
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    stage_dir=$(mktemp -d "$out_dir/.record.XXXXXXXX")
    open_log record.log
    # Show the messages and also write them to record.log. tee ignores Ctrl+C and SIGTERM, which
    # also reach it, so it writes the cleanup's messages too, and ends when the script closes
    # its output
    exec > >(trap '' INT TERM && exec tee -a "$stage_dir/record.log") 2>&1
    tee_pid=$!
    work_dir=$(mktemp -d)
    log "Recording $MODEL's drive into $out_dir"
}

configure_simulation() {
    # This run's ROS graph and Gazebo server, reachable only from this computer
    export ROS_MASTER_URI=http://localhost:$ROS_PORT
    export ROS_HOSTNAME=localhost
    export GAZEBO_IP=127.0.0.1
    # ROS_HOME is where roslaunch runs the nodes and writes their logs
    export ROS_HOME=$work_dir/ros_home
    mkdir -p "$ROS_HOME"
    # Mesa's software renderer, also on computers with a GPU, so the video looks the same
    export LIBGL_ALWAYS_SOFTWARE=1
    local port
    for port in "$ROS_PORT" "$GAZEBO_PORT"; do
        if port_in_use "$port"; then
            fail "port $port is in use: is another recording running?"
        fi
    done
}

make_world() {
    local package_dir
    package_dir=$(rospack find diffbot_gazebo)
    python3 "$script_dir/make_video_world.py" "$package_dir/worlds/diffbot_empty.world" \
        "$work_dir/video.world" --frames "$work_dir/frames"
}

run_driver() {
    local limit_seconds=$1
    # In the background, so a signal to this script ends the wait at once
    timeout --kill-after=10 "$limit_seconds" python3 "$script_dir/drive_for_video.py" \
        --frames "$work_dir/frames" --pad "$PAD" --output "$work_dir/drive.json" &
    driver_pid=$!
    local driver_status=0
    wait "$driver_pid" || driver_status=$?
    driver_pid=
    ((driver_status == 0)) || fail "drive_for_video.py failed with exit status $driver_status"
}

run_encoder() {
    local limit_seconds=$1
    # Like the driver: in the background, so a signal ends the wait at once. The video and its
    # JSON file stay private until both are complete
    # setsid: the encoder gets a session and process group of their own, whose ID is its PID
    setsid timeout --kill-after=10 "$limit_seconds" python3 "$script_dir/encode_drive_video.py" \
        --frames "$work_dir/frames" --drive "$work_dir/drive.json" \
        --world "$work_dir/video.world" --model "$MODEL" --lockstep \
        --video "$stage_dir/$VIDEO_NAME.mp4" --info "$stage_dir/$VIDEO_NAME.json" &
    encoder_pid=$!
    encoder_group=$encoder_pid
    local encoder_status=0
    wait "$encoder_pid" || encoder_status=$?
    encoder_pid=
    ((encoder_status == 0)) || fail "encode_drive_video.py failed with exit status $encoder_status"
    encoder_group=
}

main() {
    check_tools
    prepare_output "${1:-}"
    start_recording
    configure_simulation
    make_world
    start_display
    start_simulation "$STOP_TIMEOUT"
    run_driver "$DRIVE_TIMEOUT"
    log "Stopping the simulation"
    stop_simulation
    run_encoder "$ENCODE_TIMEOUT"
    publish_recording
    log '[Wheel D65x25](https://grabcad.com/library/wheel-d65x25-1) by **KlimukVI**, published on GrabCAD on 2019-05-08 as "Wheel D65x25 for Arduino car project".'
    log "Done: $out_dir/$VIDEO_NAME.mp4"
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    main "$@"
fi

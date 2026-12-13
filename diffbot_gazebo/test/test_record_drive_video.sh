#!/usr/bin/env bash
# The Dev container workflow runs these tests on Linux without ROS or Gazebo.
# 1. Check the recorder's refusals, publication and exit trap in private folders.
# 2. Run the recorder's shutdown with a launcher that leaves a new session behind.
# 3. Check that the driver and encoder fail at their wall time limits.
set -euo pipefail

test_dir=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
readonly RECORDER="$test_dir/../scripts/record_drive_video.sh"
readonly DESCRIPTION="$test_dir/../../diffbot_description"
readonly READY_TIMEOUT=10  # s of wall time for the test launcher to start
readonly STAGE_TIMEOUT=1  # s for an unresponsive driver, encoder or launcher in these tests
sandbox=$(mktemp -d)

# Use the recorder's own functions, including its EXIT trap. Each run below has its own shell.
# shellcheck source=/dev/null
source "$RECORDER"
declare out_dir stage_dir work_dir supervisor_pid

# Use the same notice as rospack would find in a built workspace.
rospack() {
    [[ $1 == find && $2 == diffbot_description ]] || return 1
    echo "$DESCRIPTION"
}

# Run each recorder in a separate shell so its lock and EXIT trap belong to that run alone.
record_sample() (
    prepare_output "$1"
    start_recording
    printf 'video\n' > "$stage_dir/$VIDEO_NAME.mp4"
    printf 'metadata\n' > "$stage_dir/$VIDEO_NAME.json"
    publish_recording
)

assert_refusal() {
    local folder=$1 reason=$2
    # Keep errexit active in the recorder, even when the expected result is an error.
    record_sample "$folder" > "$sandbox/refusal.log" 2>&1 &
    local recorder=$!
    if wait "$recorder"; then
        echo "accepted $folder, expected $reason" >&2
        exit 1
    fi
    grep -F "$reason" "$sandbox/refusal.log" || {
        cat "$sandbox/refusal.log" >&2
        exit 1
    }
}

test_recorder_preserves_both_files_when_the_directory_is_unreadable() {
    local folder=$sandbox/unreadable
    mkdir "$folder"
    echo original > "$folder/diffbot_drive.mp4"
    echo original > "$folder/diffbot_drive.json"
    chmod 300 "$folder"
    # Root can read the directory despite its mode bits.
    if [[ -r $folder ]]; then
        assert_refusal "$folder" "isn't empty"
    else
        assert_refusal "$folder" "cannot open"
    fi
    chmod 700 "$folder"
    [[ $(< "$folder/diffbot_drive.mp4") == original ]]
    [[ $(< "$folder/diffbot_drive.json") == original ]]
}

test_recorder_refuses_the_directory_when_listing_fails() (
    mkdir "$sandbox/failing-list"
    printf '%s\n' '#!/bin/sh' 'exit 1' > "$sandbox/failing-list/ls"
    chmod +x "$sandbox/failing-list/ls"
    export PATH="$sandbox/failing-list:$PATH"
    assert_refusal "$sandbox/listing" 'cannot list'
)

test_recorder_preserves_a_hidden_entry_when_the_directory_is_not_empty() {
    local folder=$sandbox/nonempty
    mkdir "$folder"
    echo original > "$folder/.hidden"
    assert_refusal "$folder" "isn't empty"
    [[ $(< "$folder/.hidden") == original && ! -e $folder/record.log ]]
}

test_second_recorder_cannot_claim_the_empty_directory_while_the_first_holds_it() (
    prepare_output "$sandbox/race"
    # The second request arrives before even record.log exists.
    assert_refusal "$out_dir" 'cannot lock'
    start_recording
    echo winner > "$stage_dir/$VIDEO_NAME.mp4"
    echo metadata > "$stage_dir/$VIDEO_NAME.json"
    publish_recording
    [[ $(< "$out_dir/$VIDEO_NAME.mp4") == winner ]]
)

test_publication_keeps_the_original_wheel_credit_with_the_video() {
    local folder=$sandbox/success
    record_sample "$folder"
    cmp "$DESCRIPTION/meshes/components/wheel.LICENSE.md" "$folder/wheel.LICENSE.md"
    [[ $(< "$folder/diffbot_drive.mp4") == video ]]
    [[ $(< "$folder/diffbot_drive.json") == metadata ]]
}

test_cleanup_rolls_back_only_the_published_links_when_the_video_name_is_taken() {
    local folder=$sandbox/collision
    (
        prepare_output "$folder"
        start_recording
        echo sentinel > "$out_dir/$VIDEO_NAME.mp4"
        echo video > "$stage_dir/$VIDEO_NAME.mp4"
        echo metadata > "$stage_dir/$VIDEO_NAME.json"
        publish_recording
    ) &
    local recorder=$!
    if wait "$recorder"; then
        echo "publication overwrote $folder/diffbot_drive.mp4" >&2
        exit 1
    fi
    [[ $(< "$folder/diffbot_drive.mp4") == sentinel ]]
    [[ -s $folder/record.log && ! -e $folder/diffbot_drive.json && ! -e $folder/wheel.LICENSE.md ]]
}

test_cleanup_preserves_a_replaced_file_after_interruption() {
    local folder=$sandbox/interrupted
    (
        prepare_output "$folder"
        start_recording
        echo video > "$stage_dir/$VIDEO_NAME.mp4"
        echo metadata > "$stage_dir/$VIDEO_NAME.json"
        publish_recording
        echo replacement > "$out_dir/other"
        mv "$out_dir/other" "$out_dir/$VIDEO_NAME.json"
        kill -TERM "$BASHPID"
    ) &
    local recorder=$! status=0
    wait "$recorder" || status=$?
    [[ $status == 143 && $(< "$folder/diffbot_drive.json") == replacement ]]
    [[ ! -e $folder/diffbot_drive.mp4 && ! -e $folder/wheel.LICENSE.md ]]
}

make_launcher() {
    cat > "$sandbox/roslaunch" <<'LAUNCH'
#!/usr/bin/env bash
set -euo pipefail
if [[ $LAUNCH_MODE == stubborn ]]; then
    trap '' INT
else
    trap 'touch "$ROS_HOME/interrupt"; exit 0' INT
fi
setsid bash -c 'cd /; echo "$$" > "$ROS_HOME/child"; exec sleep 60' &
while [[ ! -s $ROS_HOME/child ]]; do sleep 0.01; done
if [[ $LAUNCH_MODE == early ]]; then exit 7; fi
wait
LAUNCH
    chmod +x "$sandbox/roslaunch"
}

wait_for_file() {
    local deadline=$((SECONDS + READY_TIMEOUT))
    while [[ ! -s $1 ]]; do
        ((SECONDS < deadline)) || { echo "timeout waiting for $1" >&2; exit 1; }
        sleep 0.01
    done
}

assert_shutdown() (
    export LAUNCH_MODE=$1 PATH="$sandbox:$PATH"
    prepare_output "$sandbox/shutdown-$LAUNCH_MODE"
    start_recording
    export ROS_HOME=$work_dir/ros_home
    mkdir "$ROS_HOME"
    (cd "$ROS_HOME" && exec sleep 60) &
    local unrelated=$! status=0
    start_simulation "$STAGE_TIMEOUT"
    wait_for_file "$ROS_HOME/child"
    local child
    child=$(< "$ROS_HOME/child")
    if [[ $LAUNCH_MODE == early ]]; then
        local deadline=$((SECONDS + READY_TIMEOUT))
        while process_running "$supervisor_pid"; do
            ((SECONDS < deadline)) || fail 'supervisor missed the early launcher exit'
            sleep 0.01
        done
    fi
    stop_simulation || status=$?
    if ! kill -0 "$unrelated" || kill -0 "$child" 2> /dev/null; then
        echo "$LAUNCH_MODE: expected $unrelated alive and $child reaped" >&2
        exit 1
    fi
    end_process "$unrelated" TERM 1
    if [[ $LAUNCH_MODE == early ]]; then
        [[ $status == 7 ]] || fail "early exit returned $status"
    elif [[ $LAUNCH_MODE == stubborn ]]; then
        grep -F 'roslaunch did not stop' "$out_dir/simulation.log" || fail 'missing escalation'
    else
        [[ $status == 0 && -f $ROS_HOME/interrupt ]] || fail 'launcher missed SIGINT'
    fi
)

test_shutdown_reaps_a_new_session_and_spares_an_unrelated_process_in_ros_home() {
    assert_shutdown graceful
}

test_shutdown_reaps_a_new_session_after_the_launcher_exits_early() {
    assert_shutdown early
}

test_shutdown_reaps_the_nodes_when_the_launcher_ignores_the_interrupt() {
    assert_shutdown stubborn
}

assert_stage_timeout() {
    local stage=$1 program=$2 folder=$sandbox/$1
    (
        prepare_output "$folder"
        start_recording
        # A stand-in that cannot finish before the real timeout command intervenes.
        script_dir=$work_dir
        printf 'import time\ntime.sleep(60)\n' > "$script_dir/$program"
        "$stage" "$STAGE_TIMEOUT"
    ) &
    local recorder=$!
    if wait "$recorder"; then
        echo "$stage succeeded despite its timeout" >&2
        exit 1
    fi
    grep -F "$program failed with exit status 124" "$folder/record.log"
    [[ ! -e $folder/diffbot_drive.mp4 && ! -e $folder/diffbot_drive.json ]]
}

test_driver_fails_when_the_drive_exceeds_the_wall_time_limit() {
    assert_stage_timeout run_driver drive_for_video.py
}

test_encoder_fails_when_encoding_exceeds_the_wall_time_limit() {
    assert_stage_timeout run_encoder encode_drive_video.py
}

main() {
    trap 'chmod -R u+rwx "$sandbox"; rm -r -- "$sandbox"' EXIT
    make_launcher
    local test_name
    for test_name in $(compgen -A function test_); do
        echo "$test_name"
        "$test_name"
    done
    echo 'Recorder shell tests passed.'
}

main "$@"

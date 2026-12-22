#!/usr/bin/env bash
# Record the showcase clip: launch the simulation with the third-person
# camera, send the vessel down the buoy channel, encode an MP4 and a looping
# GIF for the README.
#
#     scripts/record_demo.sh [seconds] [outdir]
#
# Headless on purpose. The Gazebo client is the most expensive thing in the
# scene and nothing here needs it: the camera sensor renders in gzserver, so
# the footage is identical and the run keeps a real-time factor near 1.
set -o pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1

# Long enough to reach (170, 0) at the 2 m/s cruise and be seen to stop
# there, rather than ending mid-passage.
seconds="${1:-130}"
outdir="${2:-docs/media}"
mkdir -p "$outdir"
log="$outdir/record.log"

source /opt/ros/humble/setup.bash
source install/setup.bash || { echo "build first: colcon build --symlink-install"; exit 1; }

# Run on a domain and a Gazebo port of our own. Without this the recording
# shares ROS_DOMAIN_ID 0 and gazebo's default port with anything else on the
# machine: a second simulation's spawner will happily push its robot into
# this server, and this one's into theirs. That is not hypothetical - it is
# how a quadruped ended up in the ocean on the first attempt at this.
export ROS_DOMAIN_ID="${DEMO_DOMAIN_ID:-71}"
export GAZEBO_MASTER_URI="${DEMO_GAZEBO_URI:-http://127.0.0.1:11351}"
echo "isolated on ROS_DOMAIN_ID=$ROS_DOMAIN_ID, $GAZEBO_MASTER_URI"

foreign="$(pgrep -f 'gzserver|gzclient' | tr '\n' ' ')"
[ -n "$foreign" ] && echo "note: other Gazebo processes are running ($foreign); leaving them alone"

ffmpeg_bin="$(python3 -c 'import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())' 2>/dev/null)"
if [ -z "$ffmpeg_bin" ]; then
    echo "need imageio-ffmpeg: python3 -m pip install --user imageio imageio-ffmpeg"
    exit 1
fi

# Only ever stop what this script started. An earlier version swept up every
# gzserver on the machine with pkill and killed an unrelated simulation
# somebody else was running; the launch is its own process group instead, so
# signalling the group reaches its children and nothing else.
cleanup() {
    [ -n "${rec_pid:-}" ] && kill "$rec_pid" 2>/dev/null
    if [ -n "${sim_pgid:-}" ]; then
        kill -INT -- "-$sim_pgid" 2>/dev/null
        for _ in $(seq 1 15); do
            kill -0 -- "-$sim_pgid" 2>/dev/null || break
            sleep 1
        done
        kill -TERM -- "-$sim_pgid" 2>/dev/null
    fi
}
trap cleanup EXIT

echo "launching simulation (headless, demo camera on); log: $log"
setsid ros2 launch usv_bringup sim.launch.py \
    gui:=false rviz:=false demo_camera:=true >"$log" 2>&1 &
sim_pid=$!
sim_pgid="$sim_pid"

echo -n "waiting for the camera to publish"
for _ in $(seq 1 90); do
    if ros2 topic list 2>/dev/null | grep -q '/usv/chase_camera/image_raw'; then
        echo " - up"
        break
    fi
    echo -n .
    sleep 2
done
if ! ros2 topic list 2>/dev/null | grep -q '/usv/chase_camera/image_raw'; then
    echo
    echo "camera never appeared; tail of $log:"
    tail -25 "$log"
    exit 1
fi

# Let the hull settle onto the waves before the first frame: spawned at
# z=0.15 it drops, and the first second looks like a dropped boat.
sleep 6

echo "recording ${seconds}s"
python3 scripts/record_demo.py --topic /usv/chase_camera/image_raw \
    --out "$outdir/demo.mp4" --seconds "$seconds" --stills 15 &
rec_pid=$!

sleep 3
echo "sending the vessel down the channel to (170, 0)"
ros2 run usv_navigation send_goal 170 0 >>"$log" 2>&1

wait "$rec_pid"
rec_status=$?
unset rec_pid
if [ "$rec_status" -ne 0 ]; then
    echo "recording failed; tail of $log:"
    tail -25 "$log"
    exit 1
fi

echo "stopping the simulation"
kill -INT -- "-$sim_pgid" 2>/dev/null
for _ in $(seq 1 15); do
    kill -0 -- "-$sim_pgid" 2>/dev/null || break
    sleep 1
done
unset sim_pgid sim_pid

# The GIF is the README's hero image, so it is a deliberate crop of the run,
# not the whole thing: a 10 s window, half size, 12 fps. Generating a palette
# first and dithering against it keeps the sea from banding into mud, which
# is exactly what a single-pass GIF does to gradients like water.
# Every pixel of a seascape changes every frame, so none of the usual GIF
# savings apply and size is governed almost entirely by width x fps x length:
# 640 px / 12 fps / 10 s came to 15 MB, 560 / 10 / 8 to 5.6 MB, and these
# settings to 3.3 MB, which is what a README should carry. The palette is
# built from the clip itself and dithered against, or the water bands into
# flat mud. The window is the pass with the moving patrol boat.
gif_start="${GIF_START:-55}"
gif_len="${GIF_LEN:-7}"
gif_fps="${GIF_FPS:-9}"
gif_width="${GIF_WIDTH:-480}"

echo "encoding the GIF (${gif_len}s from ${gif_start}s, ${gif_width}px @ ${gif_fps}fps)"
gif_filters="fps=${gif_fps},scale=${gif_width}:-2:flags=lanczos"
"$ffmpeg_bin" -y -loglevel error -ss "$gif_start" -t "$gif_len" \
    -i "$outdir/demo.mp4" \
    -vf "${gif_filters},palettegen=max_colors=128:stats_mode=diff" \
    "$outdir/.palette.png" || exit 1
"$ffmpeg_bin" -y -loglevel error -ss "$gif_start" -t "$gif_len" \
    -i "$outdir/demo.mp4" -i "$outdir/.palette.png" \
    -lavfi "${gif_filters}[v];[v][1:v]paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle" \
    -loop 0 "$outdir/demo.gif" || exit 1
rm -f "$outdir/.palette.png"

echo
echo "done:"
ls -lh "$outdir"/demo.mp4 "$outdir"/demo.gif 2>/dev/null \
    | awk '{printf "  %-28s %s\n", $9, $5}'

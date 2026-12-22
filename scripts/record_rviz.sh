#!/usr/bin/env bash
# Record the autonomy view - costmap, LiDAR returns, planned path, markers -
# by capturing the RViz window while the vessel runs a mission.
#
#     scripts/record_rviz.sh [seconds] [outdir]
#
# This one cannot be headless: RViz has to be on a real display to be
# captured. Gazebo's own window stays off, so the only thing rendering for
# the screen is RViz itself.
#
# The grab is by X window id, never the root window. That is not only
# tidier - under WSLg it is the only thing that works, because each X client
# gets its own Wayland surface and the X root has no pixels in it: grabbing
# the root at the window's coordinates returns pure black.
set -o pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1

seconds="${1:-95}"
outdir="${2:-docs/media}"
mkdir -p "$outdir"
log="$outdir/rviz_record.log"

if [ -z "${DISPLAY:-}" ]; then
    echo "no DISPLAY: RViz cannot be shown, so it cannot be captured."
    exit 1
fi

source /opt/ros/humble/setup.bash
source install/setup.bash || { echo "build first"; exit 1; }

ff="$(python3 -c 'import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())' 2>/dev/null)"
[ -z "$ff" ] && { echo "need: python3 -m pip install --user imageio-ffmpeg"; exit 1; }

# Same isolation as the chase-camera recording: our own domain and Gazebo
# port, and we only ever signal our own process group.
export ROS_DOMAIN_ID="${DEMO_DOMAIN_ID:-71}"
export GAZEBO_MASTER_URI="${DEMO_GAZEBO_URI:-http://127.0.0.1:11351}"
echo "isolated on ROS_DOMAIN_ID=$ROS_DOMAIN_ID, $GAZEBO_MASTER_URI"

cleanup() {
    [ -n "${ff_pid:-}" ] && kill "$ff_pid" 2>/dev/null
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

echo "launching simulation with RViz; log: $log"
setsid ros2 launch usv_bringup sim.launch.py \
    gui:=false rviz:=true >"$log" 2>&1 &
sim_pgid=$!

echo -n "waiting for the RViz window"
geom=""
for _ in $(seq 1 60); do
    wid="$(xwininfo -root -tree 2>/dev/null \
        | grep -iE '"[^"]*(rviz|RViz)[^"]*"' \
        | grep -vi 'rviz2\?_?[a-z]*: ' \
        | head -1 | awk '{print $1}')"
    if [ -n "$wid" ]; then
        info="$(xwininfo -id "$wid" 2>/dev/null)"
        w="$(echo "$info" | awk '/Width:/{print $2}')"
        h="$(echo "$info" | awk '/Height:/{print $2}')"
        x="$(echo "$info" | awk '/Absolute upper-left X:/{print $4}')"
        y="$(echo "$info" | awk '/Absolute upper-left Y:/{print $4}')"
        # x264 needs even dimensions.
        w=$(( w / 2 * 2 )); h=$(( h / 2 * 2 ))
        if [ "${w:-0}" -gt 400 ] && [ "${h:-0}" -gt 300 ]; then
            geom="${w}x${h} at +${x},${y}"
            break
        fi
    fi
    echo -n .
    sleep 2
done

if [ -z "$geom" ]; then
    echo
    echo "never found an RViz window. Tail of $log:"
    tail -20 "$log"
    exit 1
fi
echo " - found: $geom"

# Let the displays populate, then keep one frame so the capture region can
# be checked before anyone trusts the video.
sleep 12
"$ff" -y -loglevel error -f x11grab -window_id "$wid" -video_size "${w}x${h}" \
    -i "$DISPLAY" -frames:v 1 "$outdir/rviz_testframe.png"
echo "test frame: $outdir/rviz_testframe.png"

echo "sending the vessel down the channel to (170, 0)"
ros2 run usv_navigation send_goal 170 0 >>"$log" 2>&1

echo "capturing ${seconds}s of RViz"
"$ff" -y -loglevel error -f x11grab -framerate 20 -window_id "$wid" \
    -video_size "${w}x${h}" -i "$DISPLAY" -t "$seconds" \
    -c:v libx264 -preset medium -crf 24 -pix_fmt yuv420p \
    "$outdir/nav.mp4" &
ff_pid=$!
wait "$ff_pid"
status=$?
unset ff_pid
[ "$status" -ne 0 ] && { echo "capture failed"; exit 1; }

echo "stopping the simulation"
kill -INT -- "-$sim_pgid" 2>/dev/null
for _ in $(seq 1 15); do
    kill -0 -- "-$sim_pgid" 2>/dev/null || break
    sleep 1
done
unset sim_pgid

echo "encoding the GIF"
gs="${GIF_START:-40}"; gl="${GIF_LEN:-7}"; gw="${GIF_WIDTH:-480}"; gf="${GIF_FPS:-9}"
filt="fps=${gf},scale=${gw}:-2:flags=lanczos"
"$ff" -y -loglevel error -ss "$gs" -t "$gl" -i "$outdir/nav.mp4" \
    -vf "${filt},palettegen=max_colors=128:stats_mode=diff" "$outdir/.pal.png" || exit 1
"$ff" -y -loglevel error -ss "$gs" -t "$gl" -i "$outdir/nav.mp4" -i "$outdir/.pal.png" \
    -lavfi "${filt}[v];[v][1:v]paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle" \
    -loop 0 "$outdir/nav.gif" || exit 1
rm -f "$outdir/.pal.png"

echo
ls -lh "$outdir"/nav.mp4 "$outdir"/nav.gif | awk '{printf "  %-30s %s\n", $9, $5}'

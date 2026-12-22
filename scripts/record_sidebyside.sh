#!/usr/bin/env bash
# Record the vessel and the autonomy at the same time, from one run, and
# compose them side by side.
#
#     scripts/record_sidebyside.sh [wall_seconds] [outdir]
#
# Why one run rather than stacking the two clips already recorded: those
# came from separate launches. The sea is the same but the timing is not,
# so the boat in one panel would not be where the plan in the other panel
# says it is. A side-by-side is a claim that the two views are the same
# moment, and that claim has to be true.
#
# Both panels are therefore paced by the WALL clock - the screen grab can
# be paced by nothing else - and both are started and stopped together.
# With RViz and Gazebo both rendering, the real-time factor drops well
# below 1, so this covers less mission per second than the headless run.
set -o pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1

seconds="${1:-200}"
outdir="${2:-docs/media}"
mkdir -p "$outdir"
log="$outdir/sbs_record.log"

[ -z "${DISPLAY:-}" ] && { echo "no DISPLAY: RViz cannot be captured"; exit 1; }

source /opt/ros/humble/setup.bash
source install/setup.bash || { echo "build first"; exit 1; }
ff="$(python3 -c 'import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())' 2>/dev/null)"
[ -z "$ff" ] && { echo "need imageio-ffmpeg"; exit 1; }

export ROS_DOMAIN_ID="${DEMO_DOMAIN_ID:-71}"
export GAZEBO_MASTER_URI="${DEMO_GAZEBO_URI:-http://127.0.0.1:11351}"
echo "isolated on ROS_DOMAIN_ID=$ROS_DOMAIN_ID, $GAZEBO_MASTER_URI"

cleanup() {
    [ -n "${grab_pid:-}" ] && kill -INT "$grab_pid" 2>/dev/null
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

echo "launching simulation with RViz and the chase camera; log: $log"
setsid ros2 launch usv_bringup sim.launch.py \
    gui:=false rviz:=true demo_camera:=true >"$log" 2>&1 &
sim_pgid=$!

echo -n "waiting for the RViz window"
for _ in $(seq 1 60); do
    wid="$(xwininfo -root -tree 2>/dev/null \
        | grep -iE '"[^"]*rviz[^"]*"' | head -1 | awk '{print $1}')"
    if [ -n "$wid" ]; then
        info="$(xwininfo -id "$wid" 2>/dev/null)"
        w="$(echo "$info" | awk '/Width:/{print $2}')"; w=$(( w / 2 * 2 ))
        h="$(echo "$info" | awk '/Height:/{print $2}')"; h=$(( h / 2 * 2 ))
        [ "${w:-0}" -gt 400 ] && [ "${h:-0}" -gt 300 ] && break
    fi
    echo -n .; sleep 2
done
[ -z "${wid:-}" ] && { echo; echo "no RViz window"; tail -20 "$log"; exit 1; }
echo " - ${w}x${h}"

echo -n "waiting for the chase camera"
for _ in $(seq 1 60); do
    ros2 topic list 2>/dev/null | grep -q '/usv/chase_camera/image_raw' && break
    echo -n .; sleep 2
done
echo " - up"

sleep 10   # let the hull settle and the displays populate

echo "starting both recorders"
"$ff" -y -loglevel error -f x11grab -framerate 20 -window_id "$wid" \
    -video_size "${w}x${h}" -i "$DISPLAY" -t "$((seconds + 30))" \
    -c:v libx264 -preset veryfast -crf 24 -pix_fmt yuv420p \
    "$outdir/sbs_rviz.mp4" &
grab_pid=$!

python3 scripts/record_demo.py --topic /usv/chase_camera/image_raw \
    --out "$outdir/sbs_chase.mp4" --seconds "$seconds" --wall-clock &
rec_pid=$!

sleep 3
echo "sending the vessel down the channel to (170, 0)"
ros2 run usv_navigation send_goal 170 0 >>"$log" 2>&1

wait "$rec_pid"; status=$?
unset rec_pid
# Ending the grab the moment the other recorder stops is what keeps the two
# panels the same length; SIGINT lets ffmpeg close the file properly.
kill -INT "$grab_pid" 2>/dev/null
wait "$grab_pid" 2>/dev/null
unset grab_pid
[ "$status" -ne 0 ] && { echo "chase recording failed"; tail -20 "$log"; exit 1; }

echo "stopping the simulation"
kill -INT -- "-$sim_pgid" 2>/dev/null
for _ in $(seq 1 15); do kill -0 -- "-$sim_pgid" 2>/dev/null || break; sleep 1; done
unset sim_pgid

font=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf
crop="crop=1136:896:442:66"     # RViz 3D viewport, without the side panels
lab="fontfile=${font}:fontcolor=white:fontsize=26:box=1:boxcolor=black@0.55:boxborderw=10:x=20:y=20"

echo "composing the side-by-side"
"$ff" -y -loglevel error -i "$outdir/sbs_chase.mp4" -i "$outdir/sbs_rviz.mp4" \
    -filter_complex "\
[0:v]scale=-2:720,drawtext=${lab}:text='Vessel'[l];\
[1:v]${crop},scale=-2:720,drawtext=${lab}:text='Autonomy  -  costmap, LiDAR, plan'[r];\
[l][r]hstack=inputs=2,scale=1920:-2,format=yuv420p[v]" \
    -map '[v]' -c:v libx264 -preset medium -crf 24 -shortest \
    "$outdir/sidebyside.mp4" || exit 1

echo "encoding the GIF"
gs="${GIF_START:-60}"; gl="${GIF_LEN:-7}"; gw="${GIF_WIDTH:-640}"; gf="${GIF_FPS:-8}"
filt="fps=${gf},scale=${gw}:-2:flags=lanczos"
"$ff" -y -loglevel error -ss "$gs" -t "$gl" -i "$outdir/sidebyside.mp4" \
    -vf "${filt},palettegen=max_colors=128:stats_mode=diff" "$outdir/.pal.png" || exit 1
"$ff" -y -loglevel error -ss "$gs" -t "$gl" -i "$outdir/sidebyside.mp4" -i "$outdir/.pal.png" \
    -lavfi "${filt}[v];[v][1:v]paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle" \
    -loop 0 "$outdir/sidebyside.gif" || exit 1
rm -f "$outdir/.pal.png"

echo
ls -lh "$outdir"/sidebyside.mp4 "$outdir"/sidebyside.gif \
    | awk '{printf "  %-32s %s\n", $9, $5}'

#!/usr/bin/env bash
# Record the front cameras' H.264 streams as they come from the camera Pi, with no decoding:
# a few MB a minute each, nothing for the Orin's CPU. For offline work at a desk: run the
# detector over the drive, name the lidar's things, take what can move out of the NDT map
# (Ben, 29 Nov: "maybe for some offline processing if we canputre video?"; TODO 312).
#
# usage: tools/record_video.sh OUT_DIR [HOST] [CAMERAS]
#        tools/record_video.sh --print [HOST] [CAMERAS]   the streams it would record, then exit
#   OUT_DIR  where <camera>.ts (MPEG-TS) and <camera>.start go (tools/record.sh --video: the bag's folder)
#   HOST     the camera Pi (default: camera_stream's host in machines/orin.yaml)
#   CAMERAS  comma separated (default: camera_stream's cameras there): rtsp://HOST:8554/<camera>
#
# <camera>.start holds the wall-clock time (s since 1970, UTC) ffmpeg started: the bag's
# messages carry the same clock, so a frame's time is start + its time in the file. Keep
# the computers' clocks in step (chrony: docs/car-network.md). Stops on Ctrl-C or SIGTERM.
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:?usage: tools/record_video.sh OUT_DIR [HOST] [CAMERAS]}
machine=ros/bringup/aav_bringup/config/machines/orin.yaml
setting() {  # the first "  <name>: <value>" under camera_stream:, comments dropped
  awk -v key="$1" '/^camera_stream:/ {on=1; next} /^[^ #]/ {on=0}
    on && $1 == key":" {print $2; exit}' "$machine"
}
host=${2:-$(setting host)}
cameras=${3:-$(setting cameras)}
[[ -n "$host" && -n "$cameras" ]] || { echo "no camera host or cameras in $machine" >&2; exit 2; }
IFS=, read -r -a list <<< "$cameras"
if [[ "$out" == --print ]]; then
  for camera in "${list[@]}"; do echo "rtsp://$host:8554/$camera"; done
  exit 0
fi
command -v ffmpeg >/dev/null || { echo "ffmpeg isn't here: run through pixi" >&2; exit 2; }
mkdir -p "$out"
pids=()
stop() {
  # One SIGINT each: ffmpeg ends its file. A second one makes it quit at once, so Ctrl-C
  # (which reaches ffmpeg too, through the terminal) only waits here.
  for pid in ${pids[@]+"${pids[@]}"}; do kill -INT "$pid" 2>/dev/null || true; done
  wait || true
}
trap 'wait || true' INT
trap stop TERM
for camera in "${list[@]}"; do
  url="rtsp://$host:8554/$camera"
  echo "recording $url -> $out/$camera.ts"
  python3 -c 'import time; print(f"{time.time():.3f}")' > "$out/$camera.start"
  # MPEG-TS: written as it comes, so even a cut-off file plays to its last packet.
  ffmpeg -nostdin -loglevel error -rtsp_transport tcp -i "$url" -c copy -map 0:v \
    -f mpegts -flush_packets 1 "$out/$camera.ts" &
  pids+=("$!")
done
wait

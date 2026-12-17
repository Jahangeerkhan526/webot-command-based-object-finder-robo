#!/bin/bash
# Runs the unchanged robot controller in a copy of the world, with a recorder added.
set -eo pipefail
export DEBIAN_FRONTEND=noninteractive PYTHONUNBUFFERED=1 LIBGL_ALWAYS_SOFTWARE=1
apt-get update -qq
apt-get install -y -qq python3-opencv ffmpeg xvfb >/dev/null
python3 -c "import cv2, numpy; print('opencv', cv2.__version__, 'numpy', numpy.__version__)"

cd /project
rm -f results/run.mp4
# Use the protos bundled with Webots instead of downloading them (downloads hung on run 1).
sed -E 's#"https://raw.githubusercontent.com/cyberbotics/webots/[^/]+/projects/#"webots://projects/#' \
  worlds/command-base-bot.wbt > worlds/recording.wbt
grep EXTERNPROTO worlds/recording.wbt
cat >> worlds/recording.wbt <<'W'
Robot {
  name "recorder"
  controller "recorder"
  supervisor TRUE
}
W
LOG=/tmp/webots.log
timeout 3000 xvfb-run -a -s "-screen 0 1920x1080x24" \
  webots --stdout --stderr --batch --mode=fast /project/worlds/recording.wbt > >(tee $LOG) 2>&1 &
WEBOTS=$!
# Give up early if the robot controller has not started within 10 minutes.
for i in $(seq 1 60); do
  grep -q "COMMAND LIST" $LOG && break
  kill -0 $WEBOTS 2>/dev/null || break
  sleep 10
done
if ! grep -q "COMMAND LIST" $LOG; then
  echo "ERROR: robot controller did not start within 10 minutes"
  pkill -f webots || true
  exit 1
fi
echo "Robot controller started"
wait $WEBOTS
test -s results/run.mp4
ffprobe -v error -show_entries format=duration,size -of default=nw=1 results/run.mp4

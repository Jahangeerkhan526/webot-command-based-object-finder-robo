#!/bin/bash
# Runs the unchanged robot controller in a copy of the world, with a recorder added.
set -eo pipefail
export DEBIAN_FRONTEND=noninteractive PYTHONUNBUFFERED=1 LIBGL_ALWAYS_SOFTWARE=1
apt-get update -qq
apt-get install -y -qq python3-opencv ffmpeg xvfb >/dev/null
python3 -c "import cv2, numpy; print('opencv', cv2.__version__, 'numpy', numpy.__version__)"

cd /project
rm -f results/run.mp4
cp worlds/command-base-bot.wbt worlds/recording.wbt
cat >> worlds/recording.wbt <<'W'
Robot {
  name "recorder"
  controller "recorder"
  supervisor TRUE
}
W
timeout 3000 xvfb-run -a -s "-screen 0 1920x1080x24" \
  webots --stdout --stderr --batch --mode=fast /project/worlds/recording.wbt
test -s results/run.mp4
ffprobe -v error -show_entries format=duration,size -of default=nw=1 results/run.mp4

#!/bin/bash
# Runs the unchanged robot controller in a copy of the world, with a recorder added.
set -eo pipefail
export DEBIAN_FRONTEND=noninteractive PYTHONUNBUFFERED=1 LIBGL_ALWAYS_SOFTWARE=1
apt-get update -qq
apt-get install -y -qq python3-opencv ffmpeg xvfb unzip >/dev/null
python3 -c "import cv2, numpy; print('opencv', cv2.__version__, 'numpy', numpy.__version__)"

# Official offline asset cache (downloaded by the workflow), so nothing is fetched during the run.
mkdir -p ~/.cache/Cyberbotics/Webots ~/.config/Cyberbotics
rm -rf /tmp/assets-unzip && mkdir /tmp/assets-unzip
unzip -q /assets/assets.zip -d /tmp/assets-unzip
ASSETS=$(dirname "$(find /tmp/assets-unzip -type f | head -1)")
mv "$ASSETS" ~/.cache/Cyberbotics/Webots/assets
echo "assets installed: $(ls ~/.cache/Cyberbotics/Webots/assets | wc -l) files"
printf '[Network]\ncacheSize=2048\n' > ~/.config/Cyberbotics/Webots-R2025a.conf

cd /project
rm -f results/run.mp4
# Point the copy at Webots R2025a, whose assets are installed offline below.
sed -E 's#raw.githubusercontent.com/cyberbotics/webots/R20[0-9]{2}[a-z]/#raw.githubusercontent.com/cyberbotics/webots/R2025a/#' \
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

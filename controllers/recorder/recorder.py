"""Films the arena and logs how close the robot really is to each object."""
import math
import time
from controller import Supervisor

MAX_SIM_SECONDS = 300
MAX_WALL_SECONDS = 35 * 60
STILL_SECONDS = 8

sup = Supervisor()
step = int(sup.getBasicTimeStep())
children = sup.getRoot().getField("children")

robot, view, objects = None, None, {}
for i in range(children.getCount()):
    node = children.getMFNode(i)
    kind = node.getTypeName()
    if kind == "E-puck":
        robot = node
    elif kind == "Viewpoint":
        view = node
    elif kind == "Solid":
        objects[node.getField("name").getSFString()] = node.getPosition()

# Look across the whole arena from one side, tilted down.
view.getField("position").setSFVec3f([-2.0, 2.35, 1.9])
view.getField("orientation").setSFRotation([0, 1, 0, 0.68])
sup.step(step)

sup.movieStartRecording("/project/results/run.mp4", 1280, 720, 0, 90, 1, False)
wall_start, last_log, still_since, last_pose = time.time(), -1.0, 0.0, None
reason = "simulation ended"

while sup.step(step) != -1:
    now = sup.getTime()
    x, y, _ = robot.getPosition()
    m = robot.getOrientation()
    heading = math.atan2(m[3], m[0])
    if last_pose is None or math.dist((x, y, heading), last_pose) > 0.002:
        last_pose, still_since = (x, y, heading), now
    if now - last_log >= 0.5:
        last_log = now
        name, dist = min(((n, math.dist((x, y), p[:2])) for n, p in objects.items()),
                         key=lambda item: item[1])
        print(f"TRACK t={now:.1f} x={x:.3f} y={y:.3f} nearest={name!r} distance={dist:.3f}")
    if now - still_since > STILL_SECONDS:
        reason = "robot stopped moving"
        break
    if now > MAX_SIM_SECONDS:
        reason = "simulation time limit"
        break
    if time.time() - wall_start > MAX_WALL_SECONDS:
        reason = "real time limit"
        break

print(f"RECORDER finished: {reason} at t={sup.getTime():.1f}")
sup.movieStopRecording()
while not sup.movieIsReady() and not sup.movieFailed():
    if sup.step(step) == -1:
        break
print("RECORDER movie failed:", sup.movieFailed())
sup.simulationQuit(1 if sup.movieFailed() else 0)
sup.step(step)

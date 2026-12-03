# Observation-site planning fix

Based on Full ROS Camera Fix; the camera, executor configuration, sensor thresholds,
velocity controller, and virtual gate footprint are unchanged.

- Select Goal Site now checks that the detached gate has a known-free departure
  and a reachable side observation point with a route back to the entry.
- Deploy Goal checks the same condition again using the actual docking pose.
- Observe User tries the original side points first, then more lateral offsets
  (0.55–1.40 m) and more longitudinal positions (15–95% of user-to-gate distance).
- Both direct and A* paths use the existing inflated virtual gate, mapped-free
  cells and 0.30 m robot / 0.45 m user clearance. The search is time-bounded;
  failure does not prove that every possible viewpoint is inaccessible.
- If observation fails after deployment, recover the virtual gate if safe or
  restart the virtual mission. Auto Explore remains disallowed while detached.

Test with no physical gates, no people in the driving area, a floor marker for
user position, and STOP Robot ready. Stop the dashboard, back up/overlay the
archive into the existing web directory, and restart with bash start.sh.
Start a fresh mission from the marked user position. Explore, stop, select,
drive, deploy, observe. If it fails, send the dashboard mission map preview,
coordinates and exact error, not only the RViz screenshot. Actual hardware
behavior and physical mechanism clearance have not been validated by these tests.

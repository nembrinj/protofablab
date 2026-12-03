# Virtual gate departure and retrieval

Apply over BallMate Full Cycle + Sensor Pause Fix + Sensor Status Fix.
Only mission.py, mission_map.py, static/index.html and the updated regression tests change.
The existing clock sync, DDS setup, browser watchdog and sensor stop limits are unchanged.

Assumed geometry: gates in front of the robot during docking, +X in the docking frame.
Virtual envelope: 0.18 to 0.65 m in front of robot centre, width 0.70 m; extra margin 0.05 m, plus existing robot clearance 0.30 m. These are provisional, NOT measured CAD dimensions. Measure mounting orientation, gate envelope, footprint and safe docking approach before physical gate tests.

Test only with virtual gates, no person in the robot's test area.
1. Start Mission & Mapping, Auto Explore, STOP Robot.
2. Select Goal Site, Drive to Goal. Mark robot centre and heading on floor.
3. Deploy Goal: reverse 45 cm at up to 0.04 m/s. Do not spin in the release corridor. Red gate zone appears on mission map (not RViz).
4. Observe User: route around red zone, stop on side, face user floor mark.
5. With camera enabled and calibrated, Start Exercise Recording (optional), Finish Exercise / Find Ball. Place orange ball in reachable known-free area. No person in travel area.
6. Return to Goal: return to saved entry from outside gate zone, align there, move forward along docking axis. Compare to floor mark. Real LiDAR and map checks are still active; no physical docking.
7. Collect Ball (virtual), Return to User. Ball remains on floor; capture is simulated.
8. After individual tests pass, repeat with Auto Setup and Finish Exercise / Auto Retrieve.

If no safe side or reverse route exists, stop and map more free floor. Do not override collision checks. Use Autonomous Mission controls only while gates are virtually detached. Existing manual controls are not gate-aware. No changes to real ROS map or servo outputs.

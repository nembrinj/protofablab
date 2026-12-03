"""Stop old mapping/navigation launches on this laptop, not robot bringup on tbot."""

from ros_processes import clean_old_ros, local_ros_groups

if __name__ == "__main__":
    groups = local_ros_groups()
    print(f"Cleaning {len(groups)} old laptop ROS session(s)...")
    clean_old_ros()
    print("Done. robot.launch.py on TurtleBot is untouched.")

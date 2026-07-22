#!/usr/bin/env python3

import os
import math
import numpy as np

import rosbag2_py
from rclpy.serialization import deserialize_message

from geometry_msgs.msg import PoseStamped
from cbf_event_pkg.msg import ObstacleArray


# ============================================================
# Paths
# ============================================================

bag_path = "/home/tochi/tochi_rosbags/trial_03"

data_dir = "/home/tochi/reef_ws/src/cbf_event_pkg/data/rosbag"

os.makedirs(data_dir, exist_ok=True)


# ============================================================
# Open ROS2 bag
# ============================================================

storage_options = rosbag2_py.StorageOptions(
    uri=bag_path,
    storage_id="sqlite3"
)

converter_options = rosbag2_py.ConverterOptions(
    input_serialization_format="cdr",
    output_serialization_format="cdr"
)


reader = rosbag2_py.SequentialReader()

reader.open(
    storage_options,
    converter_options
)


# ============================================================
# Storage
# ============================================================

robot_x = []
robot_y = []
robot_yaw = []
robot_t = []

obstacle_world_x = []
obstacle_world_y = []
obstacle_radius = []

obstacle_msgs = []


# ============================================================
# Quaternion -> yaw
# ============================================================

def quaternion_to_yaw(q):

    siny = 2.0 * (q.w*q.z + q.x*q.y)

    cosy = 1.0 - 2.0 * (q.y*q.y + q.z*q.z)

    return math.atan2(
        siny,
        cosy
    )


# ============================================================
# Read bag
# ============================================================

while reader.has_next():

    topic, data, timestamp = reader.read_next()


    if topic == "/holorob/nwu/pose_stamped":

        msg = deserialize_message(
            data,
            PoseStamped
        )


        robot_x.append(
            msg.pose.position.x
        )

        robot_y.append(
            msg.pose.position.y
        )


        robot_yaw.append(
            quaternion_to_yaw(
                msg.pose.orientation
            )
        )


        robot_t.append(timestamp)



    elif topic == "/detected_obstacles":

        msg = deserialize_message(
            data,
            ObstacleArray
        )


        obstacle_msgs.append(
            (
                timestamp,
                msg
            )
        )


print("--------------------------------")
print("Robot poses:", len(robot_x))
print("Obstacle messages:", len(obstacle_msgs))


# ============================================================
# Transform obstacles to world frame
# ============================================================

for obs_time, msg in obstacle_msgs:


    if len(robot_t) == 0:
        continue


    # Find closest robot pose

    index = min(
        range(len(robot_t)),
        key=lambda i:
            abs(robot_t[i] - obs_time)
    )


    rx = robot_x[index]
    ry = robot_y[index]
    yaw = robot_yaw[index]


    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)


    for obs in msg.obstacles:


        # obstacle position in robot frame

        ox = obs.x
        oy = obs.y


        # transform robot frame -> world frame

        wx = (
            rx
            + cos_y * ox
            - sin_y * oy
        )

        wy = (
            ry
            + sin_y * ox
            + cos_y * oy
        )


        obstacle_world_x.append(wx)
        obstacle_world_y.append(wy)
        obstacle_radius.append(obs.radius)



print("Total obstacle points:",
      len(obstacle_world_x))


# ============================================================
# Downsample Data (Max 500 points)
# ============================================================

def downsample(data_list, max_len=500):
    if len(data_list) <= max_len:
        return data_list
    
    # Get evenly spaced indices across the entire array
    indices = np.linspace(0, len(data_list) - 1, max_len, dtype=int)
    return [data_list[i] for i in indices]

robot_x = downsample(robot_x)
robot_y = downsample(robot_y)

obstacle_world_x = downsample(obstacle_world_x)
obstacle_world_y = downsample(obstacle_world_y)
obstacle_radius = downsample(obstacle_radius)

print("--------------------------------")
print(f"Downsampled robot poses to: {len(robot_x)}")
print(f"Downsampled obstacle points to: {len(obstacle_world_x)}")


# ============================================================
# Save PGFPlots data
# ============================================================

robot_file = os.path.join(
    data_dir,
    "trial_03_robot_trajectory.dat"
)


obstacle_file = os.path.join(
    data_dir,
    "trial_03_obstacles.dat"
)


circle_file = os.path.join(
    data_dir,
    "trial_03_obstacle_circles.tex"
)



# Robot trajectory

np.savetxt(
    robot_file,
    np.column_stack(
        (
            robot_x,
            robot_y
        )
    ),
    header="x y"
)



# Obstacles

np.savetxt(
    obstacle_file,
    np.column_stack(
        (
            obstacle_world_x,
            obstacle_world_y,
            obstacle_radius
        )
    ),
    header="x y radius"
)



# TikZ obstacle circles

with open(circle_file, "w") as f:

    for x, y, r in zip(
        obstacle_world_x,
        obstacle_world_y,
        obstacle_radius
    ):

        f.write(
            "\\draw[orange, opacity=0.25] "
            f"(axis cs:{x},{y}) circle ({r});\n"
        )


print("--------------------------------")
print("Generated files:")
print(robot_file)
print(obstacle_file)
print(circle_file)
print("--------------------------------")
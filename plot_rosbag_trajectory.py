#!/usr/bin/env python3

import rosbag2_py
from rclpy.serialization import deserialize_message

from geometry_msgs.msg import PoseStamped
from cbf_event_pkg.msg import ObstacleArray

import matplotlib.pyplot as plt
import math
import bisect


bag_path = "/home/hen/tochi_rosbags/trial_03"


storage_options = rosbag2_py.StorageOptions(
    uri=bag_path,
    storage_id="sqlite3"
)

converter_options = rosbag2_py.ConverterOptions(
    input_serialization_format="cdr",
    output_serialization_format="cdr"
)


reader = rosbag2_py.SequentialReader()
reader.open(storage_options, converter_options)


# Storage
robot_x = []
robot_y = []
robot_yaw = []
robot_t = []

obstacle_world_x = []
obstacle_world_y = []
obstacle_radius = []

obstacle_msgs = []


# Quaternion -> yaw
def quaternion_to_yaw(q):

    siny = 2.0 * (q.w*q.z + q.x*q.y)
    cosy = 1.0 - 2.0 * (q.y*q.y + q.z*q.z)

    return math.atan2(siny, cosy)


# Read bag
while reader.has_next():

    topic, data, timestamp = reader.read_next()


    if topic == "/holorob/nwu/pose_stamped":

        msg = deserialize_message(data, PoseStamped)

        robot_x.append(msg.pose.position.x)
        robot_y.append(msg.pose.position.y)

        robot_yaw.append(
            quaternion_to_yaw(msg.pose.orientation)
        )

        robot_t.append(timestamp)


    elif topic == "/detected_obstacles":

        msg = deserialize_message(data, ObstacleArray)

        obstacle_msgs.append(
            (
                timestamp,
                msg
            )
        )


print("Robot poses:", len(robot_x))
print("Obstacle messages:", len(obstacle_msgs))


# Convert obstacles to world frame

for obs_time, msg in obstacle_msgs:


    if len(robot_t) == 0:
        continue


    # Find closest robot pose timestamp
    index = min(
        range(len(robot_t)),
        key=lambda i: abs(robot_t[i] - obs_time)
    )


    rx = robot_x[index]
    ry = robot_y[index]
    yaw = robot_yaw[index]


    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)


    for obs in msg.obstacles:

        # obstacle in robot frame
        ox = obs.x
        oy = obs.y


        # transform base_link -> nwu
        wx = rx + cos_y*ox - sin_y*oy
        wy = ry + sin_y*ox + cos_y*oy


        obstacle_world_x.append(wx)
        obstacle_world_y.append(wy)
        obstacle_radius.append(obs.radius)



print("Total obstacle points:", len(obstacle_world_x))


# Plot

plt.figure(figsize=(10,10))

ax = plt.gca()


# robot trajectory
plt.plot(
    robot_x,
    robot_y,
    'b-',
    linewidth=2,
    label="Robot trajectory"
)


plt.scatter(
    robot_x[0],
    robot_y[0],
    c="green",
    s=100,
    label="Start"
)


plt.scatter(
    robot_x[-1],
    robot_y[-1],
    c="red",
    s=100,
    label="End"
)



# obstacle detections

plt.scatter(
    obstacle_world_x,
    obstacle_world_y,
    c="orange",
    s=40,
    label="Obstacle detections"
)


# draw obstacle safety circles

for x,y,r in zip(
        obstacle_world_x,
        obstacle_world_y,
        obstacle_radius):

    circle = plt.Circle(
        (x,y),
        r,
        color="orange",
        alpha=0.15
    )

    ax.add_patch(circle)



plt.axis("equal")
plt.grid(True)

plt.xlabel("X (m)")
plt.ylabel("Y (m)")

plt.title(
    "Trial 03 Robot Trajectory + Obstacles (World Frame)"
)

plt.legend()

plt.show()
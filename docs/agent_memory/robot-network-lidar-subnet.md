---
name: robot-network-lidar-subnet
description: "Robot Wi-Fi and the VLP-16 cable share 192.168.1.0/24, so traffic to a base PC goes out the LiDAR cable unless the LiDAR route is narrowed"
metadata:
  node_type: memory
  type: project
  originSessionId: 0b501d0e-e14d-4b6b-95c7-7ffb5bbcd0c1
  modified: 2026-12-09T03:26:55.972Z
---

As of 2026-12-08 the robot Wi-Fi (VICTOR3_5g, wlp59s0) gets 192.168.1.131/24 (metric 600). The LiDAR connection `lidar-direct` (enxf44dad08dc4e) is 192.168.1.100/24 (metric 100), and the VLP-16 is at 192.168.1.103. A base PC on 192.168.1.x is therefore routed out the LiDAR cable, and ROS 2 discovery fails.

The VLP-16 sends to 255.255.255.255 (checked in its settings.json), so narrowing is safe: `nmcli con mod lidar-direct ipv4.addresses 192.168.1.100/32 ipv4.routes "192.168.1.103/32"`. Robot NTP is off and SSH server is inactive, so the old clock sync over SSH from the log does not work.

**Why:** The base PC workflow (RViz goals and rqt service calls to the robot) needs unicast between the two computers.
**How to apply:** Check `ip route` on the robot first when base PC topics are missing. Apply the nmcli change only while the robot stacks are stopped, because a LiDAR drop makes ICP odometry lose track. Related: [[base-station-dock-workflow]]

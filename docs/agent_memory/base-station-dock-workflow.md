---
name: base-station-dock-workflow
description: "The user's chosen mission flow: base PC waypoints, manual rqt trigger for docking, automatic route return"
metadata:
  node_type: memory
  type: project
  originSessionId: 0b501d0e-e14d-4b6b-95c7-7ffb5bbcd0c1
  modified: 2026-12-09T03:26:59.040Z
---

The user decided (2026-12-08) on this flow. The base PC sends RViz 2D Goal Pose waypoints to /route/waypoint. At the last waypoint the user calls /route/dock_and_return from rqt Service Caller. dock_mission then docks, backs out and calls /route/return. Docking is not triggered automatically on arrival.

**Why:** The user wants manual control of the point where docking starts.
**How to apply:** Keep the docking trigger a manual service. Recovery from the base PC goes through /route/dock_cancel and /route/dock_undo, because the base PC has no shell on the robot. Related: [[robot-network-lidar-subnet]]

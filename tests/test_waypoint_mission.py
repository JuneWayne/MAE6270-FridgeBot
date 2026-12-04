import unittest
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
from std_srvs.srv import Trigger

try:
    from fridgebot.navigation.waypoint_mission import WaypointMission
except ModuleNotFoundError as error:
    if error.name != 'nav2_msgs':
        raise
    WaypointMission = None


@unittest.skipIf(WaypointMission is None, 'Install the Jazzy Nav2 messages to test the mission')
class WaypointMissionTests(unittest.TestCase):
    def setUp(self):
        # Exercise the mission callbacks without connecting to the robot
        self.mission = object.__new__(WaypointMission)
        self.mission.get_logger = Mock()
        self.mission.nav = Mock()
        self.mission.nav.server_is_ready.return_value = True
        self.mission.send = Mock(side_effect=self.start_leg)
        self.mission.poses = []
        for x in (4.0, 5.0, 6.0, 7.0):
            pose = Pose()
            pose.position.x = x
            pose.orientation.w = 1.0
            self.mission.poses.append(pose)
        self.mission.return_index = None
        self.mission.busy = False
        self.mission.at_destination = True
        self.mission.status = 'W3 reached'

    def start_leg(self, pose, label):
        self.mission.busy = True
        self.mission.status = label
        return True

    def request_return(self):
        return self.mission.start_return(Trigger.Request(), Trigger.Response()).success

    def finish_leg(self, status):
        result = Mock()
        result.result.return_value.status = status
        self.mission.finished(result, self.mission.send.call_args.args[0])

    def test_return_visits_each_previous_waypoint_and_original_home(self):
        self.assertTrue(self.request_return())
        self.assertFalse(self.request_return())
        for _ in range(3):
            self.finish_leg(GoalStatus.STATUS_SUCCEEDED)
        goals = [call.args[0].position.x for call in self.mission.send.call_args_list]
        self.assertEqual(goals, [6.0, 5.0, 4.0])
        self.assertEqual(self.mission.status, 'Home reached')
        self.assertFalse(self.request_return())

    def test_cancelled_return_waits_for_operator_to_retry_same_waypoint(self):
        self.assertTrue(self.request_return())
        self.finish_leg(GoalStatus.STATUS_SUCCEEDED)
        self.finish_leg(GoalStatus.STATUS_CANCELED)
        self.assertEqual(self.mission.send.call_count, 2)
        self.assertTrue(self.request_return())
        self.assertEqual(self.mission.send.call_args.args[0].position.x, 5.0)

    def test_failed_outbound_goal_is_excluded(self):
        self.mission.at_destination = False
        self.mission.send(Pose(), 'Outbound W4')
        self.finish_leg(GoalStatus.STATUS_ABORTED)
        self.assertEqual(len(self.mission.poses), 4)
        self.assertFalse(self.request_return())

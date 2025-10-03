#!/usr/bin/env python

import rospy
import moveit_commander
import sys
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from std_srvs.srv import Trigger, TriggerResponse


class MoveItVisualizer:
    def __init__(self):
        moveit_commander.roscpp_initialize(sys.argv)
        rospy.init_node("unity_plan_execute_handler", anonymous=True)

        self.group_name = "arm"
        self.move_group = moveit_commander.MoveGroupCommander(self.group_name)
        self.move_group.set_planning_time(10.0)

        self.last_plan = None

        self.plan_goal_subscriber = rospy.Subscriber(
            "/unity/moveit_goal",
            PoseStamped,
            self.plan_callback,
            queue_size=1,
        )

        self.plan_status_publisher = rospy.Publisher(
            "/unity/plan_is_valid", Bool, queue_size=1
        )

        self.execute_service = rospy.Service(
            "/execute_last_plan",
            Trigger,
            self.execute_callback,
        )

        rospy.loginfo(
            f"MoveIt Plan/Execute Handler is ready for move group '{self.group_name}'."
        )

    def plan_callback(self, msg):
        """Receives a goal pose, plans a trajectory, and stores it."""
        rospy.loginfo("Received a new goal pose. Attempting to plan...")

        self.move_group.set_pose_target(msg.pose)

        (success, plan, _, _) = self.move_group.plan()

        plan_valid = Bool()
        if success:
            rospy.loginfo("A valid plan was found!")
            self.last_plan = plan
            plan_valid.data = True
        else:
            rospy.logwarn("Failed to find a valid plan for the given pose.")
            self.last_plan = None
            plan_valid.data = False

        self.plan_status_publisher.publish(plan_valid)
        self.move_group.clear_pose_targets()

    def execute_callback(self, req):
        """Executes the last stored plan if one exists."""
        response = TriggerResponse()

        if self.last_plan:
            rospy.loginfo("Executing the last valid plan...")
            success = self.move_group.execute(self.last_plan, wait=True)

            if success:
                rospy.loginfo("Execution successful.")
                response.success = True
                response.message = "Plan executed successfully."
            else:
                rospy.logerr("Execution failed.")
                response.success = False
                response.message = "Failed to execute the plan."

            self.last_plan = None
            self.plan_status_publisher.publish(Bool(data=False))

            self.move_group.stop()
        else:
            rospy.logwarn("Execute service called, but no valid plan is available.")
            response.success = False
            response.message = "No valid plan was available to execute."

        return response


if __name__ == "__main__":
    try:
        handler = MoveItVisualizer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        moveit_commander.roscpp_shutdown()

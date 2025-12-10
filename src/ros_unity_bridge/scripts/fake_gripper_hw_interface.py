#!/usr/bin/env python
"""
Fake gripper hardware interface for URSim mode.
Provides a GripperCommand action server and publishes gripper joint states
since URSim doesn't have a real gripper attached.

This publishes gripper states to BOTH /gripper_joint_states (for the remapper)
AND /joint_states (so Unity sees the gripper directly).
"""
import rospy
import actionlib
from control_msgs.msg import GripperCommandAction, GripperCommandResult, GripperCommandFeedback
from sensor_msgs.msg import JointState

class FakeGripperHWInterface:
    def __init__(self):
        rospy.init_node('fake_gripper_hw_interface')
        
        # Gripper joint name (must match URDF)
        self.gripper_joint = rospy.get_param('~gripper_joint', 'gripper_finger_joint')
        
        # Current gripper position (0 = closed, ~0.8 = open for RG2)
        self.current_position = 0.0
        self.max_position = 0.8  # Max opening for RG2 gripper
        
        # Publisher for gripper joint states - publish to both topics
        # /gripper_joint_states for the remapper to merge with arm states for MoveIt
        # /joint_states so Unity receives the gripper state directly
        self.gripper_state_pub = rospy.Publisher('/gripper_joint_states', JointState, queue_size=10)
        self.joint_state_pub = rospy.Publisher('/joint_states', JointState, queue_size=10)
        
        # Action server for GripperCommand
        self.action_server = actionlib.SimpleActionServer(
            'robot_gripper_controller/gripper_cmd',
            GripperCommandAction,
            execute_cb=self.execute_cb,
            auto_start=False
        )
        self.action_server.start()
        
        # Publish joint states at regular interval
        self.timer = rospy.Timer(rospy.Duration(0.02), self.publish_joint_states)  # 50 Hz
        
        rospy.loginfo(f"Fake gripper HW interface started for joint: {self.gripper_joint}")
        rospy.loginfo(f"Action server: robot_gripper_controller/gripper_cmd")
        rospy.loginfo(f"Publishing gripper states to /joint_states and /gripper_joint_states")
    
    def execute_cb(self, goal):
        """Handle gripper command action."""
        target_position = goal.command.position
        max_effort = goal.command.max_effort
        
        rospy.loginfo(f"Gripper command received: position={target_position:.3f}, max_effort={max_effort:.1f}")
        
        # Clamp target position
        target_position = max(0.0, min(target_position, self.max_position))
        
        # Simulate gripper movement
        rate = rospy.Rate(50)
        feedback = GripperCommandFeedback()
        
        step = 0.02 if target_position > self.current_position else -0.02
        
        while not rospy.is_shutdown():
            if self.action_server.is_preempt_requested():
                self.action_server.set_preempted()
                return
            
            # Move towards target
            if abs(self.current_position - target_position) < abs(step):
                self.current_position = target_position
            else:
                self.current_position += step
            
            # Publish feedback
            feedback.position = self.current_position
            feedback.effort = 0.0
            feedback.stalled = False
            feedback.reached_goal = abs(self.current_position - target_position) < 0.001
            self.action_server.publish_feedback(feedback)
            
            if feedback.reached_goal:
                break
            
            rate.sleep()
        
        # Send result
        result = GripperCommandResult()
        result.position = self.current_position
        result.effort = 0.0
        result.stalled = False
        result.reached_goal = True
        
        rospy.loginfo(f"Gripper reached position: {self.current_position:.3f}")
        self.action_server.set_succeeded(result)
    
    def publish_joint_states(self, event):
        """Publish current gripper joint state to both topics."""
        msg = JointState()
        msg.header.stamp = rospy.Time.now()
        msg.name = [self.gripper_joint]
        msg.position = [self.current_position]
        msg.velocity = [0.0]
        msg.effort = [0.0]
        
        # Publish to /gripper_joint_states for remapper (MoveIt)
        self.gripper_state_pub.publish(msg)
        # Publish to /joint_states for Unity
        self.joint_state_pub.publish(msg)

def main():
    try:
        interface = FakeGripperHWInterface()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()

#!/usr/bin/env python
"""
Remaps URSim joint states to match the robot's URDF joint names and
merges with gripper joint states.

URSim uses: shoulder_pan_joint, shoulder_lift_joint, elbow_joint, etc.
Robot uses: arm_shoulder_pan_joint, arm_shoulder_lift_joint, arm_elbow_joint, etc.
"""
import rospy
from sensor_msgs.msg import JointState
import threading

# Mapping from URSim joint names to robot joint names
JOINT_NAME_MAP = {
    'shoulder_pan_joint': 'arm_shoulder_pan_joint',
    'shoulder_lift_joint': 'arm_shoulder_lift_joint',
    'elbow_joint': 'arm_elbow_joint',
    'wrist_1_joint': 'arm_wrist_1_joint',
    'wrist_2_joint': 'arm_wrist_2_joint',
    'wrist_3_joint': 'arm_wrist_3_joint',
}

class JointStateRemapper:
    def __init__(self):
        rospy.init_node('joint_state_remapper')
        
        # Parameters
        self.input_topic = rospy.get_param('~input_topic', '/joint_states')
        self.gripper_topic = rospy.get_param('~gripper_topic', '/gripper_joint_states')
        self.output_topic = rospy.get_param('~output_topic', '/remapped_joint_states')
        
        # Store latest gripper state
        self.gripper_state = None
        self.gripper_lock = threading.Lock()
        
        # Publisher
        self.pub = rospy.Publisher(self.output_topic, JointState, queue_size=10)
        
        # Subscribers
        rospy.Subscriber(self.input_topic, JointState, self.arm_callback)
        rospy.Subscriber(self.gripper_topic, JointState, self.gripper_callback)
        
        rospy.loginfo(f"Joint state remapper: {self.input_topic} + {self.gripper_topic} -> {self.output_topic}")
    
    def gripper_callback(self, msg):
        """Store latest gripper joint state."""
        with self.gripper_lock:
            self.gripper_state = msg
    
    def arm_callback(self, msg):
        """Remap arm joint names and merge with gripper, then republish."""
        new_msg = JointState()
        new_msg.header.stamp = rospy.Time.now()
        new_msg.header.frame_id = msg.header.frame_id
        
        new_msg.name = []
        new_msg.position = []
        new_msg.velocity = []
        new_msg.effort = []
        
        # Remap arm joints
        for i, name in enumerate(msg.name):
            new_name = JOINT_NAME_MAP.get(name, name)
            new_msg.name.append(new_name)
            
            if msg.position:
                new_msg.position.append(msg.position[i])
            if msg.velocity:
                new_msg.velocity.append(msg.velocity[i])
            if msg.effort:
                new_msg.effort.append(msg.effort[i])
        
        # Merge gripper joints
        with self.gripper_lock:
            if self.gripper_state is not None:
                for i, name in enumerate(self.gripper_state.name):
                    if name not in new_msg.name:
                        new_msg.name.append(name)
                        if self.gripper_state.position:
                            new_msg.position.append(self.gripper_state.position[i])
                        if self.gripper_state.velocity:
                            new_msg.velocity.append(self.gripper_state.velocity[i])
                        if self.gripper_state.effort:
                            new_msg.effort.append(self.gripper_state.effort[i])
        
        self.pub.publish(new_msg)

def main():
    try:
        remapper = JointStateRemapper()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()

if __name__ == '__main__':
    main()

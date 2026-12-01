#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

# Import messages
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from control_msgs.action import GripperCommand 

# For IK Service (Cartesian control)
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import MoveItErrorCodes # <-- Import for error checking
from geometry_msgs.msg import PoseStamped
# from rcl_interfaces.msg import ParameterDescriptor # <-- REMOVED (Unused)
import tf_transformations
import time
import math
import numpy as np

# --- Controller Topics ---
ARM_CONTROLLER_TOPIC = '/arm_controller/joint_trajectory'
GRIPPER_ACTION_TOPIC = '/gripper_controller/gripper_cmd'

# --- Service Topics ---
IK_SERVICE_NAME = '/compute_ik'

# --- Robot Joint Names ---
ARM_JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']
ARM_GROUP_NAME = 'arm' 
GRIPPER_JOINT_NAMES = ['gripper_joint1', 'gripper_joint2']

# --- IK / Robot Constants ---
END_EFFECTOR_LINK_NAME = "end_effector_link"
IK_TIMEOUT_SEC = 1.0
REFERENCE_FRAME = "world" 

# --- Gripper Positions ---
GRIPPER_OPEN_POS = 0.01
GRIPPER_CLOSE_POS = -0.01

# --- Poses ---
#
# === YOUR CALCULATED VALUES ARE PASTED HERE ===
#
# A safe, neutral starting position (in joint space)
HOME_POSE_JOINTS = [0.5432944787982414, -1.1075341275878907, 0.09975746079628726, 1.3873960701514412]

# (x, y, z) Cartesian positions you found:
# HOME_POSE_CARTESIAN = [0.0800, 0.0411, 0.2133] # (We use joints for home)
PICK_APPROACH_CARTESIAN = [0.123, -0.016,  0.14]
# PICK_CARTESIAN          = [0.1983, 0.1086, 0.0176]
PICK_CARTESIAN          = [0.123, -0.016,  0.07]
# Lift straight up from the pick point (same x, y) so the object is not dragged
# sideways while still touching the table.
PICK_LIFT_CARTESIAN     = [PICK_CARTESIAN[0], PICK_CARTESIAN[1], PICK_APPROACH_CARTESIAN[2]]
MID = [0.2536, 0.0261, 0.2396]
PLACE_APPROACH_CARTESIAN= [0.195, -0.141,  0.14 ]

PLACE_CARTESIAN         = [0.195, -0.141,  0.07]
# PLACE_RETREAT_CARTESIAN = [0.0800, 0.0411, 0.2133] # (Using home as retreat)
# --- REMOVED incorrect joint-based constant ---

# We use a fixed downward orientation (roll=0, pitch=PI, yaw=0)
# This points the gripper straight down.
FIXED_ORIENTATION_RPY = [0.0, math.pi, 0.0] # <-- FIXED: Was math.pi/2


class CartesianPickPlaceNode(Node):
    """
    Runs a state machine using pre-calculated Cartesian coordinates
    and the MoveIt /compute_ik service.
    """

    def __init__(self):
        super().__init__('cartesian_pick_and_place_node')
        self.get_logger().info("Starting Cartesian Pick and Place Node...")
        
        # Add a flag to track if init was successful
        self.services_ready = False
        
        # === ROS 2 Controllers ===
        self.arm_publisher_ = self.create_publisher(
            JointTrajectory, ARM_CONTROLLER_TOPIC, 10)
        self.gripper_action_client_ = ActionClient(
            self, GripperCommand, GRIPPER_ACTION_TOPIC)

        # === ROS 2 IK Service Client ===
        self.ik_service_client_ = self.create_client(
            GetPositionIK, IK_SERVICE_NAME)

        # --- Wait for everything to be ready ---
        self.get_logger().info('Waiting for controllers and services...')
        deadline = time.time() + 15.0
        while self.arm_publisher_.get_subscription_count() == 0:
            if time.time() > deadline:
                self.get_logger().error('Arm controller not found on '
                                        f'{ARM_CONTROLLER_TOPIC}! Exiting.')
                return
            self.get_logger().warn('Waiting for arm controller subscriber...', throttle_duration_sec=2.0)
            time.sleep(0.5)
            
        if not self.gripper_action_client_.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Gripper action server not available! Exiting.')
            # Don't exit, just return and let main handle shutdown
            return
            
        if not self.ik_service_client_.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(f"IK service '{IK_SERVICE_NAME}' not available! Exiting.")
            # Don't exit, just return
            return
        
        self.get_logger().info('All controllers and services are ready!')
        self.services_ready = True # Set flag to true
        
        # --- State Machine ---
        self.phase = "home"
        
    # === ROS 2 Control Methods ===

    def send_arm_command(self, joint_angles, path_time_sec=2.0):
        trajectory_msg = JointTrajectory()
        trajectory_msg.joint_names = ARM_JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = [float(angle) for angle in joint_angles]
        move_duration = Duration()
        move_duration.sec = int(path_time_sec)
        move_duration.nanosec = int((path_time_sec % 1) * 1e9)
        point.time_from_start = move_duration
        trajectory_msg.points.append(point)
        self.arm_publisher_.publish(trajectory_msg)

    def send_gripper_command(self, gripper_position):
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = float(gripper_position)
        goal_msg.command.max_effort = 1.0
        self.gripper_action_client_.send_goal_async(goal_msg)

    # === New IK Method ===

    def get_ik(self, cartesian_pos, orientation_rpy):
        """
        Calls the /compute_ik service to get joint angles
        for a given (x, y, z) and (r, p, y) pose.
        """
        self.get_logger().info(f"Calculating IK for pose: {cartesian_pos}")
        
        ik_request = GetPositionIK.Request()
        ik_request.ik_request.group_name = ARM_GROUP_NAME
        ik_request.ik_request.ik_link_name = END_EFFECTOR_LINK_NAME
        # ik_request.ik_request.attempts = 10  # <-- REMOVED: This field doesn't exist in Humble
        ik_request.ik_request.pose_stamped.header.frame_id = REFERENCE_FRAME
        
        ik_request.ik_request.pose_stamped.pose.position.x = cartesian_pos[0]
        ik_request.ik_request.pose_stamped.pose.position.y = cartesian_pos[1]
        ik_request.ik_request.pose_stamped.pose.position.z = cartesian_pos[2]
        
        q = tf_transformations.quaternion_from_euler(
            orientation_rpy[0], orientation_rpy[1], orientation_rpy[2])
        ik_request.ik_request.pose_stamped.pose.orientation.x = q[0]
        ik_request.ik_request.pose_stamped.pose.orientation.y = q[1]
        ik_request.ik_request.pose_stamped.pose.orientation.z = q[2]
        ik_request.ik_request.pose_stamped.pose.orientation.w = q[3]

        future = self.ik_service_client_.call_async(ik_request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=IK_TIMEOUT_SEC)

        if not future.done():
            self.get_logger().error("IK service call timed out.")
            return None

        response = future.result()
        # Correct check for ROS 2 Humble
        if response.error_code.val == MoveItErrorCodes.SUCCESS:
            joint_angles = response.solution.joint_state.position
            # Filter to just the arm joints
            arm_joints = [joint_angles[i] for i, name in enumerate(response.solution.joint_state.name) if name in ARM_JOINT_NAMES]
            self.get_logger().info(f"IK Success: {arm_joints}")
            return arm_joints
        else:
            self.get_logger().error(f"IK failed with error code: {response.error_code.val}")
            return None
            
    def run_ik_step(self, phase_name, cartesian_pose):
        """Helper function to run a single IK-based move."""
        self.get_logger().info(f"[INFO] Moving to {phase_name} pose")
        joints = self.get_ik(cartesian_pose, FIXED_ORIENTATION_RPY)
        if joints:
            self.send_arm_command(joints)
            time.sleep(2.5) # Wait for move to complete
            return True
        else:
            self.get_logger().error(f"IK failed for {phase_name}. Halting.")
            return False

    # === Main Loop (State Machine) ===

    def run_sequence(self):
        """
        Runs the main state machine loop.
        """
        gripper_sleep_time = 1.5
        
        while rclpy.ok():
            
            if self.phase == "home":
                self.get_logger().info("[INFO] Moving to HOME")
                self.send_arm_command(HOME_POSE_JOINTS)
                time.sleep(2.5)
                self.phase = "open_gripper"
            
            elif self.phase == "open_gripper":
                self.get_logger().info("[INFO] Opening gripper")
                self.send_gripper_command(GRIPPER_OPEN_POS)
                time.sleep(gripper_sleep_time)
                self.phase = "pick_approach"
                
            elif self.phase == "pick_approach":
                if not self.run_ik_step("PICK_APPROACH", PICK_APPROACH_CARTESIAN):
                    self.phase = "error"; continue
                self.phase = "pick"

            elif self.phase == "pick":
                if not self.run_ik_step("PICK", PICK_CARTESIAN):
                    self.phase = "error"; continue
                self.phase = "close_gripper"

            elif self.phase == "close_gripper":
                self.get_logger().info("[INFO] Reached grasp -> closing gripper")
                self.send_gripper_command(GRIPPER_CLOSE_POS)
                time.sleep(gripper_sleep_time)
                self.phase = "lift" # <-- FIXED: Was "pick_approach"

            # --- REMOVED REDUNDANT 'pick_approach' BLOCK ---

            elif self.phase == "lift":
                if not self.run_ik_step("PICK_LIFT", PICK_LIFT_CARTESIAN):
                    self.phase = "error"; continue
                self.phase = "place_approach"
                # self.phase = "mid"
                
            # elif self.phase == "mid":   
            #     if not self.run_ik_step("MID", MID):
            #         self.phase = "error"; continue
            #     self.phase = "place_approach"

            elif self.phase == "place_approach":
                if not self.run_ik_step("PLACE_APPROACH", PLACE_APPROACH_CARTESIAN):
                    self.phase = "error"; continue
                self.phase = "place"

            elif self.phase == "place":
                if not self.run_ik_step("PLACE", PLACE_CARTESIAN):
                    self.phase = "error"; continue
                self.phase = "open_gripper_release"

            elif self.phase == "open_gripper_release":
                self.get_logger().info("[INFO] Reached place -> opening gripper")
                self.send_gripper_command(GRIPPER_OPEN_POS)
                time.sleep(gripper_sleep_time)
                # self.phase = "place_retreat"
                self.phase = "return_home"

            # elif self.phase == "place_retreat":
            #     if not self.run_ik_step("PLACE_RETREAT", PLACE_RETREAT_CARTESIAN):
            #         self.phase = "error"; continue
            #     self.phase = "return_home"

            elif self.phase == "return_home":
                self.get_logger().info("[INFO] Returning to HOME (using joint pose)")
                self.send_arm_command(HOME_POSE_JOINTS)
                time.sleep(2.5)
                self.phase = "done"

            elif self.phase == "done":
                self.get_logger().info("[INFO] Sequence complete.")
                break # Exit the while loop
                
            elif self.phase == "error":
                self.get_logger().error("Sequence halted due to an error.")
                break # Exit the while loop
            
            # Spin once to process callbacks
            rclpy.spin_once(self, timeout_sec=0.1)


def main(args=None):
    rclpy.init(args=args)
    
    node = None
    try:
        node = CartesianPickPlaceNode()
        
        # === ADDED CHECK ===
        # Check if initialization was successful before proceeding
        if not node.services_ready:
            node.get_logger().error("Node initialization failed (services not ready). Shutting down.")
        else:
            # Give node time to initialize
            time.sleep(1.0) 
            # Run the main sequence
            node.run_sequence()
            
    except KeyboardInterrupt:
        if node:
            node.get_logger().warn("--- Sequence interrupted by user (Ctrl+C) ---")
    finally:
        if node:
            node.get_logger().info("Shutting down node.")
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
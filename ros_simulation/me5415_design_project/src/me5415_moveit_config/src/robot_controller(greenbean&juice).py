#!/usr/bin/python3
import rospy
import sys
import moveit_commander
import moveit_msgs.msg
import copy
from geometry_msgs.msg import Pose, Point, Quaternion
from me5415_moveit_config.srv import *
from std_srvs.srv import SetBoolResponse
from std_msgs.msg import Float64
from gazebo_msgs.srv import SpawnModel, SpawnModelRequest
import time
import math


# =========================================================
# Food-specific policies
# =========================================================
GRASP_POLICIES = {
    "brocolli": {
        "gripper_opening": 0.05,
        "pick_descend": 0.10,
        "pick_lift": 0.12,
        "place_descend": 0.08,
        "place_lift": 0.12,
        "velocity_scale": 0.20,
        "accel_scale": 0.16,
        "safe_transfer_z": 1.00,
        "min_cartesian_fraction": 0.95,
    },
    "spaghetti": {
        "gripper_opening": 0.06,
        "pick_descend": 0.08,
        "pick_lift": 0.04,
        "place_descend": 0.12,
        "place_lift": 0.10,
        "velocity_scale": 0.06,
        "accel_scale": 0.05,
        "safe_transfer_z": 1.00,
        "min_cartesian_fraction": 0.70,
    },
    "meatball": {
        "gripper_opening": 0.03,
        "pick_descend": 0.10,
        "pick_lift": 0.12,
        "place_descend": 0.18,
        "place_lift": 0.12,
        "velocity_scale": 0.18,
        "accel_scale": 0.14,
        "safe_transfer_z": 1.00,
        "min_cartesian_fraction": 0.95,
    },
    "egg": {
        "gripper_opening": 0.06,
        "pick_descend": 0.04,
        "pick_lift": 0.10,
        "place_descend": 0.10,
        "place_lift": 0.10,
        "velocity_scale": 0.12,
        "accel_scale": 0.10,
        "safe_transfer_z": 1.00,
        "min_cartesian_fraction": 0.80,
    },
    "carrot": {
        "gripper_opening": 0.04,
        "pick_descend": 0.10,
        "pick_lift": 0.12,
        "place_descend": 0.03,
        "place_lift": 0.04,
        "velocity_scale": 0.06,
        "accel_scale": 0.04,
        "safe_transfer_z": 1.00,
        "min_cartesian_fraction": 0.80,
    },
    "sausage": {
        "gripper_opening": 0.03,
        "pick_descend": 0.14,
        "pick_lift": 0.12,
        "place_descend": 0.06,
        "place_lift": 0.06,
        "velocity_scale": 0.08,
        "accel_scale": 0.06,
        "safe_transfer_z": 1.00,
        "min_cartesian_fraction": 0.80,
    },
    "greenbean": {
        "gripper_opening": 0.04,
        "pick_descend": 0.10,
        "pick_lift": 0.12,
        "place_descend": 0.05,
        "place_lift": 0.06,
        "velocity_scale": 0.06,
        "accel_scale": 0.04,
        "safe_transfer_z": 1.00,
        "min_cartesian_fraction": 0.80,
    },
    "cookie": {
        "gripper_opening": 0.06,
        "pick_descend": 0.18,
        "pick_lift": 0.14,
        "place_descend": 0.09,
        "place_lift": 0.10,
        "velocity_scale": 0.14,
        "accel_scale": 0.12,
        "safe_transfer_z": 1.00,
        "min_cartesian_fraction": 0.80,
    },
    "juice": {
        "gripper_opening": 0.075,
        "pick_descend": 0.00,
        "pick_lift": 0.20,
        "place_descend": 0.00,
        "place_lift": 0.15,
        "velocity_scale": 0.10,
        "accel_scale": 0.08,
        "safe_transfer_z": 1.02,
        "min_cartesian_fraction": 0.95,
    },
}

DEFAULT_POLICY = {
    "gripper_opening": 0.03,
    "pick_descend": 0.10,
    "pick_lift": 0.12,
    "place_descend": 0.10,
    "place_lift": 0.10,
    "velocity_scale": 0.20,
    "accel_scale": 0.15,
    "safe_transfer_z": 1.00,
    "min_cartesian_fraction": 0.95,
}


def get_grasp_policy(food_name):
    policy = DEFAULT_POLICY.copy()
    policy.update(GRASP_POLICIES.get(food_name, {}))
    return policy


# =========================================================
# MoveIt interface
# =========================================================
class MoveGroupPythonInteface(object):
    def __init__(self):
        super(MoveGroupPythonInteface, self).__init__()

        moveit_commander.roscpp_initialize(sys.argv)
        robot = moveit_commander.RobotCommander()
        scene = moveit_commander.PlanningSceneInterface()
        move_group = moveit_commander.MoveGroupCommander("manipulator")

        display_trajectory_publisher = rospy.Publisher(
            "/move_group/display_planned_path",
            moveit_msgs.msg.DisplayTrajectory,
            queue_size=20,
        )

        planning_frame = move_group.get_planning_frame()
        eef_link = move_group.get_end_effector_link()
        group_names = robot.get_group_names()

        move_group.set_max_velocity_scaling_factor(0.20)
        move_group.set_max_acceleration_scaling_factor(0.15)

        self.robot = robot
        self.scene = scene
        self.move_group = move_group
        self.display_trajectory_publisher = display_trajectory_publisher
        self.planning_frame = planning_frame
        self.eef_link = eef_link
        self.group_names = group_names
        self.gripper_opening = 0.00
        self.last_cartesian_fraction = 0.0

        self.gripper_opening_pub = rospy.Publisher(
            "left_finger_joint_position_controller/command",
            Float64,
            queue_size=1,
        )

        self.spawn_model_service = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        rospy.Timer(rospy.Duration(0.5), self.gripper_opening_cb)
        rospy.loginfo("Initialization Completed!")

    def set_motion_scaling(self, velocity_scale=0.2, accel_scale=0.15):
        self.move_group.set_max_velocity_scaling_factor(velocity_scale)
        self.move_group.set_max_acceleration_scaling_factor(accel_scale)

    def gripper_opening_cb(self, event):
        data = Float64()
        data.data = self.gripper_opening
        self.gripper_opening_pub.publish(data)

    def go_to_saved_joint_cb(self, req):
        res = GoToSavedJointResponse()
        res.success = self.go_to_saved_joint(req.saved_joint)
        return res

    def move_with_joint_cb(self, req):
        res = MoveWithJointResponse()
        if len(req.joint_angles) != 6:
            rospy.logerr("6 joint angles are expected!")
            res.success = False
            return res
        res.success = self.move_with_joint(req.joint_angles)
        return res

    def move_with_cartesian_cb(self, req):
        res = MoveWithCartesianResponse()
        res.success = self.move_with_cartesian(req.pose_goal.pose)
        return res

    def move_in_cartesian_direction_cb(self, req):
        res = MoveInCartesianDirectionResponse()
        if req.direction not in ["x", "y", "z"]:
            rospy.logerr("Only x, y and z direction is allowed!")
            res.success = False
            return res
        if req.distance == 0.0:
            rospy.logerr("distance can't be zero")
            res.success = False
            return res
        res.success = self.move_cartesian_direction(req.direction, req.distance)
        return res

    def get_robot_states_cb(self, req):
        print("====== joint states ======")
        print(self.robot.get_current_state())
        print("====== cartesian states ======")
        print(self.move_group.get_current_pose())
        res = GetRobotStatesResponse()
        res.joint_angles = list(self.robot.get_current_state().joint_state.position)
        res.pose = self.move_group.get_current_pose().pose
        res.success = True
        return res

    def gripper_activation_cb(self, req):
        res = SetBoolResponse()
        if req.data:
            self.open_gripper()
        else:
            self.close_gripper()
        res.success = True
        return res

    def open_gripper(self, opening=0.03):
        self.gripper_opening = opening
        time.sleep(1.0)
        return True

    def close_gripper(self, opening=0.00):
        self.gripper_opening = opening
        time.sleep(1.0)
        return True

    def go_to_saved_joint(self, saved_joint):
        self.move_group.set_named_target(saved_joint)
        result = self.move_group.go(wait=True)
        self.move_group.stop()
        if not result:
            rospy.logwarn(f"go_to_saved_joint failed: {saved_joint}")
        return result

    def move_with_joint(self, joint_goal):
        result = self.move_group.go(joint_goal, wait=True)
        self.move_group.stop()
        return result

    def rotate_specific_joint(self, joint, magnitude):
        joint_goal = self.move_group.get_current_joint_values()
        joint_goal[joint] += magnitude
        result = self.move_group.go(joint_goal, wait=True)
        self.move_group.stop()
        if not result:
            rospy.logwarn(f"rotate_specific_joint failed: joint={joint}, magnitude={magnitude}")
        return result

    def generate_waypoints_with_step(
        self,
        start_pose,
        end_pose,
        use_curr_quaternion=False,
        distance_per_step=0.03,
    ):
        step_size = int(
            max(
                1,
                max(
                    [
                        math.ceil(abs(end_pose.position.x - start_pose.position.x) / distance_per_step),
                        math.ceil(abs(end_pose.position.y - start_pose.position.y) / distance_per_step),
                        math.ceil(abs(end_pose.position.z - start_pose.position.z) / distance_per_step),
                    ]
                ),
            )
        )

        waypoints = []
        incremental = Point(
            (end_pose.position.x - start_pose.position.x) / step_size,
            (end_pose.position.y - start_pose.position.y) / step_size,
            (end_pose.position.z - start_pose.position.z) / step_size,
        )

        print(end_pose)
        for i in range(1, step_size + 1):
            temp_waypoint = Pose()
            temp_waypoint.position.x = start_pose.position.x + i * incremental.x
            temp_waypoint.position.y = start_pose.position.y + i * incremental.y
            temp_waypoint.position.z = start_pose.position.z + i * incremental.z

            if use_curr_quaternion:
                temp_waypoint.orientation.x = start_pose.orientation.x
                temp_waypoint.orientation.y = start_pose.orientation.y
                temp_waypoint.orientation.z = start_pose.orientation.z
                temp_waypoint.orientation.w = start_pose.orientation.w
            else:
                temp_waypoint.orientation.x = end_pose.orientation.x
                temp_waypoint.orientation.y = end_pose.orientation.y
                temp_waypoint.orientation.z = end_pose.orientation.z
                temp_waypoint.orientation.w = end_pose.orientation.w

            waypoints.append(temp_waypoint)

        return waypoints

    def move_with_cartesian_no_iteration(self, pose_goal):
        self.move_group.clear_pose_targets()
        print(pose_goal)
        self.move_group.set_pose_target(pose_goal)
        result = self.move_group.go(wait=True)
        self.move_group.stop()
        self.move_group.clear_pose_targets()
        if not result:
            rospy.logwarn("move_with_cartesian_no_iteration failed")
        return result

    def move_with_cartesian(self, pose_goal_list, min_fraction=0.95):
        use_curr_quaternion = False
        if len(pose_goal_list) == 3:
            use_curr_quaternion = True

        pose_goal = self.list_to_pose(pose_goal_list)
        print(self.move_group.get_current_pose().pose)

        pose_list = self.generate_waypoints_with_step(
            start_pose=self.move_group.get_current_pose().pose,
            end_pose=pose_goal,
            use_curr_quaternion=use_curr_quaternion,
        )

        for x in pose_list:
            print(x.position.x, x.position.y, x.position.z)

        (path, frac) = self.move_group.compute_cartesian_path(pose_list, 0.01, True)
        self.last_cartesian_fraction = frac
        print(f"frac: {frac}")

        if frac < min_fraction:
            rospy.logwarn(f"Cartesian path fraction too low: {frac:.3f} < {min_fraction:.3f}")
            return False

        result = self.move_group.execute(path, wait=True)
        self.move_group.stop()
        if not result:
            rospy.logwarn("move_with_cartesian execution failed")
        return result

    def move_cartesian_direction(self, axis, distance, min_fraction=0.95):
        waypoints = []
        curr_pose = copy.deepcopy(self.move_group.get_current_pose().pose)

        if axis == "x":
            curr_pose.position.x += distance
        elif axis == "y":
            curr_pose.position.y += distance
        elif axis == "z":
            curr_pose.position.z += distance
        else:
            rospy.logerr(f"Unsupported axis: {axis}")
            return False

        waypoints.append(curr_pose)
        (plan, fraction) = self.move_group.compute_cartesian_path(waypoints, 0.01, True)
        self.last_cartesian_fraction = fraction
        print(f"directional frac: {fraction}")

        if fraction < min_fraction:
            rospy.logwarn(f"Directional cartesian fraction too low: {fraction:.3f} < {min_fraction:.3f}")
            return False

        result = self.move_group.execute(plan, wait=True)
        self.move_group.stop()
        if not result:
            rospy.logwarn(f"move_cartesian_direction failed on axis {axis}")
        return result

    def get_status(self):
        print("====== joint states ======")
        print(self.robot.get_current_state())
        print("====== cartesian states ======")
        print(self.move_group.get_current_pose())

    def list_to_pose(self, data):
        temp = Pose()
        temp.position.x = data[0]
        temp.position.y = data[1]
        temp.position.z = data[2]
        if len(data) != 7:
            temp.orientation = self.move_group.get_current_pose().pose.orientation
        else:
            temp.orientation.x = data[3]
            temp.orientation.y = data[4]
            temp.orientation.z = data[5]
            temp.orientation.w = data[6]
        return temp


# =========================================================
# Helper functions
# =========================================================
def wait_to_settle(sec=1.0):
    time.sleep(sec)


def is_bowl_food(food_name):
    return food_name in ["spaghetti", "meatball"]


def is_plate_food(food_name):
    return food_name in ["egg", "carrot", "sausage"]


def get_pre_place_target(food_name, placing_coor):
    target = list(placing_coor)

    if is_bowl_food(food_name):
        target[2] += 0.18
    elif is_plate_food(food_name):
        target[2] += 0.10
    else:
        target[2] += 0.08

    return target


def get_food_approach_target(food_name, food_coor):
    target = list(food_coor)

    if food_name == "sausage":
        target[2] += 0.06
    elif food_name == "carrot":
        target[2] += 0.02
    elif food_name == "egg":
        target[2] += 0.02
    elif food_name == "cookie":
        target[2] += 0.04

    return target


def get_cookie_mid_approach(food_coor):
    target = list(food_coor)
    #target[0] -= 0.01
    target[1] += 0.06
    target[2] += 0.12
    return target


def get_carrot_mid_pre_place(pre_place_coor):
    mid_target = list(pre_place_coor)
    mid_target[2] += 0.08
    return mid_target


def get_carrot_near_pre_place(pre_place_coor):
    near_target = list(pre_place_coor)
    near_target[2] += 0.04
    return near_target


def get_sausage_mid_pre_place(pre_place_coor):
    mid_target = list(pre_place_coor)
    mid_target[2] += 0.10
    return mid_target


def get_sausage_near_pre_place(pre_place_coor):
    near_target = list(pre_place_coor)
    near_target[2] += 0.04
    return near_target


def get_greenbean_mid_pre_place(pre_place_coor):
    mid_target = list(pre_place_coor)
    mid_target[2] += 0.08
    return mid_target


def get_greenbean_near_pre_place(pre_place_coor):
    near_target = list(pre_place_coor)
    near_target[2] += 0.02
    return near_target
    
def get_cookie_near_approach(food_coor):
    target = list(food_coor)
    target[2] += 0.08
    return target
    
def get_cookie_final_approach(food_coor):
    target = list(food_coor)
    target[0] -= 0.03   
    target[2] += 0.04
    return target
    
def get_cookie_grasp_target(food_coor):
    target = list(food_coor)
    target[0] -= 0.03   
    target[1] += 0.00   
    target[2] += 0.00
    return target

def get_juice_putback_mid():
    
    return [0.30, -0.62, 0.88]

def move_to_safe_transfer_pose(policy, food_name=None):
    current_pose = ROBOT.move_group.get_current_pose().pose
    safe_pose = Pose()
    safe_pose.position.x = current_pose.position.x
    safe_pose.position.y = current_pose.position.y
    safe_pose.position.z = policy["safe_transfer_z"]
    safe_pose.orientation = copy.deepcopy(current_pose.orientation)

    print("safe transfer pose:", [safe_pose.position.x, safe_pose.position.y, safe_pose.position.z])

    if food_name == "spaghetti":
        return ROBOT.move_with_cartesian_no_iteration(safe_pose)

    min_frac = policy["min_cartesian_fraction"]
    return ROBOT.move_with_cartesian(
        [safe_pose.position.x, safe_pose.position.y, safe_pose.position.z],
        min_fraction=min_frac,
    )


def move_to_bowl_pre_place(pre_place_coor):
    bowl_target = list(pre_place_coor)
    bowl_target[2] += 0.02
    pose_goal = ROBOT.list_to_pose(bowl_target)
    return ROBOT.move_with_cartesian_no_iteration(pose_goal)


def move_to_pose_with_fixed_orientation(reference_pose, dz=0.0):
    target_pose = Pose()
    target_pose.position.x = reference_pose.position.x
    target_pose.position.y = reference_pose.position.y
    target_pose.position.z = reference_pose.position.z + dz
    target_pose.orientation = copy.deepcopy(reference_pose.orientation)

    print("fixed-orientation target pose:")
    print(target_pose)

    return ROBOT.move_with_cartesian_no_iteration(target_pose)


def carrot_place_down(reference_pose, total_descend):
    first_step = total_descend / 2.0
    second_step = total_descend

    print("carrot place down - step 1")
    if not move_to_pose_with_fixed_orientation(reference_pose, dz=-first_step):
        return False
    wait_to_settle(0.4)

    print("carrot place down - step 2")
    if not move_to_pose_with_fixed_orientation(reference_pose, dz=-second_step):
        return False
    wait_to_settle(0.4)

    return True


def spaghetti_gather_shift(dx=0.0, dy=0.01, dz=0.0):
    curr_pose = copy.deepcopy(ROBOT.move_group.get_current_pose().pose)

    target_pose = Pose()
    target_pose.position.x = curr_pose.position.x + dx
    target_pose.position.y = curr_pose.position.y + dy
    target_pose.position.z = curr_pose.position.z + dz
    target_pose.orientation = copy.deepcopy(curr_pose.orientation)

    print("spaghetti gather target:")
    print(target_pose)

    ROBOT.move_group.set_planning_time(3.0)
    result = ROBOT.move_with_cartesian_no_iteration(target_pose)
    ROBOT.move_group.set_planning_time(1.0)

    return result


def try_place_once(food_name, policy, placing_coor, pre_place_coor, descend_override=None):
    min_frac = policy["min_cartesian_fraction"]
    gripper_opening = policy["gripper_opening"]
    place_descend = policy["place_descend"] if descend_override is None else descend_override

    print("pre-place target:", pre_place_coor)

    success = False
    pre_place_pose = None

    if is_bowl_food(food_name):
        success = move_to_bowl_pre_place(pre_place_coor)
        pre_place_pose = ROBOT.list_to_pose(pre_place_coor)

    elif food_name == "carrot":
        mid_pre_place = get_carrot_mid_pre_place(pre_place_coor)
        near_pre_place = get_carrot_near_pre_place(pre_place_coor)

        mid_pose = ROBOT.list_to_pose(mid_pre_place)
        near_pose = ROBOT.list_to_pose(near_pre_place)
        pre_place_pose = ROBOT.list_to_pose(pre_place_coor)

        print("carrot mid pre-place target:", mid_pre_place)
        success = ROBOT.move_with_cartesian_no_iteration(mid_pose)
        if not success:
            return False
        wait_to_settle(0.6)

        print("carrot near pre-place target:", near_pre_place)
        success = ROBOT.move_with_cartesian_no_iteration(near_pose)
        if not success:
            return False
        wait_to_settle(0.6)

        print("carrot final pre-place target:", pre_place_coor)
        success = ROBOT.move_with_cartesian_no_iteration(pre_place_pose)

    elif food_name == "sausage":
        mid_pre_place = get_sausage_mid_pre_place(pre_place_coor)
        near_pre_place = get_sausage_near_pre_place(pre_place_coor)

        mid_pose = ROBOT.list_to_pose(mid_pre_place)
        near_pose = ROBOT.list_to_pose(near_pre_place)
        pre_place_pose = ROBOT.list_to_pose(pre_place_coor)

        print("sausage mid pre-place target:", mid_pre_place)
        success = ROBOT.move_with_cartesian_no_iteration(mid_pose)
        if not success:
            return False
        wait_to_settle(0.6)

        print("sausage near pre-place target:", near_pre_place)
        success = ROBOT.move_with_cartesian_no_iteration(near_pose)
        if not success:
            return False
        wait_to_settle(0.6)

        print("sausage final pre-place target:", pre_place_coor)
        success = ROBOT.move_with_cartesian_no_iteration(pre_place_pose)

    elif food_name == "greenbean":
        mid_pre_place = get_greenbean_mid_pre_place(pre_place_coor)
        near_pre_place = get_greenbean_near_pre_place(pre_place_coor)

        mid_pose = ROBOT.list_to_pose(mid_pre_place)
        near_pose = ROBOT.list_to_pose(near_pre_place)
        pre_place_pose = ROBOT.list_to_pose(pre_place_coor)

        print("greenbean mid pre-place target:", mid_pre_place)
        success = ROBOT.move_with_cartesian_no_iteration(mid_pose)
        if not success:
            return False
        wait_to_settle(0.6)

        print("greenbean near pre-place target:", near_pre_place)
        success = ROBOT.move_with_cartesian_no_iteration(near_pose)
        if not success:
            return False
        wait_to_settle(0.6)

        print("greenbean final pre-place target:", pre_place_coor)
        success = ROBOT.move_with_cartesian_no_iteration(pre_place_pose)

    else:
        success = ROBOT.move_with_cartesian(pre_place_coor, min_fraction=min_frac)
        pre_place_pose = ROBOT.list_to_pose(pre_place_coor)

    if not success:
        return False

    wait_to_settle(0.8)

    print("going down")
    if food_name == "carrot":
        if not carrot_place_down(pre_place_pose, place_descend):
            return False
    else:
        if not ROBOT.move_cartesian_direction("z", -place_descend, min_fraction=min_frac):
            return False

    wait_to_settle(0.5)

    if food_name == "greenbean":
        wait_to_settle(1.0)
    else:
        wait_to_settle(0.5)

    print("opening gripper")
    ROBOT.open_gripper(gripper_opening)
    wait_to_settle(0.8)

    print("going up")
    if food_name == "carrot":
        current_pose = copy.deepcopy(ROBOT.move_group.get_current_pose().pose)
        if not move_to_pose_with_fixed_orientation(current_pose, dz=policy["place_lift"]):
            return False
    else:
        if not ROBOT.move_cartesian_direction("z", policy["place_lift"], min_fraction=min_frac):
            return False

    wait_to_settle(0.8)

    print("closing gripper")
    ROBOT.close_gripper()
    return True


def normal_tray_transfer(food_name, food_coor, placing_coor, max_place_retry=2):
    policy = get_grasp_policy(food_name)
    min_frac = policy["min_cartesian_fraction"]
    gripper_opening = policy["gripper_opening"]

    print("Current food:", food_name)
    print("Using policy:", policy)

    ROBOT.set_motion_scaling(
        velocity_scale=policy["velocity_scale"],
        accel_scale=policy["accel_scale"],
    )

    print("source table homing")
    if not ROBOT.go_to_saved_joint("source_home"):
        return False
    wait_to_settle(1.0)

    print("moving to food")
    
    if food_name == "cookie":
        mid_approach = get_cookie_mid_approach(food_coor)      # z + 0.12
        #near_approach = get_cookie_near_approach(food_coor)    # z + 0.08
        #food_approach = get_food_approach_target(food_name, food_coor)  # z + 0.04
        #final_approach = get_cookie_final_approach(food_coor)
        cookie_grasp = get_cookie_grasp_target(food_coor)

        print("cookie mid approach:", mid_approach)
        if not ROBOT.move_with_cartesian(mid_approach, min_fraction=0.70):
            return False
        wait_to_settle(0.6)

        #print("cookie near approach:", near_approach)
        #if not ROBOT.move_with_cartesian(near_approach, min_fraction=0.60):
            #return False
        #wait_to_settle(0.5)

        #print("cookie final approach:", final_approach)
        #if not ROBOT.move_with_cartesian_no_iteration(ROBOT.list_to_pose(final_approach)):
            #return False
            
        #print("cookie local x adjust")
        #if not ROBOT.move_cartesian_direction("x", 0.02, min_fraction=0.50):
            #return False
        #wait_to_settle(0.5)
        #print("cookie rotate wrist 90 deg")
        if not ROBOT.rotate_specific_joint(5, 1.57):
            return False
        wait_to_settle(0.5)
        

        #print("cookie local z descend to approach")
        #if not ROBOT.move_cartesian_direction("z", -0.08, min_fraction=0.50):
            #return False
        #wait_to_settle(0.5)
        print("cookie grasp approach:", cookie_grasp)
        if not ROBOT.move_with_cartesian(cookie_grasp, min_fraction=0.50):
            return False
        
    else:
        food_approach = get_food_approach_target(food_name, food_coor)
        if not ROBOT.move_with_cartesian_no_iteration(ROBOT.list_to_pose(food_approach)):
            return False

    wait_to_settle(0.6)

    print("opening gripper")
    if food_name == "cookie":
        ROBOT.open_gripper(0.02)
    else:
        ROBOT.open_gripper(gripper_opening)

    print("going down")
    #if not ROBOT.move_cartesian_direction("z", -policy["pick_descend"], min_fraction=min_frac):
        #return False
    #wait_to_settle(0.8)
    print("going down")
    if food_name == "cookie":
        if not ROBOT.move_cartesian_direction("z", -0.085, min_fraction=0.30):
            return False
    else:
        if not ROBOT.move_cartesian_direction("z", -policy["pick_descend"], min_fraction=min_frac):
            return False
    wait_to_settle(0.8)

    print("closing gripper")
    ROBOT.close_gripper()

    if food_name == "spaghetti":
        wait_to_settle(1.5)
    elif food_name == "egg":
        wait_to_settle(1.5)
    elif food_name == "sausage":
        wait_to_settle(1.2)
    elif food_name == "greenbean":
        wait_to_settle(1.2)
    else:
        wait_to_settle(0.8)

    print("going up")
    if food_name == "cookie":
        if not ROBOT.move_cartesian_direction("z", 0.08, min_fraction=0.80):
            return False
    else:
        if not ROBOT.move_cartesian_direction("z", policy["pick_lift"], min_fraction=min_frac):
            return False
    #if not ROBOT.move_cartesian_direction("z", policy["pick_lift"], min_fraction=min_frac):
        #return False
    wait_to_settle(0.8)

    if food_name == "cookie":
        print("cookie extra lift before homing")
        if not ROBOT.move_cartesian_direction("z", 0.06, min_fraction=0.50):
            return False
        wait_to_settle(0.8)
        

    if food_name == "spaghetti":
        wait_to_settle(1.0)
    elif food_name == "greenbean":
        wait_to_settle(1.0)
    else:
        wait_to_settle(0.8)

    wait_to_settle(1.0)

    # ==============================
    # greenbean-specific transfer fix
    # ==============================
    if food_name == "greenbean":
        print("greenbean gentle lift before homing")
        if not ROBOT.move_cartesian_direction("z", 0.06, min_fraction=0.50):
            return False
        wait_to_settle(0.8)

        print("source table homing")
        if not ROBOT.go_to_saved_joint("source_home"):
            return False
        wait_to_settle(1.2)
    else:
        print("source table homing")
        if not ROBOT.go_to_saved_joint("source_home"):
            return False
        wait_to_settle(1.2)

    print("moving to safe transfer pose")
    if not move_to_safe_transfer_pose(policy, food_name=food_name):
        return False
    wait_to_settle(1.2)

    pre_place_coor = get_pre_place_target(food_name, placing_coor)

    for retry_idx in range(max_place_retry + 1):
        print(f"placing attempt {retry_idx + 1} for {food_name}")

        if retry_idx > 0:
            print("reset to assemble_home before retry")
            if not ROBOT.go_to_saved_joint("assemble_home"):
                rospy.logerr(f"Failed to reset to assemble_home before retry for {food_name}")
                return False
            wait_to_settle(1.0)

        descend_override = None
        if retry_idx >= 1:
            if food_name == "carrot":
                descend_override = max(0.02, policy["place_descend"] - 0.01 * retry_idx)
            elif food_name == "sausage":
                descend_override = max(0.04, policy["place_descend"] - 0.01 * retry_idx)
            elif food_name == "greenbean":
                descend_override = max(0.04, policy["place_descend"] - 0.01 * retry_idx)
            else:
                descend_override = max(0.05, policy["place_descend"] - 0.02 * retry_idx)
            print(f"retry with shallower place_descend = {descend_override:.3f}")

        success = try_place_once(
            food_name=food_name,
            policy=policy,
            placing_coor=placing_coor,
            pre_place_coor=pre_place_coor,
            descend_override=descend_override,
        )

        if success:
            print("assemble table homing")
            if not ROBOT.go_to_saved_joint("assemble_home"):
                rospy.logerr(f"Placement succeeded but failed to return to assemble_home for {food_name}")
                return False
            wait_to_settle(1.0)
            print("all done!")
            return True

        rospy.logwarn(f"placement attempt {retry_idx + 1} failed for {food_name}")

    return False


def retry_fail_placement(placing_coor, gripper_opening=0.03):
    if ROBOT.go_to_saved_joint("assemble_home"):
        print("moving to plate")
        if ROBOT.move_with_cartesian(placing_coor, min_fraction=0.80):
            print("going down")
            if ROBOT.move_cartesian_direction("z", -0.1, min_fraction=0.80):
                print("opening gripper")
                ROBOT.open_gripper(gripper_opening)
                print("going up")
                if ROBOT.move_cartesian_direction("z", 0.1, min_fraction=0.80):
                    print("closing gripper")
                    ROBOT.close_gripper()
                    print("assemble table homing")
                    if ROBOT.go_to_saved_joint("assemble_home"):
                        print("all done!")
                        return True
    return False


def transfer_juice():
    policy = get_grasp_policy("juice")
    min_frac = policy["min_cartesian_fraction"]

    ROBOT.set_motion_scaling(
        velocity_scale=policy["velocity_scale"],
        accel_scale=policy["accel_scale"],
    )

    if ROBOT.go_to_saved_joint("source_home"):
        wait_to_settle(1.0)

        if ROBOT.go_to_saved_joint("source_juice_home"):
            wait_to_settle(1.0)

            if ROBOT.move_with_cartesian(ITEM_POSES["juice"], min_fraction=min_frac):
                ROBOT.open_gripper(opening=policy["gripper_opening"])

                if ROBOT.move_cartesian_direction("x", 0.1, min_fraction=min_frac):
                    ROBOT.close_gripper()
                    wait_to_settle(1.0)

                    if ROBOT.move_cartesian_direction("z", 0.2, min_fraction=min_frac):
                        wait_to_settle(1.0)

                        if ROBOT.go_to_saved_joint("assemble_juice_a_home"):
                            wait_to_settle(1.0)

                            if ROBOT.move_with_cartesian(ITEM_POSES["cup_A"], min_fraction=min_frac):
                                if ROBOT.rotate_specific_joint(5, 1.57):
                                    time.sleep(1.0)
                                    if ROBOT.rotate_specific_joint(5, -1.57):
                                        if ROBOT.go_to_saved_joint("source_juice_home"):
                                            wait_to_settle(1.0)

                                            mid_putback = get_juice_putback_mid()
                                            print("moving to juice putback mid")
                                            if not ROBOT.move_with_cartesian(mid_putback, min_fraction=0.80):
                                                return False
                                            wait_to_settle(0.8)

                                            print("moving to juice putback")
                                            putback_pose = ROBOT.list_to_pose(ITEM_POSES["juice_putback"])
                                            if not ROBOT.move_with_cartesian_no_iteration(putback_pose):
                                                rospy.logwarn("juice putback cartesian fallback failed")
                                                return False
                                            wait_to_settle(0.8)

                                            print("push juice into place")
                                            if not ROBOT.move_cartesian_direction("x", 0.10, min_fraction=0.70):
                                                return False
                                            wait_to_settle(0.6)

                                            print("release juice")
                                            ROBOT.open_gripper(opening=policy["gripper_opening"])
                                            wait_to_settle(0.8)

                                            print("retreat from juice")
                                            if not ROBOT.move_cartesian_direction("x", -0.10, min_fraction=0.70):
                                                return False
                                            wait_to_settle(0.6)

                                            if ROBOT.go_to_saved_joint("source_home"):
                                                return True
    return False


def spawn_model(unique_name, sdf_path, spawn_pose):
    with open(sdf_path, "r") as sdf_file:
        sdf_content = sdf_file.read()

    service_data = SpawnModelRequest()
    service_data.model_name = unique_name
    service_data.model_xml = sdf_content
    service_data.robot_namespace = ""
    service_data.initial_pose = spawn_pose
    service_data.reference_frame = "world"

    result = ROBOT.spawn_model_service.call(service_data)
    if result.success:
        print("successfully spawned model!")
        return True
    return False


def debug():
    ROBOT.close_gripper()
    if ROBOT.go_to_saved_joint("source_juice_home"):
        if ROBOT.move_with_cartesian(ITEM_POSES["juice_putback"], min_fraction=0.80):
            if ROBOT.move_cartesian_direction("x", 0.1, min_fraction=0.80):
                ROBOT.open_gripper()
                if ROBOT.move_cartesian_direction("x", -0.1, min_fraction=0.80):
                    if ROBOT.go_to_saved_joint("source_home"):
                        pass


def transfer_food_flow():
    task_list = [
        #("brocolli", ITEM_POSES["brocolli"], ITEM_POSES["container_3A"]),
        #("spaghetti", ITEM_POSES["spaghetti"], ITEM_POSES["bowl_A"]),
        #("meatball", ITEM_POSES["meatball"], ITEM_POSES["bowl_A"]),
        #("egg", ITEM_POSES["egg"], ITEM_POSES["plate_A"]),
        #("carrot", ITEM_POSES["carrot"], ITEM_POSES["plate_A"]),
        #("sausage", ITEM_POSES["sausage"], ITEM_POSES["plate_A"]),
        ("greenbean", ITEM_POSES["greenbean"], ITEM_POSES["container_2A"]),
        #("cookie", ITEM_POSES["cookie"], ITEM_POSES["container_1A"]),
    ]

    for food_name, food_coor, placing_coor in task_list:
        success = normal_tray_transfer(food_name, food_coor, placing_coor)
        if not success:
            rospy.logerr(f"Transfer failed for {food_name}, stopping flow.")
            return False

    success = transfer_juice()
    if not success:
        rospy.logerr("Transfer failed for juice.")
        return False

    rospy.loginfo("All transfers finished successfully.")
    return True


def spawn_all_food_at_assemble():
    food = ["broccoli", "noodles", "meatball", "egg", "slice", "sausage", "greenbean", "cookie"]
    position_dict = {
        "broccoli": ITEM_POSES["container_3A"],
        "noodles": ITEM_POSES["bowl_A"],
        "meatball": ITEM_POSES["bowl_A"],
        "egg": ITEM_POSES["plate_A"],
        "slice": ITEM_POSES["plate_A"],
        "sausage": ITEM_POSES["plate_A"],
        "greenbean": ITEM_POSES["container_2A"],
        "cookie": ITEM_POSES["container_1A"],
    }
    for x in food:
        spawn_pose = Pose(
            Point(x=position_dict[x][0], y=position_dict[x][1], z=position_dict[x][2]),
            Quaternion(x=0, y=0, z=0.707, w=0.707),
        )
        spawn_model(f"{x}_cheat", f"/home/sesto/.gazebo/models/{x}/model.sdf", spawn_pose)
        time.sleep(1)


if __name__ == "__main__":
    rospy.init_node("robot_controller")
    ITEM_POSES = rospy.get_param("~poses", None)
    print(ITEM_POSES)

    ROBOT = MoveGroupPythonInteface()
    transfer_food_flow()

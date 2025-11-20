#include "unity_targets_listener.hpp"

#include "joint_debug.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit/planning_scene_interface/planning_scene_interface.h"
#include "moveit/utils/moveit_error_code.h"
#include "moveit_msgs/CollisionObject.h"
#include "ros/console.h"
#include "ros/duration.h"
#include "ros_unity_messages/UnityObject.h"

#include <vector>
#include <string>

// ---

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using PlanningSceneInterface = moveit::planning_interface::PlanningSceneInterface;
using UnityRequest = ros_unity_messages::UnityRequest;
using UnityObject = ros_unity_messages::UnityObject;

// ---

static const std::string   PLANNING_FRAME = "arm_base_link";
static const std::string   ARM_PLANNING_GROUP = "robot_arm";
static const std::string   GRIPPER_PLANNING_GROUP = "robot_gripper";
static const ros::Duration SLEEP_TIMER = ros::Duration(1.0); // Reduced sleep slightly for efficiency

// ---

/**
 * Retry MoveIt planning with increasing planning time (ideal for STOMP)
 * Returns true if the plan was executed successfully.
 */
static bool execute_with_retry(
    MoveGroupInterface& move_group,
    double initial_time,
    double increment,
    int max_attempts = 5
) {
    double current_time = initial_time;

    for (int i = 1; i <= max_attempts; ++i) {
        move_group.setPlanningTime(current_time);

        ROS_WARN("STOMP attempt %d/%d | planning time = %.2f sec",
                 i, max_attempts, current_time);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        moveit::planning_interface::MoveItErrorCode result = move_group.plan(plan);

        if (result == moveit::planning_interface::MoveItErrorCode::SUCCESS) {
            ROS_INFO("STOMP succeeded on attempt %d", i);
            moveit::planning_interface::MoveItErrorCode exec_result = move_group.execute(plan);
            if (exec_result == moveit::planning_interface::MoveItErrorCode::SUCCESS) {
                return true;
            } else {
                ROS_WARN("Execution failed after successful plan on attempt %d", i);
                // Even though planning succeeded, execution failed — try again with more time
            }
        } else {
            ROS_WARN("Planning failed on attempt %d (planning_time=%.2f)", i, current_time);
        }

        current_time += increment;  // Increase time for next failure
    }

    ROS_ERROR("STOMP failed after %d attempts", max_attempts);
    return false;
}

// Convenience overload using defaults (kept for backward compatibility)
static bool execute_with_retry(MoveGroupInterface& move_group) {
    return execute_with_retry(move_group, 3.0, 2.0, 5);
}

// ---

static void update_planning_scene(
    const std::vector<UnityObject>& unity_objects,
    PlanningSceneInterface&         planning_scene_interface
) {
    std::vector<moveit_msgs::CollisionObject> scene_objects_list;

    for (const UnityObject object : unity_objects) {
        moveit_msgs::CollisionObject scene_object;
        scene_object.id = object.id.data;
        scene_object.header.frame_id = PLANNING_FRAME;
        scene_object.operation = scene_object.ADD;

        shape_msgs::SolidPrimitive primitive;
        primitive.type = primitive.BOX;
        primitive.dimensions.resize(3);

        // Unity -> ROS Coordinate Conversion
        primitive.dimensions[primitive.BOX_X] = object.scale.x;
        primitive.dimensions[primitive.BOX_Y] = -object.scale.y; // Inverted Y
        primitive.dimensions[primitive.BOX_Z] = object.scale.z;
        scene_object.primitives.push_back(primitive);

        geometry_msgs::Pose primitive_pose;
        primitive_pose.orientation = object.orientation;
        primitive_pose.position = object.position;
        scene_object.primitive_poses.push_back(primitive_pose);

        scene_objects_list.push_back(scene_object);
    }

    planning_scene_interface.applyCollisionObjects(scene_objects_list);
}

static moveit_msgs::CollisionObject generate_cube(const geometry_msgs::Pose& location) {
    moveit_msgs::CollisionObject scene_object;
    scene_object.id = "CUBE";
    scene_object.header.frame_id = PLANNING_FRAME;
    scene_object.operation = scene_object.ADD;

    shape_msgs::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions.resize(3, 0.05); // 5cm cube
    scene_object.primitives.push_back(primitive);

    geometry_msgs::Pose primitive_pose = location;
    // Offset Z to place cube center correctly relative to pick point
    primitive_pose.position.z = primitive_pose.position.z - 0.195;
    scene_object.primitive_poses.push_back(primitive_pose);

    return scene_object;
}

void unity_targets_subs_handler(const UnityRequest::ConstPtr& message) {
    ROS_INFO("Received planning request from Unity.");

    MoveGroupInterface     arm_move_group_interface(ARM_PLANNING_GROUP);
    MoveGroupInterface     gripper_move_group_interface(GRIPPER_PLANNING_GROUP);
    PlanningSceneInterface planning_scene_interface;
    const moveit_msgs::CollisionObject the_cube =
        generate_cube(message->pick_pose);

    // Ensure PlanningScene knows about the cube before planning/attaching
    for (int i = 0; i < 20; ++i) {
        if (!planning_scene_interface.getObjects({"CUBE"}).empty()) break;
        ros::Duration(0.1).sleep();
    }

    // Move to fixed start and open gripper
    ROS_INFO("Moving to arm_start and opening gripper");
    arm_move_group_interface.setNamedTarget("start_state");
    // Phase: Start -> easy motion
    if (!execute_with_retry(arm_move_group_interface, 3.0, 2.0, 5)) {
        ROS_ERROR("Failed to move to arm_start pose, exiting");
        return;
    }
    SLEEP_TIMER.sleep();
    gripper_move_group_interface.setNamedTarget("gripper_open");
    gripper_move_group_interface.move();
    SLEEP_TIMER.sleep();

    // Allow replanning if scene change, would come in useful in dynamic object
    // scenario?
    arm_move_group_interface.allowReplanning(true);
    // Allow replan attempt in case the planner simply didnt find a path, there
    // are time when it does that
    arm_move_group_interface.setNumPlanningAttempts(5);

    // Same config for gripper
    gripper_move_group_interface.setNumPlanningAttempts(5);


    // Build the planning scene
    update_planning_scene(message->static_objects, planning_scene_interface);
    ROS_INFO("Planning Scene updated with static objects.");

    // ---
    // Phase-specific recommended defaults (from Option 1):
    // Pre-grasp: initial 4, increment 3
    // Pick: initial 5, increment 3
    // Pickup: initial 4, increment 2
    // Pre-place: initial 4, increment 3
    // Place: initial 5, increment 4
    // Lift-up: initial 4, increment 2
    // Return home: initial 3, increment 2
    // ---

    // Pre-Grasp pose
    ROS_INFO("Planning and executing pre-grasp pose");
    arm_move_group_interface.setPoseTarget(message->pick_pose, "arm_tcp_link");
    if (!execute_with_retry(arm_move_group_interface, 4.0, 3.0, 5)) {
        ROS_ERROR("Failed to move to pre_grasp pose, exiting");
        return;
    }
    // Sleep a wee bit to be 100% certain that the robot has stabilized.
    SLEEP_TIMER.sleep();
    ROS_INFO("Pre-grasp pose executed");

    // Open the gripper
    gripper_move_group_interface.setNamedTarget("gripper_open");
    gripper_move_group_interface.move();
    ROS_INFO("Gripper opened");

    // Pick pose
    {
        auto pick_pose = geometry_msgs::Pose(message->pick_pose);
        pick_pose.position.z = pick_pose.position.z - 0.18;

        ROS_INFO("Planning and executing pick pose");
        arm_move_group_interface.setPoseTarget(pick_pose, "arm_tcp_link");
        if (!execute_with_retry(arm_move_group_interface, 5.0, 3.0, 6)) {
            ROS_ERROR("Failed to move to pick pose, exiting");
            return;
        }
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Pick pose executed");

    // Close the gripper
    gripper_move_group_interface.setNamedTarget("gripper_close");
    gripper_move_group_interface.move();
    ROS_INFO("Gripper closed");
    SLEEP_TIMER.sleep();
    // Add cube to PlanningScene
    planning_scene_interface.applyCollisionObject(the_cube);

    // Attach to arm_tcp_link, specifying safe self-collision with gripper
    // fingers
    arm_move_group_interface.attachObject(
        "CUBE",
        "arm_tcp_link",
        {"gripper_right_inner_finger",
         "gripper_left_inner_finger",
         }
    );

    // Pickup Pose
    ROS_INFO("Planning and executing pickup pose");
    arm_move_group_interface.setPoseTarget(message->pick_pose, "arm_tcp_link");
    if (!execute_with_retry(arm_move_group_interface, 4.0, 2.0, 5)) {
        ROS_ERROR("Failed to move to pickup pose, exiting");
        return;
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Pickup pose executed");

    // Pre-place Pose
    ROS_INFO("Planning and executing pre-place pose");
    arm_move_group_interface.setPoseTarget(message->place_pose, "arm_tcp_link");
    if (!execute_with_retry(arm_move_group_interface, 10.0, 5.0, 5)) {
        ROS_ERROR("Failed to move to pre-place pose, exiting");
        return;
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Pre-place pose executed");

    // Place Pose
    {
        auto place_pose = geometry_msgs::Pose(message->place_pose);
        place_pose.position.z = place_pose.position.z - 0.15;
        ROS_INFO("Planning and executing place pose");
        arm_move_group_interface.setPoseTarget(place_pose, "arm_tcp_link");
        if (!execute_with_retry(arm_move_group_interface, 5.0, 4.0, 6)) {
            ROS_ERROR("Failed to move to place pose, exiting");
            return;
        }
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Place pose executed");

    // Open the gripper
    gripper_move_group_interface.setNamedTarget("gripper_open");
    gripper_move_group_interface.move();
    ROS_INFO("Gripper opened");

    // Detach the cube from the arm, and remove the cube from the scene.
    arm_move_group_interface.detachObject("CUBE");
    planning_scene_interface.removeCollisionObjects({"CUBE"});

    // Lift-up Pose
    ROS_INFO("Planning and executing lift-up pose");
    arm_move_group_interface.setPoseTarget(message->place_pose, "arm_tcp_link");
    if (!execute_with_retry(arm_move_group_interface, 4.0, 2.0, 5)) {
        ROS_ERROR("Failed to move to lift-up pose, exiting");
        return;
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Lift-up pose executed");

    // Return gripper to neutral
    gripper_move_group_interface.setNamedTarget("gripper_neutral");
    gripper_move_group_interface.move();
    ROS_INFO("Gripper returned to neutral state.");

    // Return to starting position
    {
        std::vector<double> joint_group_position;
        joint_group_position.resize(6, 0);
        arm_move_group_interface.setJointValueTarget(joint_group_position);
        if (!execute_with_retry(arm_move_group_interface, 3.0, 2.0, 5)) {
            ROS_ERROR("Failed to move to all-zero pose, exiting");
            return;
        }
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("All-zero pose executed");
    ROS_INFO("Pick and Place task finished.");
}

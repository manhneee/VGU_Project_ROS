#include "unity_targets_listener.hpp"

#include "joint_debug.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit/planning_scene_interface/planning_scene_interface.h"
#include "moveit/utils/moveit_error_code.h"
#include "moveit_msgs/CollisionObject.h"
#include "ros/console.h"
#include "ros/duration.h"
#include "ros_unity_messages/UnityObject.h"

// ---

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using PlanningSceneInterface =
    moveit::planning_interface::PlanningSceneInterface;
using UnityRequest = ros_unity_messages::UnityRequest;
using UnityObject = ros_unity_messages::UnityObject;

// ---

static const std::string   PLANNING_FRAME = "arm_base_link";
static const std::string   ARM_PLANNING_GROUP = "robot_arm";
static const std::string   GRIPPER_PLANNING_GROUP = "robot_gripper";
static const ros::Duration SLEEP_TIMER =
    ros::Duration(1, 500000);  // sleep for 1.5s

// ---

/**
 * Populate the Planning Scene with objects from Unity.
 * This function is blocking until MoveIt confirms that all object has been
 * added into the Scene.
 */
static void update_planning_scene(
    const std::vector<UnityObject>& unity_objects,
    PlanningSceneInterface&         planning_scene_interface
) {
    const auto known_ids = planning_scene_interface.getObjects();
    std::vector<moveit_msgs::CollisionObject> scene_objects_list;

    // for each object received from Unity
    for (const UnityObject object : unity_objects) {
        // create a corresponding MoveIt Message
        moveit_msgs::CollisionObject scene_object;
        scene_object.id = object.id.data;
        scene_object.header.frame_id = PLANNING_FRAME;
        scene_object.operation = scene_object.ADD;

        shape_msgs::SolidPrimitive primitive;
        primitive.type = primitive.BOX;
        primitive.dimensions.resize(3);

        // During the conversion to ROS coordinate space, the y value is
        // inverted.

        // z in Unity
        primitive.dimensions[primitive.BOX_X] = object.scale.x;
        // -x in Unity, notice the negative
        primitive.dimensions[primitive.BOX_Y] = -object.scale.y;
        // y in Unity
        primitive.dimensions[primitive.BOX_Z] = object.scale.z;
        scene_object.primitives.push_back(primitive);

        // define the pose
        // PLANNING_FRAME is positioned at (0,0,0) for both side so no
        // transformation needed
        geometry_msgs::Pose primitive_pose;
        primitive_pose.orientation = object.orientation;
        primitive_pose.position = object.position;
        scene_object.primitive_poses.push_back(primitive_pose);

        // Add the message to the list of messages to be sent
        scene_objects_list.push_back(scene_object);
    }

    // Apply the object to planning_scene (Blocking until finished!)
    planning_scene_interface.applyCollisionObjects(scene_objects_list);
}

/**
 * Generate the target cube.
 * This is a workaround for an issue where the target cube cannot exist within
 * the scene as for the gripper to grip the cube, its finger joint MUST collide
 * with the cube, which is not allowed by MoveIt.
 * This work around should be removed once we can handle dynamic objects.
 * [FIXME]: Remove this after dynamic objects is implemented.
 * [NOTE]: Once it is implemented, we could attach the cube into the arm
 * specifying that collision between finger and cube is fine? Then the gripper
 * can lock into that. Also experiment if that attachment would conflict with
 * dynamic object code.
 */
static moveit_msgs::CollisionObject generate_cube(
    const geometry_msgs::Pose& location
) {
    // The CUBE is located at pick_pose, size 5cm
    moveit_msgs::CollisionObject scene_object;
    scene_object.id = "CUBE";
    scene_object.header.frame_id = PLANNING_FRAME;
    scene_object.operation = scene_object.ADD;

    shape_msgs::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions.resize(3, 0.05);
    scene_object.primitives.push_back(primitive);

    geometry_msgs::Pose primitive_pose = location;
    primitive_pose.position.z = primitive_pose.position.z - 0.195;
    scene_object.primitive_poses.push_back(primitive_pose);

    return scene_object;
}

/**
 * Handler for request to execute pick and place from Unity.
 *
 * We first build the static objects in the planning scene according to the
 * message, then execute pick and place.
 *
 * The pick and place consist of these step:
 * - Move to top of the target.
 * - Lower the gripper.
 * - Grasp the cube.
 * - Pull the gripper up.
 * - Move to top of where the target needed to be placed.
 * - Lower the gripper.
 * - Release the cube.
 * - Pull the gripper up.
 * - Return the robot to all-zero position.
 */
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
    arm_move_group_interface.setNamedTarget("home");
    if (arm_move_group_interface.move() != moveit::core::MoveItErrorCode::SUCCESS) {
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

    // Let's start plan and execute!
    // Pre-Grasp pose
    ROS_INFO("Planning and executing pre-grasp pose");
    arm_move_group_interface.setPoseTarget(message->pick_pose, "arm_tcp_link");
    if (arm_move_group_interface.move() !=
        moveit::core::MoveItErrorCode::SUCCESS) {
        ROS_ERROR("Failed to move to pre_grasp pose, exiting");
        return;
    }
    // Sleep a wee bit to be 100% certain that the robot has stabilized.
    // [FIXME]: Fiddle with the config so these can be removed.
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
        if (arm_move_group_interface.move() !=
            moveit::core::MoveItErrorCode::SUCCESS) {
            ROS_ERROR("Failed to move to pick pose, exiting");
            return;
        }
    }
    // Sleep a wee bit to be 100% certain that the robot has stabilized.
    // [FIXME]: Fiddle with the config so these can be removed.
    SLEEP_TIMER.sleep();
    ROS_INFO("Pick pose executed");

    // Close the gripper
    gripper_move_group_interface.setNamedTarget("gripper_close");
    gripper_move_group_interface.move();
    ROS_INFO("Gripper closed");
    SLEEP_TIMER.sleep();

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
    if (arm_move_group_interface.move() !=
        moveit::core::MoveItErrorCode::SUCCESS) {
        ROS_ERROR("Failed to move to pickup pose, exiting");
        return;
    }
    // Sleep a wee bit to be 100% certain that the robot has stabilized.
    // [FIXME]: Fiddle with the config so these can be removed.
    SLEEP_TIMER.sleep();
    ROS_INFO("Pickup pose executed");

    // Pre-place Pose
    ROS_INFO("Planning and executing pre-place pose");
    arm_move_group_interface.setPoseTarget(message->place_pose, "arm_tcp_link");
    if (arm_move_group_interface.move() !=
        moveit::core::MoveItErrorCode::SUCCESS) {
        ROS_ERROR("Failed to move to pre_grasp pose, exiting");
        return;
    }
    // Sleep a wee bit to be 100% certain that the robot has stabilized.
    // [FIXME]: Fiddle with the config so these can be removed.
    SLEEP_TIMER.sleep();
    ROS_INFO("Pre-place pose executed");

    // Place Pose
    {
        auto place_pose = geometry_msgs::Pose(message->place_pose);
        place_pose.position.z = place_pose.position.z - 0.15;
        ROS_INFO("Planning and executing place pose");
        arm_move_group_interface.setPoseTarget(place_pose, "arm_tcp_link");
        if (arm_move_group_interface.move() !=
            moveit::core::MoveItErrorCode::SUCCESS) {
            ROS_ERROR("Failed to move to place pose, exiting");
            return;
        }
    }
    // Sleep a wee bit to be 100% certain that the robot has stabilized.
    // [FIXME]: Fiddle with the config so these can be removed.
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
    if (arm_move_group_interface.move() !=
        moveit::core::MoveItErrorCode::SUCCESS) {
        ROS_ERROR("Failed to move to lift-up pose, exiting");
        return;
    }
    // Sleep a wee bit to be 100% certain that the robot has stabilized.
    // [FIXME]: Fiddle with the config so these can be removed.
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
        if (arm_move_group_interface.move() !=
            moveit::core::MoveItErrorCode::SUCCESS) {
            ROS_ERROR("Failed to move to all-zero pose, exiting");
            return;
        }
    }
    // Sleep a wee bit to be 100% certain that the robot has stabilized.
    // [FIXME]: Fiddle with the config so these can be removed.
    ROS_INFO("All-zero pose executed");
    ROS_INFO("Pick and Place task finished.");
}
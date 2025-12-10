// unity_targets_listener.cpp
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
#include <map>
#include <fstream>
#include <chrono>
#include <iomanip>
#include <sys/stat.h>
#include <cmath>
#include <algorithm>

// If you need robot_trajectory headers elsewhere, uncomment:
// #include <robot_trajectory/robot_trajectory.h>

// ---

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using PlanningSceneInterface = moveit::planning_interface::PlanningSceneInterface;
using UnityRequest = ros_unity_messages::UnityRequest;
using UnityObject = ros_unity_messages::UnityObject;
using Plan = moveit::planning_interface::MoveGroupInterface::Plan;
using MoveItStatus = moveit::core::MoveItErrorCode;

// ---

static const std::string   PLANNING_FRAME = "arm_base_link";
static const std::string   ARM_PLANNING_GROUP = "robot_arm";
static const std::string   GRIPPER_PLANNING_GROUP = "robot_gripper";
static const ros::Duration SLEEP_TIMER = ros::Duration(1.0); // Reduced sleep slightly for efficiency

// --- Profiling globals (for CSV output / comparisons) ---
static double total_planning_time = 0.0;        // aggregated planning time (s)
static int    total_planning_attempts = 0;      // number of plan attempts recorded
static int    total_failed_attempts = 0;        // number of failed phases

// trajectory length per joint (accumulated absolute joint motion, radians)
static std::map<std::string, double> trajectory_accum;
static std::map<std::string, double> last_joint_position;

// --- Convenience helpers ---
static bool file_exists(const std::string& name) {
    struct stat buffer;
    return (stat(name.c_str(), &buffer) == 0);
}

static void write_results_to_csv(const std::string& phase) {
    const std::string filename = "result.csv";
    bool exists = file_exists(filename);

    std::ofstream ofs(filename, std::ios::app);
    if (!ofs.is_open()) {
        ROS_ERROR("Failed to open %s for writing results.", filename.c_str());
        return;
    }

    if (!exists) {
        // Header: timestamp,phase,planning_time,failed_attempts,total_attempts,[joint names...]
        ofs << "timestamp,phase,planning_time_seconds,failed_attempts,total_attempts";
        for (const auto& kv : trajectory_accum) {
            ofs << "," << kv.first;
        }
        ofs << "\n";
    }

    // Timestamp in UTC ISO format
    auto now  = std::chrono::system_clock::now();
    auto t    = std::chrono::system_clock::to_time_t(now);
    ofs << std::put_time(std::gmtime(&t), "%Y-%m-%dT%H:%M:%SZ") << ",";
    ofs << phase << ",";
    ofs << std::fixed << std::setprecision(6) << total_planning_time << ",";
    ofs << total_failed_attempts << ",";
    ofs << total_planning_attempts;

    for (const auto& kv : trajectory_accum) {
        ofs << "," << std::fixed << std::setprecision(6) << kv.second;
    }
    ofs << "\n";
    ofs.close();
}

// --- STOMP retry wrapper (modified to optionally return Plan) ---
/**
 * Retry MoveIt planning with increasing planning time (ideal for STOMP)
 * Returns true if the plan was executed successfully. If out_plan != nullptr,
 * the selected plan (last successful planning) will be stored there.
 */
static bool execute_with_retry(
    MoveGroupInterface& move_group,
    Plan* out_plan,
    double initial_time,
    double increment,
    int max_attempts = 5
) {
    double current_time = initial_time;

    for (int i = 1; i <= max_attempts; ++i) {
        move_group.setPlanningTime(current_time);

        ROS_WARN("STOMP attempt %d/%d | planning time = %.2f sec",
                 i, max_attempts, current_time);

        Plan plan;
        moveit::core::MoveItErrorCode result = move_group.plan(plan);

        if (result == moveit::core::MoveItErrorCode::SUCCESS) {
            ROS_INFO("STOMP planning succeeded on attempt %d", i);
            moveit::core::MoveItErrorCode exec_result = move_group.execute(plan);
            if (exec_result == moveit::core::MoveItErrorCode::SUCCESS) {
                if (out_plan) {
                    *out_plan = plan;
                }
                return true;
            } else {
                ROS_WARN("Execution failed after successful plan on attempt %d", i);
                // Try again with larger planning time (maybe different sampling)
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
    return execute_with_retry(move_group, nullptr, 3.0, 2.0, 5);
}

// --- Update planning scene from Unity objects ---
static void update_planning_scene(
    const std::vector<UnityObject>& unity_objects,
    PlanningSceneInterface&         planning_scene_interface
) {
    std::vector<moveit_msgs::CollisionObject> scene_objects_list;

    // use const reference to avoid copies
    for (const UnityObject& object : unity_objects) {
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

    if (!scene_objects_list.empty()) {
        planning_scene_interface.applyCollisionObjects(scene_objects_list);
    }
}

// --- Generate a cube collision object (for the gripper workaround) ---
static moveit_msgs::CollisionObject generate_cube(const geometry_msgs::Pose& location) {
    moveit_msgs::CollisionObject scene_object;
    scene_object.id = "CUBE";
    scene_object.header.frame_id = PLANNING_FRAME;
    scene_object.operation = scene_object.ADD;

    shape_msgs::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions.resize(3);
    primitive.dimensions[0] = 0.05;
    primitive.dimensions[1] = 0.05;
    primitive.dimensions[2] = 0.05; // 5cm cube
    scene_object.primitives.push_back(primitive);

    geometry_msgs::Pose primitive_pose = location;
    // Offset Z so the cube sits with its top at pick point (tweak to your setup)
    primitive_pose.position.z = primitive_pose.position.z - 0.195;
    scene_object.primitive_poses.push_back(primitive_pose);

    return scene_object;
}

// --- Profiling wrapper that uses a Plan to compute trajectory statistics ---
// This function runs execute_with_retry to get a plan & execute it (STOMP),
// updates aggregated metrics, accumulates per-joint motion, and writes CSV.
static bool profile_and_execute(
    MoveGroupInterface& move_group,
    const std::string& phase_name,
    double initial_time,
    double increment,
    int max_attempts
) {
    // measure wall time for planning+execution (coarse)
    double start_wall = ros::Time::now().toSec();

    Plan plan;
    bool ok = execute_with_retry(move_group, &plan, initial_time, increment, max_attempts);

    double end_wall = ros::Time::now().toSec();
    double delta = end_wall - start_wall;

    // update totals
    total_planning_time += delta;
    total_planning_attempts += 1;

    if (!ok) {
        total_failed_attempts += 1;
        ROS_ERROR("[%s] profile_and_execute: failed", phase_name.c_str());
        // still write CSV to record the failure for this phase
        write_results_to_csv(phase_name);
        return false;
    }

    // Collect joint trajectory info from the plan (if available)
    // Defensive checks: plan might be empty in some edge cases.
    if (!plan.trajectory_.joint_trajectory.joint_names.empty()
        && !plan.trajectory_.joint_trajectory.points.empty()) {
        const auto& joint_names = plan.trajectory_.joint_trajectory.joint_names;
        const auto& points = plan.trajectory_.joint_trajectory.points;

        for (const auto& pn : joint_names) {
            // ensure keys exist
            if (trajectory_accum.find(pn) == trajectory_accum.end()) {
                trajectory_accum[pn] = 0.0;
                last_joint_position[pn] = 0.0;
            }
        }

        for (const auto& p : points) {
            size_t N = std::min(joint_names.size(), p.positions.size());
            for (size_t i = 0; i < N; ++i) {
                const std::string& jn = joint_names[i];
                double prev = last_joint_position[jn];
                double cur = p.positions[i];

                // If last_joint_position was uninitialized (0) and this is the first point,
                // treat delta as absolute from 0 (it's okay for accumulating motion).
                double delta_joint = std::abs(cur - prev);
                trajectory_accum[jn] += delta_joint;
                last_joint_position[jn] = cur;
            }
        }
    } else {
        ROS_WARN("[%s] Plan had no joint trajectory to inspect.", phase_name.c_str());
    }

    // Write results (append)
    write_results_to_csv(phase_name);

    return true;
}

// Convenience overload with defaults
static bool profile_and_execute(
    MoveGroupInterface& move_group,
    const std::string& phase_name
) {
    // default values chosen based on prior recommendations
    return profile_and_execute(move_group, phase_name, 10.0, 10.0, 5);
}

// --- Main handler (your original logic updated to call profile_and_execute) ---
void unity_targets_subs_handler(const UnityRequest::ConstPtr& message) {
    ROS_INFO("Received planning request from Unity.");

    MoveGroupInterface     arm_move_group_interface(ARM_PLANNING_GROUP);
    MoveGroupInterface     gripper_move_group_interface(GRIPPER_PLANNING_GROUP);
    PlanningSceneInterface planning_scene_interface;
    const moveit_msgs::CollisionObject the_cube =
        generate_cube(message->pick_pose);

    // Ensure PlanningScene knows about the cube (attempt to let scene sync)
    // Add static objects first (if any)
    update_planning_scene(message->static_objects, planning_scene_interface);
    ROS_INFO("Planning Scene updated with static objects.");

    // Allow replanning and configure attempts
    arm_move_group_interface.allowReplanning(true);
    arm_move_group_interface.setNumPlanningAttempts(5);
    gripper_move_group_interface.setNumPlanningAttempts(5);
    // Use OMPL for gripper - STOMP doesn't work well for single-joint groups
    // gripper_move_group_interface.setPlanningPipelineId("ompl");

    // Move to fixed start and open gripper
    ROS_INFO("Moving to arm_start and opening gripper");
    arm_move_group_interface.setNamedTarget("start_state");
    if (!profile_and_execute(arm_move_group_interface, "start_state", 3.0, 2.0, 5)) {
        ROS_ERROR("Failed to move to arm_start pose, exiting");
        return;
    }
    SLEEP_TIMER.sleep();

    gripper_move_group_interface.setNamedTarget("gripper_open");
    gripper_move_group_interface.move();
    SLEEP_TIMER.sleep();

    // Pre-Grasp pose
    ROS_INFO("Planning and executing pre-grasp pose");
    arm_move_group_interface.setPoseTarget(message->pick_pose, "arm_tcp_link");
    if (!profile_and_execute(arm_move_group_interface, "pre_grasp", 4.0, 3.0, 5)) {
        ROS_ERROR("Failed to move to pre_grasp pose, exiting");
        return;
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Pre-grasp pose executed");

    // Open the gripper (ensure open before descend)
    gripper_move_group_interface.setNamedTarget("gripper_open");
    gripper_move_group_interface.move();
    ROS_INFO("Gripper opened");

    // Pick pose: lower a bit from pick_pose
    {
        auto pick_pose = geometry_msgs::Pose(message->pick_pose);
        pick_pose.position.z = pick_pose.position.z - 0.18;

        ROS_INFO("Planning and executing pick pose");
        arm_move_group_interface.setPoseTarget(pick_pose, "arm_tcp_link");
        if (!profile_and_execute(arm_move_group_interface, "pick", 5.0, 3.0, 6)) {
            ROS_ERROR("Failed to move to pick pose, exiting");
            return;
        }
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Pick pose executed");

    // Close the gripper to grasp
    gripper_move_group_interface.setNamedTarget("gripper_close");
    gripper_move_group_interface.move();
    ROS_INFO("Gripper closed");
    SLEEP_TIMER.sleep();

    // Add cube to PlanningScene (now the gripper "holds" it)
    planning_scene_interface.applyCollisionObject(the_cube);

    // Attach to arm_tcp_link, specifying safe self-collision links for gripper fingers
    arm_move_group_interface.attachObject(
        "CUBE",
        "arm_tcp_link",
        {"gripper_right_inner_finger", "gripper_left_inner_finger"}
    );

    // Pickup Pose (lift)
    ROS_INFO("Planning and executing pickup pose");
    arm_move_group_interface.setPoseTarget(message->pick_pose, "arm_tcp_link");
    if (!profile_and_execute(arm_move_group_interface, "pickup", 4.0, 2.0, 5)) {
        ROS_ERROR("Failed to move to pickup pose, exiting");
        return;
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Pickup pose executed");

    // Pre-place Pose (move near place location)
    ROS_INFO("Planning and executing pre-place pose");
    arm_move_group_interface.setPoseTarget(message->place_pose, "arm_tcp_link");
    if (!profile_and_execute(arm_move_group_interface, "pre_place", 4.0, 3.0, 5)) {
        ROS_ERROR("Failed to move to pre-place pose, exiting");
        return;
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Pre-place pose executed");

    // Place Pose (lower)
    {
        auto place_pose = geometry_msgs::Pose(message->place_pose);
        place_pose.position.z = place_pose.position.z - 0.15;
        ROS_INFO("Planning and executing place pose");
        arm_move_group_interface.setPoseTarget(place_pose, "arm_tcp_link");
        if (!profile_and_execute(arm_move_group_interface, "place", 5.0, 4.0, 6)) {
            ROS_ERROR("Failed to move to place pose, exiting");
            return;
        }
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Place pose executed");

    // Open the gripper to release
    gripper_move_group_interface.setNamedTarget("gripper_open");
    gripper_move_group_interface.move();
    ROS_INFO("Gripper opened");

    // Detach the cube and remove from scene
    arm_move_group_interface.detachObject("CUBE");
    planning_scene_interface.removeCollisionObjects({"CUBE"});

    // Lift-up pose (after placing)
    ROS_INFO("Planning and executing lift-up pose");
    arm_move_group_interface.setPoseTarget(message->place_pose, "arm_tcp_link");
    if (!profile_and_execute(arm_move_group_interface, "lift_up", 4.0, 2.0, 5)) {
        ROS_ERROR("Failed to move to lift-up pose, exiting");
        return;
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("Lift-up pose executed");

    // Return gripper to neutral
    gripper_move_group_interface.setNamedTarget("gripper_neutral");
    gripper_move_group_interface.move();
    ROS_INFO("Gripper returned to neutral state.");

    // Return to starting position (all-zero)
    {
        std::vector<double> joint_group_position;
        joint_group_position.resize(6, 0.0);
        arm_move_group_interface.setJointValueTarget(joint_group_position);
        if (!profile_and_execute(arm_move_group_interface, "return_home", 3.0, 2.0, 5)) {
            ROS_ERROR("Failed to move to all-zero pose, exiting");
            return;
        }
    }
    SLEEP_TIMER.sleep();
    ROS_INFO("All-zero pose executed");
    ROS_INFO("Pick and Place task finished.");
}

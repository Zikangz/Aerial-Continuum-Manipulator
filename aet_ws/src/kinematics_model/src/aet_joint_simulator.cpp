/******************** (C) COPYRIGHT 2024 Arclab ********************************
 * Author      ： Rui Peng
 * File        ： aet_joint_simulator.cpp
 * Description ： AET UAV + continuum arm joint simulation
 * Website     ： https://arclab.hku.hk/
 * Github      ： https://github.com/arclab-hku/AET/
**********************************************************************************/

#include <ros/ros.h>
#include <tf/tf.h>
#include <tf/transform_broadcaster.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <cmath>
#include <vector>
#include "pcc_kinematics.h"

// ---------------------------------------------------------------------------
// Global state
// ---------------------------------------------------------------------------
struct UavState {
  float x, y, z;
  float roll, pitch, yaw;
};
static UavState g_uav;

static PccSection g_sec1, g_sec2, g_sec3;
static geometry_msgs::Twist g_uav_cmd;
static bool g_teleop_active = false;

// Parameters
static const int   DISKS_PER_SECTION = 7;
static const float SECTION_LEN       = 0.30f;   // 30 cm per section
static const float ARM_OFFSET_X      =  0.00f;  // matches URDF arm_mount_joint x
static const float ARM_OFFSET_Y      =  0.00f;  // centered under UAV body
static const float ARM_OFFSET_Z      = -0.08f;  // matches URDF arm_mount_joint z
static const float DT                = 0.01f;

// ---------------------------------------------------------------------------
// Subscriber callbacks
// ---------------------------------------------------------------------------
static void cmd_vel_cb(const geometry_msgs::Twist::ConstPtr& msg) {
  g_uav_cmd = *msg;
  g_teleop_active = true;
}

static void arm_cmd_cb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
  g_sec1.alpha = msg->pose.position.x;
  g_sec1.beta  = msg->pose.position.y;
  g_sec2.alpha = msg->pose.position.z;
  g_sec2.beta  = msg->pose.orientation.x;
  g_sec3.alpha = msg->pose.orientation.y;
  g_sec3.beta  = msg->pose.orientation.z;
}

// ---------------------------------------------------------------------------
// Arm-base rotation: 180° around Y → arm +Z maps to base_link -Z (downward)
// ---------------------------------------------------------------------------
static const Eigen::Matrix3f R_armbase = []() {
  Eigen::Matrix3f R;
  R << -1, 0,  0,
        0, 1,  0,
        0, 0, -1;
  return R;
}();
static const Eigen::Quaternionf Q_armbase(R_armbase);

// Convert an arm_base–local position/orientation to world frame.
static Eigen::Vector3f arm_to_world_pos(const Eigen::Vector3f& local,
                                         const Eigen::Vector3f& arm_origin,
                                         float uav_yaw) {
  Eigen::AngleAxisf R_yaw(uav_yaw, Eigen::Vector3f::UnitZ());
  return arm_origin + R_yaw.toRotationMatrix() * R_armbase * local;
}
static Eigen::Quaternionf arm_to_world_orient(const Eigen::Matrix3f& local_rot,
                                                float uav_yaw) {
  Eigen::AngleAxisf R_yaw(uav_yaw, Eigen::Vector3f::UnitZ());
  Eigen::Quaternionf q(R_yaw.toRotationMatrix() * R_armbase * local_rot);
  return q;
}

// ---------------------------------------------------------------------------
// Helper: build a single MarkerArray for all disks + backbone + EE
// ---------------------------------------------------------------------------
static void build_markers(const ArmState& arm_state,
                          visualization_msgs::MarkerArray& arr) {
  arr.markers.clear();
  ros::Time now = ros::Time::now();

  // UAV visualization is intentionally disabled here. RViz displays the
  // UAV from robot_model.urdf through RobotModel, so publishing another UAV
  // marker would create a duplicate aircraft.
  /*
  {
    visualization_msgs::Marker m;
    m.header.frame_id = "world";
    m.header.stamp = now;
    m.ns = "uav";
    m.id = 0;
    m.type = visualization_msgs::Marker::MESH_RESOURCE;
    m.action = visualization_msgs::Marker::ADD;
    m.mesh_resource = "package://kinematics_model/urdf/uav.STL";
    m.scale.x = m.scale.y = m.scale.z = 0.01;
    m.pose.position.x = g_uav.x;
    m.pose.position.y = g_uav.y;
    m.pose.position.z = g_uav.z;
    tf::Quaternion q;
    q.setRPY(M_PI_2, 0, g_uav.yaw);  // roll=90° (match URDF) + yaw
    m.pose.orientation.x = q.x();
    m.pose.orientation.y = q.y();
    m.pose.orientation.z = q.z();
    m.pose.orientation.w = q.w();
    m.color.r = 0.3f; m.color.g = 0.3f; m.color.b = 0.3f; m.color.a = 1.0f;
    m.lifetime = ros::Duration(0.2);
    arr.markers.push_back(m);
  }
  */

  // Arm base in world frame (before rotation, just translation).
  const Eigen::Vector3f uav_pos(g_uav.x, g_uav.y, g_uav.z);
const Eigen::Vector3f arm_origin = uav_pos + Eigen::AngleAxisf(g_uav.yaw, Eigen::Vector3f::UnitZ()) * Eigen::Vector3f(ARM_OFFSET_X, ARM_OFFSET_Y, ARM_OFFSET_Z);
  const float yaw = g_uav.yaw;

  // Helper: rotate a local position into world frame.
  auto wpos = [&](const Eigen::Vector3f& p) -> Eigen::Vector3f {
    return arm_to_world_pos(p, arm_origin, yaw);
  };

  // ================================================================
  // 3-section backbone lines (green / blue / red), connected end-to-end
  // ================================================================
  {
    auto add_pt = [](visualization_msgs::Marker& m, const Eigen::Vector3f& p) {
      geometry_msgs::Point pt;
      pt.x = p.x(); pt.y = p.y(); pt.z = p.z();
      m.points.push_back(pt);
    };

    // -- Section 1 backbone (green) --
    {
      visualization_msgs::Marker line;
      line.header.frame_id = "world";
      line.header.stamp = now;
      line.ns = "arm_backbone";
      line.id = 0;
      line.type = visualization_msgs::Marker::LINE_STRIP;
      line.action = visualization_msgs::Marker::ADD;
      line.scale.x = 0.008;
      line.color.r = 0.0f; line.color.g = 1.0f; line.color.b = 0.0f; line.color.a = 0.95f;
      line.lifetime = ros::Duration(0.2);
      add_pt(line, arm_origin);
      for (const auto& d : arm_state.section1_disks)
        add_pt(line, wpos(d.position));
      arr.markers.push_back(line);
    }

    // -- Section 2 backbone (blue) -- starts from s1 last disk
    {
      const auto& s1_last = arm_state.section1_disks.back();
      visualization_msgs::Marker line;
      line.header.frame_id = "world";
      line.header.stamp = now;
      line.ns = "arm_backbone";
      line.id = 1;
      line.type = visualization_msgs::Marker::LINE_STRIP;
      line.action = visualization_msgs::Marker::ADD;
      line.scale.x = 0.006;
      line.color.r = 0.2f; line.color.g = 0.5f; line.color.b = 1.0f; line.color.a = 0.95f;
      line.lifetime = ros::Duration(0.2);
      add_pt(line, wpos(s1_last.position));
      for (const auto& d : arm_state.section2_disks)
        add_pt(line, wpos(d.position));
      arr.markers.push_back(line);
    }

    // -- Section 3 backbone (red) -- starts from s2 last disk
    {
      const auto& s2_last = arm_state.section2_disks.back();
      visualization_msgs::Marker line;
      line.header.frame_id = "world";
      line.header.stamp = now;
      line.ns = "arm_backbone";
      line.id = 2;
      line.type = visualization_msgs::Marker::LINE_STRIP;
      line.action = visualization_msgs::Marker::ADD;
      line.scale.x = 0.005;
      line.color.r = 1.0f; line.color.g = 0.2f; line.color.b = 0.2f; line.color.a = 0.95f;
      line.lifetime = ros::Duration(0.2);
      add_pt(line, wpos(s2_last.position));
      for (const auto& d : arm_state.section3_disks)
        add_pt(line, wpos(d.position));
      arr.markers.push_back(line);
    }
  }

  // ================================================================
  // Section 1 disks (green)
  // ================================================================
  for (size_t i = 0; i < arm_state.section1_disks.size(); ++i) {
    const auto& d = arm_state.section1_disks[i];
    visualization_msgs::Marker m;
    m.header.frame_id = "world";
    m.header.stamp = now;
    m.ns = "arm_disks";
    m.id = (int)i;
    m.type = visualization_msgs::Marker::CYLINDER;
    m.action = visualization_msgs::Marker::ADD;
    m.scale.x = m.scale.y = 0.06;  m.scale.z = 0.006;
    m.color.r = 0.0f; m.color.g = 1.0f; m.color.b = 0.0f; m.color.a = 1.0f;
    m.lifetime = ros::Duration(0.2);
    Eigen::Vector3f pw = wpos(d.position);
    m.pose.position.x = pw.x(); m.pose.position.y = pw.y(); m.pose.position.z = pw.z();
    Eigen::Quaternionf qw = arm_to_world_orient(d.orientation, yaw);
    m.pose.orientation.x = qw.x(); m.pose.orientation.y = qw.y();
    m.pose.orientation.z = qw.z(); m.pose.orientation.w = qw.w();
    arr.markers.push_back(m);
  }

  // ================================================================
  // Section 2 disks (blue)
  // ================================================================
  for (size_t i = 0; i < arm_state.section2_disks.size(); ++i) {
    const auto& d = arm_state.section2_disks[i];
    visualization_msgs::Marker m;
    m.header.frame_id = "world";
    m.header.stamp = now;
    m.ns = "arm_disks";
    m.id = 100 + (int)i;
    m.type = visualization_msgs::Marker::CYLINDER;
    m.action = visualization_msgs::Marker::ADD;
    m.scale.x = m.scale.y = 0.055;  m.scale.z = 0.006;
    m.color.r = 0.2f; m.color.g = 0.5f; m.color.b = 1.0f; m.color.a = 1.0f;
    m.lifetime = ros::Duration(0.2);
    Eigen::Vector3f pw = wpos(d.position);
    m.pose.position.x = pw.x(); m.pose.position.y = pw.y(); m.pose.position.z = pw.z();
    Eigen::Quaternionf qw = arm_to_world_orient(d.orientation, yaw);
    m.pose.orientation.x = qw.x(); m.pose.orientation.y = qw.y();
    m.pose.orientation.z = qw.z(); m.pose.orientation.w = qw.w();
    arr.markers.push_back(m);
  }

  // ================================================================
  // Section 3 disks (red)
  // ================================================================
  for (size_t i = 0; i < arm_state.section3_disks.size(); ++i) {
    const auto& d = arm_state.section3_disks[i];
    visualization_msgs::Marker m;
    m.header.frame_id = "world";
    m.header.stamp = now;
    m.ns = "arm_disks";
    m.id = 200 + (int)i;
    m.type = visualization_msgs::Marker::CYLINDER;
    m.action = visualization_msgs::Marker::ADD;
    m.scale.x = m.scale.y = 0.05;  m.scale.z = 0.006;
    m.color.r = 1.0f; m.color.g = 0.2f; m.color.b = 0.2f; m.color.a = 1.0f;
    m.lifetime = ros::Duration(0.2);
    Eigen::Vector3f pw = wpos(d.position);
    m.pose.position.x = pw.x(); m.pose.position.y = pw.y(); m.pose.position.z = pw.z();
    Eigen::Quaternionf qw = arm_to_world_orient(d.orientation, yaw);
    m.pose.orientation.x = qw.x(); m.pose.orientation.y = qw.y();
    m.pose.orientation.z = qw.z(); m.pose.orientation.w = qw.w();
    arr.markers.push_back(m);
  }

  // ================================================================
  // End effector sphere (yellow)
  // ================================================================
  {
    visualization_msgs::Marker m;
    m.header.frame_id = "world";
    m.header.stamp = now;
    m.ns = "arm_ee";
    m.id = 0;
    m.type = visualization_msgs::Marker::SPHERE;
    m.action = visualization_msgs::Marker::ADD;
    m.scale.x = m.scale.y = m.scale.z = 0.04;
    m.color.r = 1.0f; m.color.g = 0.8f; m.color.b = 0.0f; m.color.a = 1.0f;
    m.lifetime = ros::Duration(0.2);
    Eigen::Vector3f pw = wpos(arm_state.ee_pose.position);
    m.pose.position.x = pw.x(); m.pose.position.y = pw.y(); m.pose.position.z = pw.z();
    Eigen::Quaternionf qw = arm_to_world_orient(arm_state.ee_pose.orientation, yaw);
    m.pose.orientation.x = qw.x(); m.pose.orientation.y = qw.y();
    m.pose.orientation.z = qw.z(); m.pose.orientation.w = qw.w();
    arr.markers.push_back(m);
  }
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
  ros::init(argc, argv, "aet_joint_simulator");
  ros::NodeHandle nh("~");

  int    disks_per_section;
  float  section_len;
  nh.param("disks_per_section", disks_per_section, DISKS_PER_SECTION);
  nh.param("section_length",    section_len,       SECTION_LEN);

  // Initial state
  g_uav = UavState();
  g_uav.z = 2.5f;
  g_uav_cmd = geometry_msgs::Twist();

  g_sec1.alpha = 0;  g_sec1.beta = 0;  g_sec1.arc_len = section_len;
  g_sec2.alpha = 0;  g_sec2.beta = 0;  g_sec2.arc_len = section_len;
  g_sec3.alpha = 0;  g_sec3.beta = 0;  g_sec3.arc_len = section_len;

  // Subscribers
  ros::Subscriber cmd_vel_sub = nh.subscribe<geometry_msgs::Twist>(
      "/uav/cmd_vel", 1, cmd_vel_cb);
  ros::Subscriber arm_cmd_sub = nh.subscribe<geometry_msgs::PoseStamped>(
      "/arm/pcc_cmd", 1, arm_cmd_cb);

  // Publishers
  ros::NodeHandle nh_global;
  ros::Publisher marker_pub =
      nh_global.advertise<visualization_msgs::MarkerArray>("visualization_marker_array", 10);
  ros::Publisher ee_pose_pub =
      nh.advertise<geometry_msgs::PoseStamped>("/arm/ee_pose", 10);
  ros::Publisher arm_path_pub =
      nh.advertise<nav_msgs::Path>("/arm/shape", 10);
  ros::Publisher uav_pose_pub =
      nh.advertise<geometry_msgs::PoseStamped>("/uav/pose", 10);

  tf::TransformBroadcaster tf_broadcaster;
  ros::Rate rate(50.0);
  float demo_t = 0.0f;

  ROS_INFO("==============================================");
  ROS_INFO(" AET Joint Simulator running @ 50 Hz");
  ROS_INFO(" TF tree:  world -> base_link -> arm_mount -> arm_base -> [disks]");
  ROS_INFO(" Demo mode active — UAV moves, arm bends.");
  ROS_INFO(" Send /uav/cmd_vel or /arm/pcc_cmd to take control.");
  ROS_INFO("==============================================");

  while (ros::ok()) {
    ros::spinOnce();

    // ---- Demo animation (when no teleop) ----
    if (!g_teleop_active) {
      demo_t += DT;
      // UAV: figure-8 pattern + altitude oscillation
      g_uav.x   = 1.5f * std::sin(demo_t * 0.4f);
      g_uav.y   = 1.0f * std::sin(demo_t * 0.8f);
      g_uav.z   = 2.5f + 0.8f * std::sin(demo_t * 0.25f);
      g_uav.yaw = 0.5f * std::sin(demo_t * 0.3f);

      // Arm: oscillating bend angles (larger bends for longer arm)
      g_sec1.alpha = 45.0f + 25.0f * std::sin(demo_t * 0.6f);
      g_sec1.beta  = demo_t * 40.0f;
      g_sec2.alpha = 40.0f + 20.0f * std::sin(demo_t * 0.75f + 1.0f);
      g_sec2.beta  = demo_t * 35.0f + 90.0f;
      g_sec3.alpha = 30.0f + 15.0f * std::sin(demo_t * 0.55f + 2.0f);
      g_sec3.beta  = demo_t * 30.0f + 180.0f;
    } else {
      // Teleop UAV dynamics
      float vx = std::max(-1.5f, std::min(1.5f, (float)g_uav_cmd.linear.x));
      float vy = std::max(-1.5f, std::min(1.5f, (float)g_uav_cmd.linear.y));
      float vz = std::max(-0.8f, std::min(0.8f, (float)g_uav_cmd.linear.z));
      float yr = std::max(-0.4f, std::min(0.4f, (float)g_uav_cmd.angular.z));
      float cy = std::cos(g_uav.yaw);
      float sy = std::sin(g_uav.yaw);
      g_uav.x  += (vx * cy - vy * sy) * DT;
      g_uav.y  += (vx * sy + vy * cy) * DT;
      g_uav.z  += vz * DT;
      g_uav.yaw += yr * DT;
    }

    // ---- Arm kinematics ----
    ArmState arm_state;
    compute_arm_state(g_sec1, g_sec2, g_sec3, disks_per_section, arm_state);

    // =============================================================
    // TF broadcasts
    // =============================================================

    // (1) world -> base_link  (UAV 6-DOF pose)
    {
      tf::Transform t;
      t.setOrigin(tf::Vector3(g_uav.x, g_uav.y, g_uav.z));
      tf::Quaternion q;
      q.setRPY(g_uav.roll, g_uav.pitch, g_uav.yaw);
      t.setRotation(q);
      tf_broadcaster.sendTransform(
          tf::StampedTransform(t, ros::Time::now(), "world", "base_link"));
    }

    // (2) arm_mount -> arm_base.
    // robot_state_publisher already provides base_link -> arm_mount from URDF:
    //   arm_mount_joint xyz = (0, 0, -0.08)
    // Here we only rotate the PCC arm frame so arm +Z hangs downward.
    {
      tf::Transform t;
      t.setOrigin(tf::Vector3(0.0, 0.0, 0.0));
      // Rotate 180° around Y: arm PCC +Z maps to base_link -Z (downward)
      tf::Quaternion q;
      q.setRPY(0, M_PI, 0);
      t.setRotation(q);
      tf_broadcaster.sendTransform(
          tf::StampedTransform(t, ros::Time::now(), "arm_mount", "arm_base"));
    }

    // (3) arm_base -> each disk in a chain
    std::string parent_frame = "arm_base";
    // Section 1
    for (size_t i = 0; i < arm_state.section1_disks.size(); ++i) {
      const auto& d = arm_state.section1_disks[i];
      tf::Transform t;
      t.setOrigin(tf::Vector3(d.position.x(), d.position.y(), d.position.z()));
      Eigen::Quaternionf eq(d.orientation);
      t.setRotation(tf::Quaternion(eq.x(), eq.y(), eq.z(), eq.w()));
      std::string child = "arm_s1_d" + std::to_string(i);
      tf_broadcaster.sendTransform(
          tf::StampedTransform(t, ros::Time::now(), "arm_base", child));
    }
    // Section 2 (positions already in arm_base frame from compute_arm_state)
    for (size_t i = 0; i < arm_state.section2_disks.size(); ++i) {
      const auto& d = arm_state.section2_disks[i];
      tf::Transform t;
      t.setOrigin(tf::Vector3(d.position.x(), d.position.y(), d.position.z()));
      Eigen::Quaternionf eq(d.orientation);
      t.setRotation(tf::Quaternion(eq.x(), eq.y(), eq.z(), eq.w()));
      std::string child = "arm_s2_d" + std::to_string(i);
      tf_broadcaster.sendTransform(
          tf::StampedTransform(t, ros::Time::now(), "arm_base", child));
    }
    // Section 3
    for (size_t i = 0; i < arm_state.section3_disks.size(); ++i) {
      const auto& d = arm_state.section3_disks[i];
      tf::Transform t;
      t.setOrigin(tf::Vector3(d.position.x(), d.position.y(), d.position.z()));
      Eigen::Quaternionf eq(d.orientation);
      t.setRotation(tf::Quaternion(eq.x(), eq.y(), eq.z(), eq.w()));
      std::string child = "arm_s3_d" + std::to_string(i);
      tf_broadcaster.sendTransform(
          tf::StampedTransform(t, ros::Time::now(), "arm_base", child));
    }
    // End-effector
    {
      const auto& ee = arm_state.ee_pose;
      tf::Transform t;
      t.setOrigin(tf::Vector3(ee.position.x(), ee.position.y(), ee.position.z()));
      Eigen::Quaternionf eq(ee.orientation);
      t.setRotation(tf::Quaternion(eq.x(), eq.y(), eq.z(), eq.w()));
      tf_broadcaster.sendTransform(
          tf::StampedTransform(t, ros::Time::now(), "arm_base", "arm_ee"));
    }

    // =============================================================
    // Visualization markers (single MarkerArray)
    // =============================================================
    visualization_msgs::MarkerArray marker_array;
    build_markers(arm_state, marker_array);
    marker_pub.publish(marker_array);

    // =============================================================
    // End-effector pose (world frame)
    // =============================================================
    {
      const Eigen::Vector3f uav_pos(g_uav.x, g_uav.y, g_uav.z);
const Eigen::Vector3f arm_origin = uav_pos + Eigen::AngleAxisf(g_uav.yaw, Eigen::Vector3f::UnitZ()) * Eigen::Vector3f(ARM_OFFSET_X, ARM_OFFSET_Y, ARM_OFFSET_Z);
      Eigen::Vector3f pw = arm_to_world_pos(arm_state.ee_pose.position, arm_origin, g_uav.yaw);
      Eigen::Quaternionf qw = arm_to_world_orient(arm_state.ee_pose.orientation, g_uav.yaw);
      geometry_msgs::PoseStamped ee_msg;
      ee_msg.header.frame_id = "world";
      ee_msg.header.stamp = ros::Time::now();
      ee_msg.pose.position.x = pw.x();
      ee_msg.pose.position.y = pw.y();
      ee_msg.pose.position.z = pw.z();
      ee_msg.pose.orientation.x = qw.x();
      ee_msg.pose.orientation.y = qw.y();
      ee_msg.pose.orientation.z = qw.z();
      ee_msg.pose.orientation.w = qw.w();
      ee_pose_pub.publish(ee_msg);
    }

    // =============================================================
    // Arm shape path (world frame)
    // =============================================================
    {
      const Eigen::Vector3f uav_pos(g_uav.x, g_uav.y, g_uav.z);
const Eigen::Vector3f arm_origin = uav_pos + Eigen::AngleAxisf(g_uav.yaw, Eigen::Vector3f::UnitZ()) * Eigen::Vector3f(ARM_OFFSET_X, ARM_OFFSET_Y, ARM_OFFSET_Z);
      nav_msgs::Path path;
      path.header.frame_id = "world";
      path.header.stamp = ros::Time::now();
      auto add = [&](const Eigen::Vector3f& p) {
        geometry_msgs::PoseStamped ps;
        ps.header = path.header;
        ps.pose.position.x = p.x();
        ps.pose.position.y = p.y();
        ps.pose.position.z = p.z();
        ps.pose.orientation.w = 1.0;
        path.poses.push_back(ps);
      };
      add(arm_origin);
      for (const auto& d : arm_state.section1_disks)
        add(arm_to_world_pos(d.position, arm_origin, g_uav.yaw));
      for (const auto& d : arm_state.section2_disks)
        add(arm_to_world_pos(d.position, arm_origin, g_uav.yaw));
      for (const auto& d : arm_state.section3_disks)
        add(arm_to_world_pos(d.position, arm_origin, g_uav.yaw));
      arm_path_pub.publish(path);
    }

    // =============================================================
    // UAV pose
    // =============================================================
    {
      geometry_msgs::PoseStamped uav_msg;
      uav_msg.header.frame_id = "world";
      uav_msg.header.stamp = ros::Time::now();
      uav_msg.pose.position.x = g_uav.x;
      uav_msg.pose.position.y = g_uav.y;
      uav_msg.pose.position.z = g_uav.z;
      tf::Quaternion q;
      q.setRPY(g_uav.roll, g_uav.pitch, g_uav.yaw);
      uav_msg.pose.orientation.x = q.x();
      uav_msg.pose.orientation.y = q.y();
      uav_msg.pose.orientation.z = q.z();
      uav_msg.pose.orientation.w = q.w();
      uav_pose_pub.publish(uav_msg);
    }

    rate.sleep();
  }

  return 0;
}

#ifndef PCC_KINEMATICS_H
#define PCC_KINEMATICS_H

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

struct PccSection {
  float alpha;   // bending angle (degrees)
  float beta;    // bending direction (degrees)
  float arc_len; // arc length (meters)
};

struct DiskPose {
  Eigen::Vector3f position;
  Eigen::Matrix3f orientation;
};

struct ArmState {
  std::vector<DiskPose> section1_disks;  // green
  std::vector<DiskPose> section2_disks;  // blue
  std::vector<DiskPose> section3_disks;  // red
  DiskPose ee_pose;                      // end-effector
};

// PCC forward kinematics for a single section.
// Computes the homogeneous transform from section base to section tip.
Eigen::Matrix4f pcc_forward_kinematics(float alpha_deg, float beta_deg,
                                       float arc_length);

// Computes disk positions and orientations along a single continuum section.
// num_disks: number of disks along the section.
void compute_section_disks(float alpha_deg, float beta_deg, float arc_length,
                           int num_disks,
                           std::vector<DiskPose>& disks);

// Compute the full arm state from 3 PCC sections.
// Sections are concatenated: sec2 attaches to sec1 tip, sec3 attaches to sec2 tip.
void compute_arm_state(const PccSection& sec1, const PccSection& sec2,
                       const PccSection& sec3, int disks_per_section,
                       ArmState& state);

// Convert rotation matrix to RPY Euler angles (radians).
Eigen::Vector3f rot_to_rpy(const Eigen::Matrix3f& R);

// Convert Euler angles (radians) to rotation matrix.
Eigen::Matrix3f rpy_to_rot(float roll, float pitch, float yaw);

#endif

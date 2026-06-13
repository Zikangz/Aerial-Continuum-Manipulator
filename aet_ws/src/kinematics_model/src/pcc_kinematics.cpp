#include "pcc_kinematics.h"
#include <cmath>
#include <iostream>

static const float DEG2RAD = M_PI / 180.0f;

Eigen::Matrix4f pcc_forward_kinematics(float alpha_deg, float beta_deg,
                                       float arc_length) {
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();

  float alpha = alpha_deg * DEG2RAD;
  float beta  = beta_deg  * DEG2RAD;
  float L     = arc_length;

  if (std::fabs(alpha) < 1e-6f) {
    // Straight section — pure translation along Z.
    T(2, 3) = L;
    return T;
  }

  float r = L / alpha;  // radius of curvature

  // Position of the section tip in the base frame:
  // p = [r * cos(beta) * (1 - cos(alpha)),
  //      r * sin(beta) * (1 - cos(alpha)),
  //      r * sin(alpha)]
  float cx = std::cos(beta);
  float sy = std::sin(beta);
  float ca = std::cos(alpha);
  float sa = std::sin(alpha);

  float px = r * cx * (1.0f - ca);
  float py = r * sy * (1.0f - ca);
  float pz = r * sa;

  // Rotation: R = Rot_z(beta) * Rot_y(alpha) * Rot_z(-beta)
  Eigen::AngleAxisf rz_beta(beta, Eigen::Vector3f::UnitZ());
  Eigen::AngleAxisf ry_alpha(alpha, Eigen::Vector3f::UnitY());
  Eigen::AngleAxisf rz_neg_beta(-beta, Eigen::Vector3f::UnitZ());
  Eigen::Matrix3f R = (rz_beta * ry_alpha * rz_neg_beta).toRotationMatrix();

  T.block<3, 3>(0, 0) = R;
  T(0, 3) = px;
  T(1, 3) = py;
  T(2, 3) = pz;

  return T;
}

void compute_section_disks(float alpha_deg, float beta_deg, float arc_length,
                           int num_disks,
                           std::vector<DiskPose>& disks) {
  disks.clear();
  disks.resize(num_disks);

  float L = arc_length;

  for (int i = 0; i < num_disks; ++i) {
    float s = (float)(i + 1) / (float)num_disks;  // [0, 1] along the section
    float alpha_partial = (alpha_deg * DEG2RAD) * s;
    float beta          = beta_deg * DEG2RAD;

    DiskPose& disk = disks[i];

    if (std::fabs(alpha_partial) < 1e-6f) {
      disk.position = Eigen::Vector3f(0, 0, L * s);
      disk.orientation = Eigen::Matrix3f::Identity();
      continue;
    }

    float r = L / (alpha_deg * DEG2RAD);  // full radius (not s-dependent)
    float cx = std::cos(beta);
    float sy = std::sin(beta);
    float ca = std::cos(alpha_partial);
    float sa = std::sin(alpha_partial);

    disk.position = Eigen::Vector3f(
        r * cx * (1.0f - ca),
        r * sy * (1.0f - ca),
        r * sa);

    Eigen::AngleAxisf rz_beta(beta, Eigen::Vector3f::UnitZ());
    Eigen::AngleAxisf ry_alpha(alpha_partial, Eigen::Vector3f::UnitY());
    Eigen::AngleAxisf rz_neg_beta(-beta, Eigen::Vector3f::UnitZ());
    disk.orientation = (rz_beta * ry_alpha * rz_neg_beta).toRotationMatrix();
  }
}

void compute_arm_state(const PccSection& sec1, const PccSection& sec2,
                       const PccSection& sec3, int disks_per_section,
                       ArmState& state) {
  // Section 1: base at origin (under UAV).
  compute_section_disks(sec1.alpha, sec1.beta, sec1.arc_len,
                        disks_per_section, state.section1_disks);

  // Section 1 tip transform.
  Eigen::Matrix4f T1 =
      pcc_forward_kinematics(sec1.alpha, sec1.beta, sec1.arc_len);

  // Section 2: base at section 1 tip.
  compute_section_disks(sec2.alpha, sec2.beta, sec2.arc_len,
                        disks_per_section, state.section2_disks);
  for (auto& d : state.section2_disks) {
    Eigen::Vector4f p = T1 * Eigen::Vector4f(d.position.x(), d.position.y(),
                                              d.position.z(), 1.0f);
    d.position = p.head<3>();
    d.orientation = T1.block<3, 3>(0, 0) * d.orientation;
  }

  Eigen::Matrix4f T2 =
      pcc_forward_kinematics(sec2.alpha, sec2.beta, sec2.arc_len);
  Eigen::Matrix4f T12 = T1 * T2;

  // Section 3: base at section 2 tip.
  compute_section_disks(sec3.alpha, sec3.beta, sec3.arc_len,
                        disks_per_section, state.section3_disks);
  for (auto& d : state.section3_disks) {
    Eigen::Vector4f p = T12 * Eigen::Vector4f(d.position.x(), d.position.y(),
                                               d.position.z(), 1.0f);
    d.position = p.head<3>();
    d.orientation = T12.block<3, 3>(0, 0) * d.orientation;
  }

  Eigen::Matrix4f T3 =
      pcc_forward_kinematics(sec3.alpha, sec3.beta, sec3.arc_len);
  Eigen::Matrix4f T123 = T12 * T3;

  state.ee_pose.position = T123.block<3, 1>(0, 3);
  state.ee_pose.orientation = T123.block<3, 3>(0, 0);
}

Eigen::Vector3f rot_to_rpy(const Eigen::Matrix3f& R) {
  return R.eulerAngles(0, 1, 2);  // roll, pitch, yaw
}

Eigen::Matrix3f rpy_to_rot(float roll, float pitch, float yaw) {
  Eigen::AngleAxisf rx(roll, Eigen::Vector3f::UnitX());
  Eigen::AngleAxisf ry(pitch, Eigen::Vector3f::UnitY());
  Eigen::AngleAxisf rz(yaw, Eigen::Vector3f::UnitZ());
  return (rz * ry * rx).toRotationMatrix();
}

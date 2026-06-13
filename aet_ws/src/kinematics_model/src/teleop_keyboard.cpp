/******************** (C) COPYRIGHT 2024 Arclab ********************************
 * Author      ： Rui Peng
 * File        ： teleop_keyboard.cpp
 * Description ： Keyboard teleoperation for AET joint simulation
 * Website     ： https://arclab.hku.hk/
 * Github      ： https://github.com/arclab-hku/AET/
**********************************************************************************/

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseStamped.h>
#include <signal.h>
#include <termios.h>
#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>

static int kfd = 0;
static struct termios cooked, raw;
static bool quit = false;

static void quit_handler(int) { quit = true; }

static int key_available() {
  struct timeval tv = {0, 0};
  fd_set fds;
  FD_ZERO(&fds);
  FD_SET(kfd, &fds);
  return select(kfd + 1, &fds, NULL, NULL, &tv);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "teleop_keyboard");
  ros::NodeHandle nh;

  ros::Publisher  cmd_vel_pub  = nh.advertise<geometry_msgs::Twist>("/uav/cmd_vel", 1);
  ros::Publisher  arm_cmd_pub  = nh.advertise<geometry_msgs::PoseStamped>("/arm/pcc_cmd", 1);

  signal(SIGINT, quit_handler);

  tcgetattr(kfd, &cooked);
  memcpy(&raw, &cooked, sizeof(struct termios));
  raw.c_lflag &= ~(ICANON | ECHO);
  raw.c_cc[VEOL] = 1;
  raw.c_cc[VEOF] = 2;
  tcsetattr(kfd, TCSANOW, &raw);
  fcntl(kfd, F_SETFL, O_NONBLOCK);

  geometry_msgs::Twist uav_cmd;
  geometry_msgs::PoseStamped arm_cmd;
  arm_cmd.header.frame_id = "arm_base";

  float sec1_alpha = 0, sec1_beta = 0;
  float sec2_alpha = 0, sec2_beta = 0;
  float sec3_alpha = 0, sec3_beta = 0;

  puts("============================================================");
  puts("  AET Joint Simulator — Keyboard Teleop");
  puts("------------------------------------------------------------");
  puts("  UAV control:");
  puts("      w/s      : forward / backward");
  puts("      a/d      : left / right");
  puts("      q/e      : yaw left / right");
  puts("      r/f      : up / down");
  puts("      space    : stop UAV");
  puts("");
  puts("  Arm control (section 1, 2, 3):");
  puts("      u/j      : sec1 alpha +/-");
  puts("      i/k      : sec1 beta  +/-");
  puts("      o/l      : sec2 alpha +/-");
  puts("      p/;      : sec2 beta  +/-");
  puts("      [/]      : sec3 alpha +/-");
  puts("      \\/'      : sec3 beta  +/-");
  puts("");
  puts("  CTRL-C to quit.");
  puts("============================================================");

  ros::Rate rate(50.0);

  while (!quit && ros::ok()) {
    ros::spinOnce();

    char c = 0;
    bool key_pressed = false;

    while (key_available()) {
      if (read(kfd, &c, 1) < 0) { c = 0; break; }
      key_pressed = true;
    }

    if (key_pressed) {
      // --- UAV control ---
      float v_xy = 1.0f, v_z = 0.5f, v_yaw = 0.5f;

      switch (c) {
        case 'w': uav_cmd.linear.x  =  v_xy;   break;
        case 's': uav_cmd.linear.x  = -v_xy;   break;
        case 'a': uav_cmd.linear.y  =  v_xy;   break;
        case 'd': uav_cmd.linear.y  = -v_xy;   break;
        case 'r': uav_cmd.linear.z  =  v_z;    break;
        case 'f': uav_cmd.linear.z  = -v_z;    break;
        case 'q': uav_cmd.angular.z =  v_yaw;  break;
        case 'e': uav_cmd.angular.z = -v_yaw;  break;
        case ' ': uav_cmd = geometry_msgs::Twist(); break;

        // --- Arm control ---
        case 'u': sec1_alpha = std::min(60.0f,  sec1_alpha + 5.0f); break;
        case 'j': sec1_alpha = std::max(0.0f,   sec1_alpha - 5.0f); break;
        case 'i': sec1_beta  += 10.0f; break;
        case 'k': sec1_beta  -= 10.0f; break;

        case 'o': sec2_alpha = std::min(60.0f,  sec2_alpha + 5.0f); break;
        case 'l': sec2_alpha = std::max(0.0f,   sec2_alpha - 5.0f); break;
        case 'p': sec2_beta  += 10.0f; break;
        case ';': sec2_beta  -= 10.0f; break;

        case '[': sec3_alpha = std::min(60.0f,  sec3_alpha + 5.0f); break;
        case ']': sec3_alpha = std::max(0.0f,   sec3_alpha - 5.0f); break;
        case '\\': sec3_beta += 10.0f; break;
        case '\'': sec3_beta -= 10.0f; break;

        default: break;
      }

      // Publish arm command.
      arm_cmd.header.stamp = ros::Time::now();
      arm_cmd.pose.position.x = sec1_alpha;
      arm_cmd.pose.position.y = sec1_beta;
      arm_cmd.pose.position.z = sec2_alpha;
      arm_cmd.pose.orientation.x = sec2_beta;
      arm_cmd.pose.orientation.y = sec3_alpha;
      arm_cmd.pose.orientation.z = sec3_beta;
      arm_cmd_pub.publish(arm_cmd);

      ROS_INFO("UAV: vx=%.1f vy=%.1f vz=%.1f yaw=%.1f  |  Arm: a1=%.0f b1=%.0f  a2=%.0f b2=%.0f  a3=%.0f b3=%.0f",
               uav_cmd.linear.x, uav_cmd.linear.y, uav_cmd.linear.z, uav_cmd.angular.z,
               sec1_alpha, sec1_beta, sec2_alpha, sec2_beta, sec3_alpha, sec3_beta);
    }

    cmd_vel_pub.publish(uav_cmd);
    rate.sleep();
  }

  tcsetattr(kfd, TCSANOW, &cooked);
  puts("\nTeleop stopped.");
  return 0;
}

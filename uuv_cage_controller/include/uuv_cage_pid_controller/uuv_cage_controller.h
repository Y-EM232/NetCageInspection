
#include <ros/ros.h>
#include <ros/console.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float64.h>
#include "string"
#include <std_msgs/String.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/Wrench.h>
#include <vector>
#include "math.h"
#include <cmath>
#include <iostream>
#include <fstream>
#include <std_msgs/Int32.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Pose2D.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include "tf/transform_datatypes.h"

#include "uuv_cage_pid_controller/uuv_pid.h"
#include "uuv_cage_controller/pid_kinematics_data.h"
#include "uuv_cage_controller/pose_data.h"
#include "uuv_cage_controller/trajectory_pose_data.h"
#define PI 3.1415927

using namespace std;
// correspond to rov_state 0 1 2 3
enum State
{
  FORWARD,
  TURN,
  RESET,
  STOP,
  
};


class Controller {
  public:
      Controller();

      // friend class UUVPID;

     UUVPID::UUVPID depth_controller {1, 0.001, 0.005, 0.01, 0.5};
     UUVPID::UUVPID distance_controller {1, 0.001, 0.005, 0.01, 0.5};
     UUVPID::UUVPID angle_controller {0.01, 0.00001, 0.00005, 0.01, 0.1};
     UUVPID::UUVPID yaw_controller {0.01, 0.00001, 0.00005, 0.01, 0.2};

      void run();
      
      void uuv_depth_callback(const nav_msgs::Odometry msg);
      
      void uuv_yaw_callback(const sensor_msgs::Imu msg);
      
      double uuv_normalize_angle(double theta);
    
      void right_lidar_callback(const sensor_msgs::LaserScan& lidar_info);

      void front_lidar_callback(const sensor_msgs::LaserScan& lidar_info);

      void current_callback(const geometry_msgs::Wrench& current_info);

      double depth_pid_control(double KP, double KI ,double KD);

      double distance_pid_control(double KP, double KI ,double KD);

      double angle_pid_control(double KP, double KI ,double KD);

      double get_delta_angle(double angle1, double angle2);

      double yaw_pid_control(double KP, double KI ,double KD);

  private:
      // ros::NodeHandle& node_handle_ ;
      ros::NodeHandle nh;
      ros::Publisher drive_pub;
      ros::Publisher state_pub;
      ros::Publisher kinematic_pub;
      ros::Publisher pose_pub;
      ros::Publisher traj_pub;
      ros::Publisher start_pub;
      ros::Subscriber scan_sub1;
      ros::Subscriber scan_sub2;
      ros::Subscriber depth_sub;
      ros::Subscriber imu_sub;
      ros::Subscriber current_sub;



      tf::Quaternion uuv_quat;
      double uuv_roll, uuv_pitch, uuv_yaw;//定义存储r\p\y的容器
      double right_distance;
      double front_distance = 10000;
      int stop_forward, yaw_reseted;
      double uuv_start_turn_time;
      double run_time_now;

      bool need_turn = false;
      int  count_turn  = 0;
      bool need_sink = false;
      int  sink_num   = 0;

      double uuv_depth;

      double desired_depth = -3;
      double desired_yaw   = 0;
      double desired_distance_right = 2.0;

      double error_depth = 0.0;
      double error_distance = 0.0;
      double error_angle = 0.0;
      double error_yaw = 0.0;

      double forward_speed = 1.0;

      double pid_linear_z = 0.0;
      double pid_linear_y = 0.0;
      double pid_angular_z = 0.0;

      double pose_x = 0.0;
      double pose_y = 0.0;

      double slope_x = 3.8;
      double slope_y = 34.2;

      double lidar_min = -0.502622;
      double lidar_max = 0.540009;
      double lidar_mid = 0.0;

      double right_angle = 0.0;
      double front_angle = 0.0;

      // int count = 0;
      // int count_2 = 0;

      double start_time;

      State uuv_state = FORWARD;
      geometry_msgs::Twist control_cmd;
      uuv_cage_controller::pid_kinematics_data kin;
      uuv_cage_controller::pose_data pose;
      uuv_cage_controller::trajectory_pose_data traj;

}; 

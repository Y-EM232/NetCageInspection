#pragma once

#include "iostream"
#include "fstream"
#include "vector"
#include "string"
#include <unordered_map>
#include "ros/ros.h"
#include <yaml-cpp/yaml.h>
#include <geometry_msgs/Pose2D.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include "tf/transform_datatypes.h"
#include <sensor_msgs/LaserScan.h>

using namespace std;

#define toStr(x) #x

// enum state
// {
//     FORWARD,
//     TURN,
//     RESET,
//     STOP,
// }

struct fuzzyrule
{
    // set initial move/rotate kpid of 6 dimensions
    // size of kpid_move && kpid_rotate is 3*6, means kp/i/d*dimensions
    std::vector<std::vector<double>> kpid_move = std::vector<std::vector<double>>(3, std::vector<double>(6, 0.));
    std::vector<std::vector<double>> kpid_rotate = std::vector<std::vector<double>>(3, std::vector<double>(6, 0.));

    // set range_set: could adjust erange && ecrange overall in each kp/i/d conveniently
    // size of range_set is 2*3, means erange/ecrange*k/i/d
    std::vector<std::vector<double>> range_set = std::vector<std::vector<double>>(2, std::vector<double>(3, 0.));

    // set e range && ec range
    // size of erange && ecrange is 6*7*3, means dimensions*rangeSegment*kp/i/d
    std::vector<std::vector<std::vector<double>>> erange = std::vector<std::vector<std::vector<double>>>(6, std::vector<std::vector<double>>(7, std::vector<double>(3, 0.)));
    std::vector<std::vector<std::vector<double>>> ecrange = std::vector<std::vector<std::vector<double>>>(6, std::vector<std::vector<double>>(7, std::vector<double>(3, 0.)));

    // set deltaset: could adjust each kp/i/d_set overrall conveniently
    // size of deltaset is 3, means kp/i/d_set
    std::vector<double> delta_set = std::vector<double>(3, 0.);

    // set kpid_set
    // size of kpid_set is 6*7*3, means dimensions*delta_range*kp/i/d
    std::vector<std::vector<std::vector<double>>> kpid_set = std::vector<std::vector<std::vector<double>>>(6, std::vector<std::vector<double>>(7, std::vector<double>(3, 0.)));

    // set delta_kpid
    // size of delta_kpid is 7*7*6*3, means erange*ecrange*dimensions*kp/i/d
    std::vector<std::vector<std::vector<std::vector<double>>>> delta_kpid = std::vector<std::vector<std::vector<std::vector<double>>>>(7, std::vector<std::vector<std::vector<double>>>(7, std::vector<std::vector<double>>(6, std::vector<double>(3, 0.))));
};

struct controller_param
{
    // max position bias to be multied in ki
    int indmax;
    // the max force that thrusters could give
    double thruster_max;
    // the max force change rate of thrusters
    double Fchangerate;
};

class Fuzzypid_Controller
{
private:
    // set fuzzy rule && related controller param
    fuzzyrule rule;
    controller_param param;

    // sub && pub
    ros::NodeHandle nh;
    ros::Publisher drive_pub;
    ros::Subscriber scan_sub1;
    ros::Subscriber scan_sub2;
    ros::Subscriber depth_sub;
    ros::Subscriber imu_sub;

    // initialize record of last pe
    double pe_pre;
    // initialize record position in ie vector
    int indie;
    // present sum of ie
    double ie_sum;
    // de in last control period
    double de_pre;
    // vector ie to record pe in a range of time
    std::vector<double> ie;

    Fuzzypid_Controller(ros::NodeHandle &_nh);

    void LoadParams(ros::NodeHandle &_nh);

    void LoadNode(ros::NodeHandle &_nh);

    void right_lidar_callback(const sensor_msgs::LaserScan& lidar_info);

    void front_lidar_callback(const sensor_msgs::LaserScan& lidar_info);

    void uuv_depth_callback(const nav_msgs::Odometry msg);

    void uuv_yaw_callback(const sensor_msgs::Imu msg);

public:
    std::vector<double> ControlFuzzypid();
};
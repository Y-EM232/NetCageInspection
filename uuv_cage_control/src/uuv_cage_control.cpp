
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float64.h>
#include <vector>
#include "math.h"
#include <iostream>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Pose2D.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include "tf/transform_datatypes.h"
#define DESIRED_DISTANCE_RIGHT 2
#define PI 3.1415927

using namespace std;


enum State
{
  FORWARD,
  TURN,
  RESET,
  STOP,
  
};



class Controller {
public:
    Controller() {
        //1、发布与订阅的话题
        cout << "start uuv cage control" <<endl;


        drive_pub = nh.advertise<geometry_msgs::Twist>("/rexrov/cmd_vel", 1000);
        scan_sub1 = nh.subscribe("rexrov/right_kinect/depth_scan", 1000, &Controller::right_lidar_callback, this);
        scan_sub2 = nh.subscribe("rexrov/front_kinect/depth_scan", 1000, &Controller::front_lidar_callback, this);
        depth_sub = nh.subscribe("rexrov/pose_gt", 1000 , &Controller::uuv_depth_callback, this);
        imu_sub = nh.subscribe("rexrov/imu", 1000 , &Controller::uuv_yaw_callback, this);


    }

    void run()
    { 
        cout << " uuv_state = " << uuv_state << endl;

        if(uuv_state == STOP)
        {
            return;
        }
       
        

        run_time_now = ros::Time::now().toSec();

        pid_linear_z = Controller::depth_pid_control(1, 0.001, 0.005);
        control_cmd.linear.z = pid_linear_z;   
        if (uuv_state == FORWARD)
        {
            // cout << "uuv forward " <<endl;
            pid_linear_y = Controller::distance_pid_control(1, 0.001, 0.005);
            pid_angular_z = Controller::angle_pid_control(0.01, 0.00001, 0.00005);

            control_cmd.linear.x = forward_speed;
            control_cmd.linear.y = pid_linear_y;
            control_cmd.angular.z = pid_angular_z;

            // cout << "control_cmd.linear.x = " << control_cmd.linear.x <<endl;
            // cout << "control_cmd.linear.y = " << control_cmd.linear.y <<endl;
            // cout << "control_cmd.angular.z = " << control_cmd.angular.z <<endl;
            drive_pub.publish(control_cmd);

        }
        if(uuv_state == RESET)
        {
            
            pid_angular_z = Controller::imu_pid_control(0.01, 0.00001, 0.00005);
            control_cmd.linear.x = 0;
            control_cmd.linear.y = -0.3;
            control_cmd.angular.z = pid_angular_z;

            drive_pub.publish(control_cmd);

        }

        if(uuv_state == TURN)
        {
            cout << "uuv turn " <<endl;
            cout << "desired_yaw =  "<< desired_yaw <<endl;
            cout << "error_imu = " << error_imu <<endl;
            if (fabs(error_imu) > 1)
            {
                pid_angular_z = Controller::imu_pid_control(0.01, 0.00001, 0.00005);
                control_cmd.linear.x = 0;
                control_cmd.linear.y = 0;
                control_cmd.angular.z = pid_angular_z;
                drive_pub.publish(control_cmd);
                cout << "control_cmd.angular.z = " << control_cmd.angular.z <<endl;

            }
            else{
                cout << " okkkkkkkkkkkkkkk = " << uuv_state << endl;
                uuv_state = FORWARD;
                count_turn =  count_turn + 1;
                if (count_turn == 4)
                {
                    count_turn = 0;
                    desired_depth = desired_depth - 4;

                    cout << "count_turn = " << count_turn << endl;
                    cout << "desired_depth = " << desired_depth << endl;


                     if ( desired_depth < - 24)
                    {
                        uuv_state = STOP;
                        cout << " finsh mission "  << endl;
                    }
                }

            }

        }

    }

    void uuv_depth_callback(const nav_msgs::Odometry msg)
    {
        
        uuv_depth = msg.pose.pose.position.z;

        error_depth = desired_depth - uuv_depth;


    }

        void uuv_yaw_callback(const sensor_msgs::Imu msg)
    {

        tf::quaternionMsgToTF(msg.orientation, uuv_quat);
        
        tf::Matrix3x3(uuv_quat).getRPY(uuv_roll, uuv_pitch, uuv_yaw);//进行转换
        uuv_yaw = uuv_yaw * 180 / PI;
        
        error_imu = uuv_normalize_angle(desired_yaw - uuv_yaw);

        // cout << "uuv_yaw = " << uuv_yaw  << endl;

        // cout << "error_imu = " << error_imu  << endl;


    }

    double uuv_normalize_angle(double theta)
    {
        if (theta < -180.0) 
        {
            theta += 360.0;
        }
        else if (theta > 180.0) 
        {
            theta -= 360.0;
        }
        return theta;

    }

    

    void right_lidar_callback(const sensor_msgs::LaserScan& lidar_info) {

        // cout << "right"  << endl;

        std::vector<float> ranges = lidar_info.ranges;
        int first_idx = 0;
        int end_idx = ranges.size() -1 ;

        for(int i= 0; i<ranges.size() ; i++ )
        {
            if (std::isnan(ranges[first_idx]) || ranges[first_idx] < 1.5)
            {
                first_idx = first_idx + 1;
            }
            else{
                break;
            }
        }

        for(int i= 0; i<ranges.size() ; i++ )
        { 
            if (std::isnan(ranges[end_idx]) || ranges[end_idx] < 1.5)
            {
                end_idx = end_idx -1;
            }
            else{
                break;
            }
        }
        float a_range = ranges[end_idx];
        float b_range = ranges[first_idx];
        float a_angle = end_idx * lidar_info.angle_increment + lidar_info.angle_min;
        float b_angle = first_idx * lidar_info.angle_increment  + lidar_info.angle_min;
        double x1 = a_range*cos(a_angle); double y1 = a_range*sin(a_angle);
        double x2 = b_range*cos(b_angle); double y2 = b_range*sin(b_angle);
        right_distance = fabs((x2-x1)*y1-x1*(y2-y1)) / sqrt(pow((x2-x1),2) + pow((y2-y1),2));
        right_angle    = atan2( y1-y2, x1-x2 )* 180;
        error_distance = DESIRED_DISTANCE_RIGHT - right_distance;
        error_angle = atan2( y1-y2, x1-x2 )* 180 / PI - 90;

        if (std::isnan(error_distance))
        {
            error_distance = 0;
        }

        if (std::isnan(error_angle))
        {
            error_angle = 0;
        }

        cout << "right_distance = " << right_distance <<endl; 


        if (uuv_state == FORWARD && (std::isnan(right_distance) || right_distance > 8 ))
        {
            uuv_state = RESET;

        }

        if (uuv_state == RESET &&  right_distance < 5 )
        {
            cout << "change state to forward"  <<endl; 

            uuv_state = FORWARD;

        }

    }

    void front_lidar_callback(const sensor_msgs::LaserScan& lidar_info) {

        // cout << "front" << endl;

        std::vector<float> ranges = lidar_info.ranges;
        int end_idx = ranges.size() /2 ;

        for(int i= 0; i<ranges.size() ; i++ )
        { 
            if (std::isnan(ranges[end_idx]) || ranges[end_idx] < 1.5)
            {
                end_idx = end_idx -1;
            }
            else{
                break;
            }

        }
        float a_range = ranges[end_idx];
       
        double front_distance = a_range; 
        // cout << "front distance = " << front_distance <<endl;

        if (std::isnan(front_distance))
        {
            front_distance = 10;
        }

        if (uuv_state == FORWARD && front_distance > 1.3 && front_distance < 3 )
        {
            uuv_state = TURN;
            desired_yaw = uuv_normalize_angle(desired_yaw + 90);
            uuv_start_turn_time = ros::Time::now().toSec();
        }
        
    }

    double depth_pid_control(double KP, double KI ,double KD) {

        double linear_z;
        double tmoment = ros::Time::now().toSec();
        del_time_depth = tmoment - prev_tmoment_depth;   //当前时刻-上一个时刻 = 间隔时刻
        integral_depth += prev_error_depth * del_time_depth;   //对误差积分，也就是误差的无限和  积分=积分+累计误差
        linear_z = (KP * error_depth + KD * (error_depth - prev_error_depth) / del_time_depth + KI * integral_depth);
        prev_tmoment_depth = tmoment;    //时间的迭代
        if (fabs(linear_z) > 0.5)
        {
            linear_z = 0.5 * linear_z / fabs(linear_z);
        }
        if (fabs(linear_z) < 0.01)
        {
            linear_z = 0;
        }
        return linear_z;

    }


    double distance_pid_control(double KP, double KI ,double KD) {

        double linear_y;
        double tmoment = ros::Time::now().toSec();
        del_time_distance = tmoment - prev_tmoment_distance;   //当前时刻-上一个时刻 = 间隔时刻
        integral_distance += prev_error_distance * del_time_distance;   //对误差积分，也就是误差的无限和  积分=积分+累计误差
        linear_y = (KP * error_distance + KD * (error_distance - prev_error_distance) / del_time_distance + KI * integral_distance);
        prev_tmoment_distance = tmoment;    //时间的迭代
        if (fabs(linear_y) > 0.5)
        {
            linear_y = 0.5 * linear_y / fabs(linear_y);
        }
        if (fabs(linear_y) < 0.01)
        {
            linear_y = 0;
        }
        return linear_y;

    }

    double angle_pid_control(double KP, double KI ,double KD) {


        double angular_z;
        double tmoment = ros::Time::now().toSec();
        del_time_angle = tmoment - prev_tmoment_angle;   //当前时刻-上一个时刻 = 间隔时刻
        integral_angle += prev_error_angle * del_time_angle;   //对误差积分，也就是误差的无限和  积分=积分+累计误差
        angular_z = (KP * error_angle + KD * (error_angle - prev_error_angle) / del_time_angle + KI * integral_angle);
        prev_tmoment_angle = tmoment;    //时间的迭代
        if (fabs(angular_z) > 0.1)
        {
            angular_z = 0.1 * angular_z / fabs(angular_z);
        }
        if (fabs(angular_z) < 0.01)
        {
            angular_z = 0;
        }
        return angular_z;
    }


    double imu_pid_control(double KP, double KI ,double KD) {


        double angular_z;
        double tmoment = ros::Time::now().toSec();
        del_time_imu = tmoment - prev_tmoment_imu;   //当前时刻-上一个时刻 = 间隔时刻
        integral_imu += prev_error_imu * del_time_imu;   //对误差积分，也就是误差的无限和  积分=积分+累计误差
        angular_z = (KP * error_imu + KD * (error_imu - prev_error_imu) / del_time_imu + KI * integral_imu);
        prev_tmoment_imu = tmoment;    //时间的迭代
        if (fabs(angular_z) > 0.2)
        {
            angular_z = 0.2 * angular_z / fabs(angular_z);
        }
        if (fabs(angular_z) < 0.01)
        {
            angular_z = 0;
        }
        return angular_z;
    }

private:
    // ros::NodeHandle& node_handle_ ;
    ros::NodeHandle nh;
    ros::Publisher drive_pub;
    ros::Subscriber scan_sub1;
    ros::Subscriber scan_sub2;
    ros::Subscriber depth_sub;
    ros::Subscriber imu_sub;


    tf::Quaternion uuv_quat;
    double uuv_roll, uuv_pitch, uuv_yaw;//定义存储r\p\y的容器

    double uuv_start_turn_time;
    double run_time_now;

    bool need_turn = false;
    int  count_turn  = 0;
    bool need_sink = false;
    int  sink_num   = 0;

    double uuv_depth;

    double desired_depth = -3;
    double desired_yaw   = 0;


    double prev_error_depth = 0.0;    //前一个误差
    double prev_tmoment_depth = ros::Time::now().toSec();    //当前时间，单位秒s
    double error_depth = 0.0;
    double integral_depth = 0.0;
    double del_time_depth = 0.0;

    double prev_error_distance = 0.0;    //前一个误差
    double prev_tmoment_distance = ros::Time::now().toSec();    //当前时间，单位秒s
    double error_distance = 0.0;
    double integral_distance = 0.0;
    double del_time_distance = 0.0;
    double right_distance;
    double right_angle;

    double prev_error_angle = 0.0;    //前一个误差
    double prev_tmoment_angle = ros::Time::now().toSec();    //当前时间，单位秒s
    double error_angle = 0.0;
    double integral_angle = 0.0;
    double del_time_angle = 0.0;


    double prev_error_imu = 0.0;    //前一个误差
    double prev_tmoment_imu = ros::Time::now().toSec();    //当前时间，单位秒s
    double error_imu = 0.0;
    double integral_imu = 0.0;
    double del_time_imu = 0.0;





    double forward_speed = 0.5;

    double pid_linear_z = 0.0;
    double pid_linear_y = 0.0;
    double pid_angular_z = 0.0;


    State uuv_state = FORWARD;
    geometry_msgs::Twist control_cmd;

}; 

int main(int argc, char** argv) {

    ros::init(argc, argv, "uuv_cage_control");
    ros::NodeHandle nodeHandle("~");
    ros::Rate loop_rate(10); 
    Controller controller;
    

    while(ros::ok()) {
        
        controller.run();
        ros::spinOnce();
        loop_rate.sleep();    
        
    }
    return 0;
}

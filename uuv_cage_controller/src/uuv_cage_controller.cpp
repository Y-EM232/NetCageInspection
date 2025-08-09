#include "uuv_cage_pid_controller/uuv_cage_controller.h"



Controller::Controller() {

        cout << " start uuv cage control" <<endl;

        drive_pub = nh.advertise<geometry_msgs::Twist>("/rexrov/cmd_vel", 1000);
        state_pub = nh.advertise<std_msgs::Int32>("/rexrov/rov_state",1000);
        kinematic_pub = nh.advertise<uuv_cage_controller::pid_kinematics_data>("/memory/kin_data", 1000);
        pose_pub = nh.advertise<uuv_cage_controller::pose_data>("/memory/pose_data", 1000);
        traj_pub = nh.advertise<uuv_cage_controller::trajectory_pose_data>("/memory/traj_data", 1000);
        start_pub = nh.advertise<std_msgs::Bool>("/rexrov/start_run", 100);
        scan_sub1 = nh.subscribe("rexrov/right_kinect/depth_scan", 1000, &Controller::right_lidar_callback, this);
        scan_sub2 = nh.subscribe("rexrov/front_kinect/depth_scan", 1000, &Controller::front_lidar_callback, this);
        depth_sub = nh.subscribe("rexrov/pose_gt", 1000 , &Controller::uuv_depth_callback, this);
        imu_sub = nh.subscribe("rexrov/imu", 1000 , &Controller::uuv_yaw_callback, this);
        current_sub = nh.subscribe("/rexrov/current", 1, &Controller::current_callback, this);

        lidar_mid = (lidar_max + lidar_min) / 2;
        stop_forward = 0;
        yaw_reseted = 0;

        traj.annulus = 1;
        traj.turn = count_turn + 1;

        start_time = ros::Time::now().toSec();

        geometry_msgs::Vector3 force, torque;
        force.x = 0.0;
        force.y = 0.0;
        force.z = 0.0;
        torque.x = 0.0;
        torque.y = 0.0;
        torque.z = 0.0;
        pose.force = force;
        pose.torque = torque;
        
    }

void Controller::run()
{ 
    // count += 1;

    cout << " uuv_state = " << uuv_state << endl;

    std_msgs::Bool start;
    start.data = true;
    start_pub.publish(start);

    if(uuv_state == STOP)
    {
       cout << " finsh mission "  << endl;
      return;
    }
    
    run_time_now = ros::Time::now().toSec();

    // depth controller
    pid_linear_z = depth_controller.getoutput(error_depth);

    control_cmd.linear.z = pid_linear_z;   
    // if FORWARD, vx = forward_speed, control vy and wz
    if (uuv_state == FORWARD)
    {
        if (stop_forward == 0) {
            control_cmd.linear.x = forward_speed;
        }
        else {
            control_cmd.linear.x = 0;
        }
        pid_linear_y = distance_controller.getoutput(error_distance);
        pid_angular_z = angle_controller.getoutput(error_angle);

        control_cmd.linear.y = pid_linear_y;
        control_cmd.angular.z = pid_angular_z;

        drive_pub.publish(control_cmd);
        std_msgs::Int32 state_pub_;
        state_pub_.data = 0;
        state_pub.publish(state_pub_);
        kin.TimeStamp = ros::Time::now().toSec() - start_time;
        kinematic_pub.publish(kin);
        pose_pub.publish(pose);
        traj_pub.publish(traj);

    }
    // if RESET, control vy and wz
    if(uuv_state == RESET)
    {
        if (yaw_reseted == 0) {
            pid_angular_z = yaw_controller.getoutput(error_yaw);
            if (front_distance < 0.1) {
                control_cmd.linear.x = -0.3;
            }
            else {
                control_cmd.linear.x = 0;
            }
            control_cmd.linear.y = -0;
        }
        else {
            if (right_distance < 0){
                pid_angular_z = yaw_controller.getoutput(error_yaw);
                control_cmd.linear.x = 0;
                control_cmd.linear.y = -0.7;
            }
            else {
                pid_angular_z = yaw_controller.getoutput(error_yaw);
                control_cmd.linear.x = 0;
                control_cmd.linear.y = 0.7;
            }
        }

        // pid_angular_z = yaw_controller.getoutput(error_yaw);
        // control_cmd.linear.x = 0;
        // control_cmd.linear.y = -0.7;
        
        control_cmd.angular.z = pid_angular_z;

        drive_pub.publish(control_cmd);
        std_msgs::Int32 state_pub_;
        state_pub_.data = 2;
        state_pub.publish(state_pub_);
        kin.TimeStamp = ros::Time::now().toSec() - start_time;
        kinematic_pub.publish(kin);
        pose_pub.publish(pose);

    }
    // if TURN, vx = 0, control wz
    if(uuv_state == TURN)
    {
        cout << "uuv turn " <<endl;
        cout << "desired_yaw =  "<< desired_yaw <<endl;
        cout << "error_yaw = " << error_yaw <<endl;
        if (fabs(error_yaw) > 1)
        {

            pid_angular_z = yaw_controller.getoutput(error_yaw);
            control_cmd.linear.x = 0;
            control_cmd.linear.y = 0;
            control_cmd.angular.z = pid_angular_z;

            drive_pub.publish(control_cmd);
            std_msgs::Int32 state_pub_;
            state_pub_.data = 1;
            state_pub.publish(state_pub_);
            kin.TimeStamp = ros::Time::now().toSec() - start_time;
            kinematic_pub.publish(kin);
            pose_pub.publish(pose);
            cout << "control_cmd.angular.z = " << control_cmd.angular.z <<endl;

        }
        else{
            ROS_WARN("Change uuv_state from TURN to FORWARD!");
            uuv_state = FORWARD;
            count_turn =  count_turn + 1;
            traj.turn = count_turn + 1;
            if (count_turn == 4)
            {
                count_turn = 0;
                traj.turn = count_turn + 1;
                traj.annulus += 1;
                desired_depth = desired_depth - 4;

                cout << "count_turn = " << count_turn << endl;
                cout << "desired_depth = " << desired_depth << endl;


                if ( desired_depth < - 24)
                {
                    ROS_WARN("Change uuv_state from TURN to STOP!");
                    uuv_state = STOP;
                    std_msgs::Int32 state_pub_;
                    state_pub_.data = 1;
                    state_pub.publish(state_pub_);
                    // cout << " finsh mission "  << endl;
                    ROS_FATAL("FINISH MISSION!");
                }
            }

        }

    }

}

void Controller::uuv_depth_callback(const nav_msgs::Odometry msg)
{
    
    uuv_depth = msg.pose.pose.position.z;
    //get error of depth
    error_depth = desired_depth - uuv_depth;

    kin.target_depth = desired_depth;
    kin.real_depth = uuv_depth;
    kin.error_depth = error_depth;

    pose.x = msg.pose.pose.position.x;
    pose.y = msg.pose.pose.position.y;
    pose.z = uuv_depth;
    pose.TimeStamp = ros::Time::now().toSec() - start_time;

    traj.z = desired_depth;
}

void Controller::uuv_yaw_callback(const sensor_msgs::Imu msg)
{

    tf::quaternionMsgToTF(msg.orientation, uuv_quat);
    
    tf::Matrix3x3(uuv_quat).getRPY(uuv_roll, uuv_pitch, uuv_yaw);//进行转换
    // ROS_WARN("uuv_yaw = %d", uuv_yaw);
    uuv_yaw = uuv_yaw * 180 / PI;
    
    // get error of imu yaw
    error_yaw = uuv_normalize_angle(desired_yaw - uuv_yaw);

    if (uuv_state == RESET && error_yaw < 15) {
        yaw_reseted = 1;
    }

    kin.target_yaw = desired_yaw;
    if (uuv_yaw >= -180 && uuv_yaw < -175) {
        kin.real_yaw = uuv_yaw + 360;
    }
    else {
        kin.real_yaw = uuv_yaw;
    }
    kin.error_yaw = error_yaw;

}

// make angle to -180 ~ 180
double Controller::uuv_normalize_angle(double theta)
{
    if (theta <= -180.0) 
    {
        theta += 360.0;
    }
    else if (theta > 180.0) 
    {
        theta -= 360.0;
    }
    return theta;

}



void Controller::right_lidar_callback(const sensor_msgs::LaserScan& lidar_info) 
{
    std::vector<float> ranges = lidar_info.ranges;
    std::vector<float> ranges_filtered;
    std::vector<float> index_filtered;
    int first_idx = 0;
    int end_idx = ranges.size() - 1;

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

    if (first_idx > end_idx) {
        if (right_distance < 2) {
            right_distance = -1;
        }
        else {
            right_distance = 1000000;
        }
        right_angle = sqrt(-1);
        error_distance = sqrt(-1);
        error_angle = sqrt(-1);
    }
    else {
        float a_range = ranges[end_idx];
        float b_range = ranges[first_idx];
        float a_angle = end_idx * lidar_info.angle_increment + lidar_info.angle_min;
        float b_angle = first_idx * lidar_info.angle_increment  + lidar_info.angle_min;
        double x1 = a_range*cos(a_angle); double y1 = a_range*sin(a_angle);
        double x2 = b_range*cos(b_angle); double y2 = b_range*sin(b_angle);
        right_distance = fabs((x2-x1)*y1-x1*(y2-y1)) / sqrt(pow((x2-x1),2) + pow((y2-y1),2));
        right_angle = atan((x2 - x1) / (y1 - y2)) * 180 / PI;
        cout << "right_angle_param = " << (x2 - x1) / (y1 - y2) << endl;
        // right_angle    = abs(atan2(x1 - x2, y2 - y1) * 180 / PI);
        if (fabs(right_angle) > 30 && right_distance < 1.5) {
            stop_forward = 1;
        }
        else {
            stop_forward = 0;
        }
        error_distance = desired_distance_right - right_distance;
        error_angle = atan2( y1-y2, x1-x2 )* 180 / PI - 90;
    }

    if (uuv_state == FORWARD && 
        (right_distance < 0 || right_distance > 8 || 
        front_distance < 0))
    {
        ROS_WARN("Change uuv_state from FORWARD TO RESET!");

        uuv_state = RESET;

    }
    else {
        if (uuv_state == RESET && right_distance < 5)
        {
            // cout << "change state to forward"  <<endl; 
            ROS_WARN("Change uuv_state from RESET to FORWARD!");
            yaw_reseted = 0;

            uuv_state = FORWARD;

        }
        else {
            cout << "right_angle = " << right_angle << endl;
        }
    }

    if (right_distance > 0 && right_distance < 8 )
    {
        kin.target_right_distance = desired_distance_right;
        kin.real_right_distance = right_distance;
        kin.error_right_distance = error_distance;
        kin.error_right_angle = error_angle;

        double error_distance_ = error_distance - error_depth / slope_y * slope_x;
        traj.x = pose.x - error_distance_ * sin(desired_yaw);
        traj.y = pose.y + error_distance_ * cos(desired_yaw);
    }
    else {
        kin.target_right_distance = desired_distance_right;
        kin.real_right_distance = sqrt(-1);
        kin.error_right_distance = sqrt(-1);
        kin.error_right_angle = sqrt(-1);
    }

}

void Controller::front_lidar_callback(const sensor_msgs::LaserScan& lidar_info) {

    // cout << "front" << endl;

    std::vector<float> ranges = lidar_info.ranges;

    int first_idx = 0;
    int end_idx = ranges.size() - 1;

    for (int i = 0; i < ranges.size(); i++) {
        if (std::isnan(ranges[first_idx]) || ranges[first_idx] < 1.5) {
            first_idx += 1;
        }
        else {
            break;
        }
    }
    for (int i = 0; i < ranges.size(); i++) {
        if (std::isnan(ranges[end_idx]) || ranges[end_idx] < 1.5) {
            end_idx -= 1;
        }
        else {
            break;
        }
    }

    if (first_idx >= end_idx) {
        if (front_distance < 3) {
            front_distance = -1;
        }
        else {
            front_distance = 1000000;
        }
        front_angle = sqrt(-1);
    }
    else {
        double a_range = ranges[end_idx];
        double b_range = ranges[first_idx];
        float a_angle = end_idx * lidar_info.angle_increment + lidar_info.angle_min;
        float b_angle = first_idx * lidar_info.angle_increment  + lidar_info.angle_min;
        double x1 = a_range*cos(a_angle); double y1 = a_range*sin(a_angle);
        double x2 = b_range*cos(b_angle); double y2 = b_range*sin(b_angle);

        front_angle = atan((x2 - x1) / (y1 - y2)) * 180 / PI;
        front_distance = fabs((x2-x1)*y1-x1*(y2-y1)) / sqrt(pow((x2-x1),2) + pow((y2-y1),2));
        double delta_angle = get_delta_angle(front_angle, right_angle);

        if (!std::isnan(right_angle) && !std::isnan(front_angle) && delta_angle <= 20) {
            if (uuv_state == FORWARD && front_distance > 4 && front_distance < 8) {
                ROS_WARN("Change uuv_state from FROWARD to TURN!");
                uuv_state = TURN;
                desired_yaw = uuv_normalize_angle(desired_yaw + 90);
                uuv_start_turn_time = ros::Time::now().toSec();
            }
        }
    }
    
}

void Controller::current_callback(const geometry_msgs::Wrench& current_info) {
    pose.force = current_info.force;
    pose.torque = current_info.torque;
}

double Controller::get_delta_angle(double angle1, double angle2) {
    double temp1, temp2;
    temp1 = fabs(angle1 - angle2);
    temp2 = 180 - temp1;
    if (temp1 > temp2) {
        return temp2;
    }
    else {
        return temp1;
    }
}


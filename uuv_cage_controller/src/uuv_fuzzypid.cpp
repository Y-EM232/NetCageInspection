#include "uuv_cage_fuzzypid_controller/uuv_fuzzypid.h"

void Fuzzypid_Controller::LoadParams(ros::NodeHandle &_nh)
{
    fuzzyrule &rules = std::ref(this->rule);
    controller_param &params = std::ref(this->param);
    bool isruleloaded = 1;
    bool isparamloaded = 1;
    std::vector<double> kpid_move, kpid_rotate;
    std::vector<double> range_set;
    std::vector<double> kp_erange, ki_erange, kd_erange;
    std::vector<double> kp_ecrange, ki_ecrange, kd_ecrange;
    std::vector<double> kp_set, ki_set, kd_set;
    std::vector<std::string> delta_kp, delta_ki, delta_kd;
    std::vector<std::vector<std::string>> delta_kpid_str = std::vector<std::vector<std::string>>(3, std::vector<std::string>(49, "-"));

    // set kpid_move && kpid_rotate
    if (_nh.param("fuzzy_pid/kpid_move", kpid_move, std::vector<double>()))
    {
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; i < 6; j++)
                rules.kpid_move[i][j] = kpid_move[6 * i + j];
        }
    }
    else
    {
        isruleloaded = 0;
        ROS_WARN("Fail to load kpid_move!");
    }
    if (_nh.param("fuzzy_pid/kp_rotate", kpid_rotate, std::vector<double>()))
    {
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; i < 6; j++)
                rules.kpid_rotate[i][j] = kpid_rotate[6 * i + j];
        }
    }
    else
    {
        isruleloaded = 0;
        ROS_WARN("Fail to load kpid_rotate!");
    }

    // set range_set
    if (_nh.param("fuzzy_pid/range_set", range_set, std::vector<double>()))
    {
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 3; j++)
                rules.range_set[i][j] = range_set[3 * i + j];
        }
    }
    else
    {
        isruleloaded = 0;
        ROS_WARN("Fail to load range_set!");
    }

    // set erange && ecrange && range_set
    if (_nh.param("fuzzy_pid/kp_erange", kp_erange, std::vector<double>()) &&
        _nh.param("fuzzy_pid/ki_erange", ki_erange, std::vector<double>()) &&
        _nh.param("fuzzy_pid/kd_erange", kd_erange, std::vector<double>()))
    {
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 7; j++)
            {
                rules.erange[i][j][0] = kp_erange[7 * i + j] * rules.range_set[0][0];
                rules.erange[i][j][1] = ki_erange[7 * i + j] * rules.range_set[0][1];
                rules.erange[i][j][2] = kd_erange[7 * i + j] * rules.range_set[0][2];
            }
        }
    }
    else
    {
        isruleloaded = 0;
        ROS_WARN("Fail to load erange!");
    }
    if (_nh.param("fuzzy_pid/kp_ecrange", kp_ecrange, std::vector<double>()) &&
        _nh.param("fuzzy_pid/ki_ecrange", ki_ecrange, std::vector<double>()) &&
        _nh.param("fuzzy_pid/kd_ecrange", kd_ecrange, std::vector<double>()))
    {
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 7; j++)
            {
                rules.ecrange[i][j][0] = kp_ecrange[7 * i + j] * rules.range_set[1][0];
                rules.ecrange[i][j][1] = ki_ecrange[7 * i + j] * rules.range_set[1][1];
                rules.ecrange[i][j][2] = kd_ecrange[7 * i + j] * rules.range_set[1][2];
            }
        }
    }
    else
    {
        isruleloaded = 0;
        ROS_WARN("Fail to load ecrange!");
    }

    // set delta_set
    if (!_nh.param("fuzzy_pid/delta_set", rules.delta_set, std::vector<double>()))
    {
        isruleloaded = 0;
        ROS_WARN("Fail to load delta_set");
    }

    // set kpid_set
    if (_nh.param("fuzzy_pid/kp_set", kp_set, std::vector<double>()) &&
        _nh.param("fuzzy_pid/ki_set", ki_set, std::vector<double>()) &&
        _nh.param("fuzzy_pid/kd_set", kd_set, std::vector<double>()))
    {
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 7; j++)
            {
                rules.kpid_set[i][j][0] = kp_set[7 * i + j] * rules.delta_set[0];
                rules.kpid_set[i][j][1] = ki_set[7 * i + j] * rules.delta_set[1];
                rules.kpid_set[i][j][2] = kd_set[7 * i + j] * rules.delta_set[2];
            }
        }
    }
    else
    {
        isruleloaded = 0;
        ROS_WARN("Fail to load kpid_set!");
    }

    // set delta_kpid
    if (_nh.param("fuzzy_pid/delta_kp", delta_kp, std::vector<std::string>()) &&
        _nh.param("fuzzy_pid/delta_ki", delta_kp, std::vector<std::string>()) &&
        _nh.param("fuzzy_pid/delta_kd", delta_kp, std::vector<std::string>()))
    {
        for (int i = 0; i < 49; i++)
        {
            delta_kpid_str[0][i] = delta_kp[i];
            delta_kpid_str[1][i] = delta_ki[i];
            delta_kpid_str[2][i] = delta_kd[i];
        }
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                std::unordered_map<std::string, double> string2double = {
                    {"nb", rules.kpid_set[i][0][j]},
                    {"nm", rules.kpid_set[i][1][j]},
                    {"ns", rules.kpid_set[i][2][j]},
                    {"zo", rules.kpid_set[i][3][j]},
                    {"ps", rules.kpid_set[i][4][j]},
                    {"pm", rules.kpid_set[i][5][j]},
                    {"pb", rules.kpid_set[i][6][j]}};
                for (int m = 0; m < 7; m++)
                {
                    for (int n = 0; n < 7; n++)
                        rules.delta_kpid[m][n][i][j] = string2double[delta_kpid_str[j][7 * m + n]];
                }
            }
        }
    }
    else
    {
        isruleloaded = 0;
        ROS_WARN("Fail to load delta_kpid!");
    }

    // set param
    if (!_nh.param("controller_param/indmax", params.indmax, 1000))
    {
        ROS_WARN("Fail to load indmax!");
        isparamloaded = 0;
    }
    if (!_nh.param("controller_param/thruster_max", params.thruster_max, 30.))
    {
        ROS_WARN("Fail to load thruster_max!");
        isparamloaded = 0;
    }
    if (!_nh.param("controller_param/Fchangerate", params.Fchangerate, 100.))
    {
        ROS_WARN("Fail to load Fchangerate!");
        isparamloaded = 0;
    }

    if (!isruleloaded)
        ROS_FATAL("Fail to load fuzzy rule!");
    if (!isparamloaded)
        ROS_WARN("Fail to load controller params!");
}

void Fuzzypid_Controller::LoadNode(ros::NodeHandle &_nh)
{
    nh = _nh;
    std::string drive_pub_, scan_sub1_, scan_sub2_, depth_sub_, imu_sub_;
    _nh.param<std::string>("topic/drive_pub", drive_pub_, "/rexrov/cmd_vel");
    _nh.param<std::string>("topic/scan_sub1", scan_sub1_, "rexrov/right_kinect/depth_scan");
    _nh.param<std::string>("topic/scan_sub2", scan_sub2_, "rexrov/front_kinect/depth_scan");
    _nh.param<std::string>("topic/depth_sub", depth_sub_, "rexrov/pose_gt");
    _nh.param<std::string>("topic/imu_sub", imu_sub_, "rexrov/imu");
    drive_pub = _nh.advertise<geometry_msgs::Twist>(drive_pub_, 1000);
    // scan_sub1 = _nh.subscribe(scan_sub1_, 1000, &Fuzzypid_Controller::right_lidar_callback, this);
    // scan_sub2 = _nh.subscribe(scan_sub2_, 1000, &Fuzzypid_Controller::front_lidar_callback, this);
    // depth_sub = _nh.subscribe(depth_sub_, 1000, &Fuzzypid_Controller::uuv_depth_callback, this);
    // imu_sub = _nh.subscribe(imu_sub_, 1000, &Fuzzypid_Controller::uuv_yaw_callback, this);
}

Fuzzypid_Controller::Fuzzypid_Controller(ros::NodeHandle &_nh)
{
    LoadParams(_nh);
    LoadNode(_nh);
    pe_pre = 0;
    indie = 0;
    ie_sum = 0;
    de_pre = 0.;
    ie = std::vector<double>(param.indmax, 0.);
}

// void Fuzzypid_Controller::uuv_depth_callback(const nav_msgs::Odometry msg)
// {
    
//     uuv_depth = msg.pose.pose.position.z;
//     //get error of depth
//     error_depth = desired_depth - uuv_depth;


// }

// void Fuzzypid_Controller::uuv_yaw_callback(const sensor_msgs::Imu msg)
// {

//     tf::quaternionMsgToTF(msg.orientation, uuv_quat);
    
//     tf::Matrix3x3(uuv_quat).getRPY(uuv_roll, uuv_pitch, uuv_yaw);//进行转换
//     uuv_yaw = uuv_yaw * 180 / PI;
    
//     // get error of imu yaw
//     error_yaw = uuv_normalize_angle(desired_yaw - uuv_yaw);


// }

// void Fuzzypid_Controller::right_lidar_callback(const sensor_msgs::LaserScan& lidar_info) 
// {
//     std::vector<float> ranges = lidar_info.ranges;
//     int first_idx = 0;
//     int end_idx = ranges.size() -1 ;

//     for(int i= 0; i<ranges.size() ; i++ )
//     {
//         if (std::isnan(ranges[first_idx]) || ranges[first_idx] < 1.5)
//         {
//             first_idx = first_idx + 1;
//         }
//         else{
//             break;
//         }
//     }

//     for(int i= 0; i<ranges.size() ; i++ )
//     { 
//         if (std::isnan(ranges[end_idx]) || ranges[end_idx] < 1.5)
//         {
//             end_idx = end_idx -1;
//         }
//         else{
//             break;
//         }
//     }
//     float a_range = ranges[end_idx];
//     float b_range = ranges[first_idx];
//     float a_angle = end_idx * lidar_info.angle_increment + lidar_info.angle_min;
//     float b_angle = first_idx * lidar_info.angle_increment  + lidar_info.angle_min;
//     double x1 = a_range*cos(a_angle); double y1 = a_range*sin(a_angle);
//     double x2 = b_range*cos(b_angle); double y2 = b_range*sin(b_angle);
//     right_distance = fabs((x2-x1)*y1-x1*(y2-y1)) / sqrt(pow((x2-x1),2) + pow((y2-y1),2));
//     right_angle    = atan2( y1-y2, x1-x2 )* 180;
//     error_distance = desired_distance_right - right_distance;
//     error_angle = atan2( y1-y2, x1-x2 )* 180 / PI - 90;

//     if (std::isnan(error_distance))
//     {
//         error_distance = 0;
//     }

//     if (std::isnan(error_angle))
//     {
//         error_angle = 0;
//     }

//     cout << "right_distance = " << right_distance <<endl; 

//     if (uuv_state == FORWARD && (std::isnan(right_distance) || right_distance > 8 ))
//     {
//         uuv_state = RESET;

//     }

//     if (uuv_state == RESET &&  right_distance < 5 )
//     {
//         cout << "change state to forward"  <<endl; 

//         uuv_state = FORWARD;

//     }

// }

// void Fuzzypid_Controller::front_lidar_callback(const sensor_msgs::LaserScan& lidar_info) {

//     // cout << "front" << endl;

//     std::vector<float> ranges = lidar_info.ranges;
//     int end_idx = ranges.size() /2 ;

//     for(int i= 0; i<ranges.size() ; i++ )
//     { 
//         if (std::isnan(ranges[end_idx]) || ranges[end_idx] < 1.5)
//         {
//             end_idx = end_idx -1;
//         }
//         else{
//             break;
//         }

//     }
//     float a_range = ranges[end_idx];
    
//     double front_distance = a_range; 
//     // cout << "front distance = " << front_distance <<endl;

//     if (std::isnan(front_distance))
//     {
//         front_distance = 10;
//     }

//     if (uuv_state == FORWARD && front_distance > 1.3 && front_distance < 3 )
//     {
//         uuv_state = TURN;
//         desired_yaw = uuv_normalize_angle(desired_yaw + 90);
//         uuv_start_turn_time = ros::Time::now().toSec();
//     }
    
// }
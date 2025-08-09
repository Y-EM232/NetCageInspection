

#include <ros/ros.h>

#include "uuv_cage_pid_controller/uuv_cage_controller.h"


int main(int argc, char** argv) {

    ros::init(argc, argv, "uuv_cage_controller");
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
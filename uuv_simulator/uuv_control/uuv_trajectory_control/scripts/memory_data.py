#!/usr/bin/env python

import rospy
import os
import atexit
import time
import numpy as np
from std_msgs.msg import Bool
from uuv_trajectory_control.msg import pid_data as pid_control_data
from uuv_trajectory_control.msg import fuzzypid_data as fuzzypid_control_data
from uuv_cage_controller.msg import pid_kinematics_data as vel_pid_data
from uuv_cage_controller.msg import pose_data
from uuv_cage_controller.msg import trajectory_pose_data as traj_data

class DataMemory:
    def __init__(self):
        # Whether to write control data into files
        if rospy.has_param('~is_memory_control'):
            self.is_memory_control = rospy.get_param('~is_memory_control')
        else:
            rospy.logfatal('Fail to load is_memory_control')
            raise rospy.ROSException('Fail to load is_memory_control')
        # Whether to write expected trajectory data into files
        if rospy.has_param("~is_memory_traj"):
            self.is_memory_traj = rospy.get_param('~is_memory_traj')
        else:
            rospy.logfatal('Fail to load is_memory_traj')
            raise rospy.ROSException('Fail to load is_memory_traj')
        # Path to save file
        if rospy.has_param("~data_path"):
            self.memory_path = rospy.get_param("~data_path")
        else:
            rospy.logfatal('Fail to laod data_path in memory_data.py!')
            raise rospy.ROSException('Fail to laod data_path in memory_data.py!')

        self.count_start = 0
        
        self.memory_clock_start = rospy.Subscriber("/rexrov/start_run", Bool, self.memory_callback)

    def memory_callback(self, msg):
        start = msg.data
        if start and self.count_start == 0:
            self.count_start = 1
            self.start_memory()

    def start_memory(self):

        self.opened_files_total = []

        if self.is_memory_control:
            # Method of PID
            if rospy.has_param("~pidmethod"):
                self.pidmethod = rospy.get_param("~pidmethod")
            else:
                rospy.logfatal('Fail to laod pidmethod in memory_data.py!')
                raise rospy.ROSException('Fail to laod pidmethod in memory_data.py!')
            # Whether memory expected trajectory data
            self.opened_files = []
            # Write velocity pid data from package uuv_cage_controller
            self.MemoryVelPID()
            self.MemoryPose()
            # If method is pid
            if self.pidmethod == 0:
                self.MemoryPID()
            # If method is fuzzypid
            elif self.pidmethod == 1:
                self.MemoryFuzzyPID()
        else:
            rospy.loginfo("Not memory the data of the controller!")

        if self.is_memory_traj:
            rospy.logfatal('start to memory trajectory!')
            self.MemoryTraj()
        else:
            rospy.loginfo("Not memory the data of the Path!")

        # Close all files when node is killed
        atexit.register(self.close_files)
    
    def MemoryVelPID(self):
        self.check_folder(self.memory_path + "/vel_pid")
        self.file_path_vel = []
        self.file_path_vel.append(self.memory_path + "/vel_pid/target_right_distance.txt") # 0
        self.file_path_vel.append(self.memory_path + "/vel_pid/real_right_distance.txt") # 1
        self.file_path_vel.append(self.memory_path + "/vel_pid/error_right_distance.txt") # 2
        self.file_path_vel.append(self.memory_path + "/vel_pid/error_right_angle.txt") # 3
        self.file_path_vel.append(self.memory_path + "/vel_pid/target_yaw.txt") # 4
        self.file_path_vel.append(self.memory_path + "/vel_pid/real_yaw.txt") # 5
        self.file_path_vel.append(self.memory_path + "/vel_pid/error_yaw.txt") # 6
        self.file_path_vel.append(self.memory_path + "/vel_pid/target_depth.txt") # 7
        self.file_path_vel.append(self.memory_path + "/vel_pid/real_depth.txt") # 8
        self.file_path_vel.append(self.memory_path + "/vel_pid/error_depth.txt") # 9
        self.file_path_vel.append(self.memory_path + "/vel_pid/TimeStamp.txt") # 10
        self.opened_files_velpid = []
        for i in range(len(self.file_path_vel)):
            self.open_files(self.file_path_vel[i], True, self.opened_files_velpid)
        self.vel_pid_sub = rospy.Subscriber("/memory/kin_data", vel_pid_data, self.MemoryVelPID_callback)

    def MemoryPose(self):
        self.check_folder(self.memory_path + "/pose")
        self.file_path_pose = []
        self.file_path_pose.append(self.memory_path + "/pose/x_pose.txt") # 0
        self.file_path_pose.append(self.memory_path + "/pose/y_pose.txt") # 1
        self.file_path_pose.append(self.memory_path + "/pose/z_pose.txt") # 2
        self.file_path_pose.append(self.memory_path + "/pose/force.txt") # 3
        self.file_path_pose.append(self.memory_path + "/pose/torque.txt") # 4
        self.file_path_pose.append(self.memory_path + "/pose/TimeStamp.txt") # 5
        self.opened_files_pose = []
        for i in range(len(self.file_path_pose)):
            self.open_files(self.file_path_pose[i], True, self.opened_files_pose)
            # rospy.logfatal("CHECK POINT 1")
        self.pose_sub = rospy.Subscriber("/memory/pose_data", pose_data, self.MemoryPose_callback)

    def MemoryPID(self):
        self.check_folder(self.memory_path + "/pid")
        self.file_path = []
        self.file_path.append(self.memory_path + "/pid/tau.txt")
        self.file_path.append(self.memory_path + "/pid/error.txt")
        self.file_path.append(self.memory_path + "/pid/TimeStamp.txt")
        for i in range(len(self.file_path)):
            self.open_files(self.file_path[i], True)
        self.pid_sub = rospy.Subscriber('/memory/pid_pub_', pid_control_data, self.MemoryPID_callback)

    def MemoryFuzzyPID(self):
        self.check_folder(self.memory_path + "/fuzzypid")
        self.file_path = []
        self.file_path.append(self.memory_path + "/fuzzypid/tau.txt") # 0
        self.file_path.append(self.memory_path + "/fuzzypid/kp.txt")  # 1
        self.file_path.append(self.memory_path + "/fuzzypid/ki.txt") # 2
        self.file_path.append(self.memory_path + "/fuzzypid/kd.txt") # 3
        self.file_path.append(self.memory_path + "/fuzzypid/ep.txt") # 4
        self.file_path.append(self.memory_path + "/fuzzypid/ei.txt") # 5
        self.file_path.append(self.memory_path + "/fuzzypid/ed.txt") # 6
        self.file_path.append(self.memory_path + "/fuzzypid/ecp.txt") # 7
        self.file_path.append(self.memory_path + "/fuzzypid/eci.txt") # 8
        self.file_path.append(self.memory_path + "/fuzzypid/ecd.txt") # 9
        self.file_path.append(self.memory_path + "/fuzzypid/TimeStamp.txt") # 10
        for i in range(len(self.file_path)):
            self.open_files(self.file_path[i], True)
        self.fuzzypid_sub = rospy.Subscriber('/memory/fuzzypid_pub_', fuzzypid_control_data, self.MemoryFuzzyPID_callback)

    def MemoryTraj(self):
        self.check_folder(self.memory_path + "/trajectory")
        self.file_dict = {}
        self.traj_sub = rospy.Subscriber('/memory/traj_data', traj_data, self.MemoryTraj_callback)

    def MemoryVelPID_callback(self, msg):
        vel_pid_data_ = []
        vel_pid_data_.append(msg.target_right_distance)
        vel_pid_data_.append(msg.real_right_distance)
        vel_pid_data_.append(msg.error_right_distance)
        vel_pid_data_.append(msg.error_right_angle)
        vel_pid_data_.append(msg.target_yaw)
        vel_pid_data_.append(msg.real_yaw)
        vel_pid_data_.append(msg.error_yaw)
        vel_pid_data_.append(msg.target_depth)
        vel_pid_data_.append(msg.real_depth)
        vel_pid_data_.append(msg.error_depth)
        vel_pid_data_.append(msg.TimeStamp)
        for i in range(len(self.opened_files_velpid)):
            self.write_txt(self.opened_files_velpid[i], vel_pid_data_[i])

    def MemoryPose_callback(self, msg):
        pose_data_ = []
        force = np.array([msg.force.x, msg.force.y, msg.force.z])
        torque = np.array([msg.torque.x, msg.torque.y, msg.torque.z])
        pose_data_.append(msg.x)
        pose_data_.append(msg.y)
        pose_data_.append(msg.z)
        pose_data_.append(force)
        pose_data_.append(torque)
        pose_data_.append(msg.TimeStamp)
        for i in range(len(self.opened_files_pose)):
            self.write_txt(self.opened_files_pose[i], pose_data_[i])

    def MemoryPID_callback(self, msg):
        tau = np.array(msg.tau, dtype=np.float64)
        error = np.array(msg.error, dtype=np.float64)
        TimeStamp = msg.TimeStamp
        self.write_txt(self.opened_files[0], tau)
        self.write_txt(self.opened_files[1], error)
        self.write_txt(self.opened_files[2], TimeStamp)

    def MemoryFuzzyPID_callback(self, msg):
        tau = np.array(msg.tau, dtype=np.float64)
        kpid = np.array(msg.kpid, dtype=np.float64)
        e = np.array(msg.e, dtype=np.float64)
        ec = np.array(msg.ec, dtype=np.float64)
        TimeStamp = msg.TimeStamp, dtype=np.float64
        self.write_txt(self.opened_files[0], tau)
        for i in range(3):
            self.write_txt(self.opened_files[i + 1], kpid[6 * i : 6 * i + 6])
        for i in range(3):
            self.write_txt(self.opened_files[i + 4], e[6 * i : 6 * i + 6])
        for i in range(3):
            self.write_txt(self.opened_files[i + 7], ec[6 * i : 6 * i + 6])
        self.wrtie_txt(self.opened_files[10], TimeStamp)

    def MemoryTraj_callback(self, msg):
        annulus = msg.annulus
        turn = msg.turn
        if len(self.file_dict) == 0 or not self.annulus == annulus or not self.turn == turn:
            self.annulus = annulus
            self.turn = turn
            folder_path = self.memory_path + "/trajectory/annulus_" + str(self.annulus)
            self.check_folder(folder_path)
            self.file_path = folder_path + "/turn_" + str(self.turn) + ".txt"
            file_list = []
            self.open_files(self.file_path, True, file_list)
            self.file_dict[self.file_path] = file_list[0]
        if len(self.file_dict) == 0:
            return
        x = msg.x
        y = msg.y
        z = msg.z
        traj = np.array([x, y, z])
        self.write_txt(self.file_dict[self.file_path], traj)
        file_path_del = []
        for file_path in self.file_dict:
            file_notwrite_time = time.time() - os.path.getmtime(file_path)
            if file_notwrite_time > 20:
                rospy.loginfo('Close %s !', file_path)
                file = self.file_dict[file_path]
                file_path_del.append(file_path)
                self.close_files(file)
        if not len(file_path_del) == 0:
            for i in range(len(file_path_del)):
                del self.file_dict[file_path_del[i]]

    def open_files(self, file_path, iscover, file_list=None, close_auto=True):
        is_file_exists = os.path.exists(file_path)
        if not is_file_exists:
            rospy.logwarn("The file '{}' does not exist, going to create file!".format(file_path))
        # Whether to cover exists data
        if iscover:
            with open(file_path, 'w') as f:
                pass
        file = open(file_path, 'ab')
        # Record opened file
        if file_list is None:
            self.opened_files.append(file)
        else:
            file_list.append(file)
        if close_auto == True:
            self.opened_files_total.append(file)
        # If file opened, print message
        if is_file_exists:
            rospy.loginfo("The file '{}' exists, start to write data.".format(file_path))
        else:
            rospy.logwarn("The file '{}' created, start to write data.".format(file_path))
        return file
    
    def check_folder(self, folder_path):
        if not os.path.exists(folder_path):
            os.makedirs(folder_path)
            rospy.logwarn("Folder {} is created!.".format(folder_path))
        else:
            rospy.loginfo("Folder {} is existed!.".format(folder_path))

    def write_txt(self, file, data):
        if type(data) == float:
            data = [data, ]
        for i in range(len(data)):
            file.write(str(data[i]) + " ")
        file.write("\n")
    
    def close_files(self, file_list = None):
        if file_list is None:
            for file in self.opened_files_total:
                file.close()
        else:
            if not isinstance(file_list, list):
                file_list.close()
                return
            for file in file_list:
                file.close()
        

if __name__ == '__main__':
    rospy.loginfo('Starting Memory Data')
    rospy.init_node('memory_data')

    try:
        node = DataMemory()
        rospy.spin()
    except rospy.ROSInterruptException:
        print('caught exception')
    print('exiting: memory_data.py')

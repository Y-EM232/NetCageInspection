#!/usr/bin/env python

import rospy
import os
import numpy as np
import matplotlib.pyplot as plt

def plot_pid(data_path, dt):
    file_path = []
    file_path.append(data_path + "/pid/tau.txt")
    file_path.append(data_path + "/pid/error.txt")
    plot(file_path[0], dt, "Time", "tau/N", "tau diagram", [["u", "v", "w"], ["row", "pitch", "yaw"]])
    plot(file_path[1], dt, "Time", "error/m", "error diagram", [["u", "v", "w"], ["row", "pitch", "yaw"]])
    plt.show()

def plot_fuzzypid(data_path, dt):
    file_path = []
    file_path.append(data_path + "/fuzzypid/tau.txt") # 0
    file_path.append(data_path + "/fuzzypid/kp.txt")  # 1
    file_path.append(data_path + "/fuzzypid/ki.txt") # 2
    file_path.append(data_path + "/fuzzypid/kd.txt") # 3
    file_path.append(data_path + "/fuzzypid/ep.txt") # 4
    file_path.append(data_path + "/fuzzypid/ei.txt") # 5
    file_path.append(data_path + "/fuzzypid/ed.txt") # 6
    file_path.append(data_path + "/fuzzypid/ecp.txt") # 7
    file_path.append(data_path + "/fuzzypid/eci.txt") # 8
    file_path.append(data_path + "/fuzzypid/ecd.txt") # 9
    title_fuzzy = ["tau diagram", "kp diagram", "ki diagram", "kd diagram", "ep diagram", "ei diagram", "ed diagram", "ecp diagram", "eci diagram", "ecd diagram"]
    ylabel_fuzzy = ["tau/N", "kp", "ki", "kd", "error/m", "ei", "ed", "ecp", "eci", "ecd"]
    for i in range(9):
        plot(file_path[i], dt, "Time", ylabel_fuzzy[i], title_fuzzy[i], [["u", "v", "w"], ["row", "pitch", "yaw"]])
    plt.show()

def plot(file_path, dt, xlab, ylab, title, legend):
    if not os.path.exists(file_path):
        rospy.logwarn("Coudln't find %s while ploting!", file_path)
        return
    data_ = np.loadtxt(file_path)
    rows = len(legend[0])
    cols = len(legend)
    fig, axes = plt.subplots(nrows=rows, ncols=cols, figsize=(12, 12))
    for i in range(rows):
        for j in range(cols):
            data  = data_[:, i * cols + j]
            rospy.logfatal(len(data))
            t = np.arange(dt, len(data) * dt, dt)
            rospy.logfatal(len(t))
            rospy.logfatal(len(data))
            axes[i, j].plot(t, data, label=legend[j][i])
            axes[i, j].set_title(title)
            axes[i, j].set_xlabel(xlab)
            axes[i, j].set_ylabel(ylab)
            axes[i, j].legend()
    plt.subplots_adjust(hspace=0.5, wspace=0.5)

if __name__ == '__main__':
    rospy.init_node('plot_data')
    try:
        rospy.loginfo("START TO PLOT PID CONTROLLER DATA!")
        if rospy.has_param('~pidmethod'):
            pidmethod = rospy.get_param('~pidmethod')
        else:
            rospy.logfatal('Fail to load pidmethod!')
            raise rospy.ROSException('Fail to load data_path!')

        if rospy.has_param('~data_path'):
            data_path = rospy.get_param('~data_path')
        else:
            rospy.logfatal('Fail to load data_path!')
            raise rospy.ROSException('Fail to load data_path!')

        if rospy.has_param('~dt'):
            dt = rospy.get_param('~dt')
        else:
            rospy.logfatal('Fail to load dt!')
            raise rospy.ROSException('Fail to load dt!')

        if pidmethod == 0:
            plot_pid(data_path, dt)
        elif pidmethod == 1:
            plot_fuzzypid(data_path, dt)

    except rospy.ROSInterruptException:
        print('caught exception in plot pid')


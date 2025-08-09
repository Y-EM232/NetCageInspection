#!/usr/bin/env python

import rospy
import numpy as np
import math
from std_msgs.msg import Bool
from uuv_trajectory_control.msg import current as current_disturb
from gazebo_msgs.srv import ApplyBodyWrench, ApplyBodyWrenchRequest, ApplyBodyWrenchResponse
# from uuv_trajectory_control import Current, CurrentRequest, CurrentResponse
from geometry_msgs.msg import Wrench

class current:
    def __init__(self):
        self.count_start = 0
        self.current_puber = rospy.Publisher("/rexrov/current", Wrench, queue_size = 1)
        self.current_start = rospy.Subscriber("/rexrov/start_run", Bool, self.start_run_callback)
        self.apply_current_manually = rospy.Service("/rexrov/apply_current", ApplyBodyWrench, self.apply_current)

        self.waited_time_manual = rospy.Time.now().to_sec() - 1
        self.apply_manual = 0

        self.current_now = Wrench()
        self.current_pub = Wrench()
        self.current_now.force.x = 0.0
        self.current_now.force.y = 0.0
        self.current_now.force.z = 0.0
        self.current_now.torque.x = 0.0
        self.current_now.torque.y = 0.0
        self.current_now.torque.z = 0.0
        self.current_pub = self.current_now
        self.current_change = 0
        self.is_lock_pub = 0
        
        self.current_timer = rospy.Timer(rospy.Duration(0.1), self.current_publish_callback)
        self.shut_timer = rospy.Timer(rospy.Duration(0.1), self.shut_timer_callback)

    def start_run_callback(self, msg):
        start = msg.data
        if start and self.count_start == 0:
            self.count_start = 1
            self.start_current()

    def load_current_param(self):
        # load params
        if rospy.has_param('~current'):
            self.current = np.array(rospy.get_param('~current')).reshape(6, -1)
        else:
            rospy.logfatal('Fail to load current')
            raise rospy.ROSException('Fail to load current!')
        if rospy.has_param('~time'):
            self.time = np.array(rospy.get_param('~time'))
        else:
            rospy.logfatal('Fail to load time')
            raise rospy.ROSException('Fail to load time!')
        # Check Whether the param is legal
        len_current = self.current.shape[1]
        len_time = len(self.time)
        if len_current + 1 == len_time:
            self.periods = len_current
        else:
            rospy.logfatal("The current from current.yaml is illegal!")
            raise rospy.ROSException('Current data illegal!')
    
    def start_current(self):
        self.start_time = rospy.Time.now().to_sec()
        if rospy.has_param("~apply_current_auto"):
            self.apply_auto = rospy.get_param("~apply_current_auto")
        else:
            rospy.logfatal('Fail to load apply_current_auto')
            raise rospy.ROSException('Fail to load apply_current_auto!')
        # load current data
        if self.apply_auto == True:
            self.load_current_param()
            self.current_ind = 1
            timer = rospy.Timer(rospy.Duration(0.1), self.timer_callback)

    def timer_callback(self, event):
        if rospy.is_shutdown():
            return
        if self.current_ind > self.periods + 1:
            return
        elif self.current_ind > self.periods:
            waited_time = self.time[self.current_ind - 1] + self.start_time
            time = event.current_real.to_sec()
            if waited_time - time > 0.15:
                return
            while rospy.Time.now().to_sec() < waited_time:
                rospy.sleep(0.005)
            if self.apply_manual == 1:
                return
            self.current_now.force.x = 0.0
            self.current_now.force.y = 0.0
            self.current_now.force.z = 0.0
            self.current_now.torque.x = 0.0
            self.current_now.torque.y = 0.0
            self.current_now.torque.z = 0.0
            self.current_publish()
            return
        time = event.current_real.to_sec()
        waited_time = self.time[self.current_ind - 1] + self.start_time
        if waited_time - time > 0.15:
            return
        self.current_ = self.current[:, self.current_ind - 1]
        self.time_ = math.ceil(self.time[self.current_ind] - self.time[self.current_ind - 1])
        while rospy.Time.now().to_sec() < waited_time:
            rospy.sleep(0.005)
        self.apply_current_wrench()
        self.current_ind += 1
        
    def apply_current_wrench(self):
        rospy.wait_for_service('/gazebo/apply_body_wrench')
        try:
            apply_wrench = rospy.ServiceProxy('/gazebo/apply_body_wrench', ApplyBodyWrench)
            req = ApplyBodyWrenchRequest()
            req.body_name = 'rexrov/base_link'
            req.reference_frame = ''
            req.reference_point.x = 0.0
            req.reference_point.y = 0.0
            req.reference_point.z = 0.0
            req.wrench.force.x = self.current_[0]
            req.wrench.force.y = self.current_[1]
            req.wrench.force.z = self.current_[2]
            req.wrench.torque.x = self.current_[3]
            req.wrench.torque.y = self.current_[4]
            req.wrench.torque.z = self.current_[5]
            req.start_time.secs = rospy.Time.now().to_sec()
            req.start_time.nsecs = 0
            req.duration.secs = self.time_
            req.duration.nsecs = 0
            response = apply_wrench(req)
            self.current_now = req.wrench
            self.current_publish()
            if response.success:
                rospy.logwarn("Current applied successfully.")
            else:
                rospy.logfatal("Failed to apply wrench.")
        except rospy.ServiceException as e:
            rospy.logfatal("Service /gazebo/apply_body_wrench call failed: %s" % e)

    def apply_current(self, req):
        rospy.wait_for_service('/gazebo/apply_body_wrench')
        try:
            apply_wrench = rospy.ServiceProxy('/gazebo/apply_body_wrench', ApplyBodyWrench)
            response = apply_wrench(req)
            self.current_now = req.wrench
            self.current_publish()
            self.apply_manual = 1
            self.waited_time_manual = req.duration.secs + req.duration.nsecs / 1e9 + rospy.Time.now().to_sec()
            if response.success:
                rospy.logwarn("Current applied successfully.")
            else:
                rospy.logfatal("Failed to apply wrench.")
        except rospy.ServiceException as e:
            rospy.logfatal("Service /gazebo/apply_body_wrench call failed: %s" % e)
        return ApplyBodyWrenchResponse()

    def shut_timer_callback(self, event):
        time = event.current_real.to_sec()
        if self.waited_time_manual < time:
            return
        if self.waited_time_manual - time > 0.15:
            return
        while rospy.Time.now().to_sec() < self.waited_time_manual:
            rospy.sleep(0.005)
        self.current_now.force.x = 0.0
        self.current_now.force.y = 0.0
        self.current_now.force.z = 0.0
        self.current_now.torque.x = 0.0
        self.current_now.torque.y = 0.0
        self.current_now.torque.z = 0.0
        self.apply_manual = 0
        self.current_publish()

    def current_publish(self):
        while self.is_lock_pub == 1:
            rospy.sleep(0.001)
        self.current_timer.shutdown()
        self.current_pub = self.current_now
        self.current_timer = rospy.Timer(rospy.Duration(0.1), self.current_publish_callback)

    def current_publish_callback(self, event):
        if rospy.is_shutdown():
            return
        self.is_lock_pub = 1
        self.current_puber.publish(self.current_pub)
        self.is_lock_pub = 0

if __name__ == '__main__':
    print('Starting Current')
    rospy.init_node('rov_current')
    try:
        node = current()
        rospy.spin()
    except rospy.ROSInterruptException:
        print('caught exception')
    rospy.logwarn('current exiting')

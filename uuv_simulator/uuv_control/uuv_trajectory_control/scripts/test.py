#!/usr/bin/env python

import rospy
import time

class sleep_test:
    def __init__(self):
        self.start_time = rospy.Time.now().to_sec()
        self.count = 0
        self.sleep_time()
        self.print_time()

    def sleep_time(self):
        timer = rospy.Timer(rospy.Duration(0.1), self.timer_callback)

    def timer_callback(self, event):
        rospy.loginfo(rospy.Time.now().to_sec() - self.start_time)
        time.sleep(5)

    def print_time(self):
        while self.count < 5:
            self.count += 1
            rospy.logwarn(self.count)
            time.sleep(1)

if __name__ == '__main__':
    print('Starting Test')
    rospy.init_node('Test')

    try:
        node = sleep_test()
        rospy.spin()
    except rospy.ROSInterruptException:
        print('caught exception')
    print('exiting')
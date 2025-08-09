#!/usr/bin/env python
# Copyright (c) 2016 The UUV Simulator Authors.
# All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import rospy
import sys
from uuv_control_msgs.srv import InitScrewTrajectory
from numpy import pi
from geometry_msgs.msg import Point
from std_msgs.msg import Time


if __name__ == '__main__':
    print('Starting the screw trajectory creator')
    rospy.init_node('start_screw_trajectory')

    if rospy.is_shutdown():
        print('ROS master not running!')
        sys.exit(-1)

    # If no start time is provided: start *now*.
    start_time = rospy.Time.now().to_sec()
    start_now = False
    if rospy.has_param('~start_time'):
        start_time = rospy.get_param('~start_time')
        if start_time < 0.0:
            print('Negative start time, setting it to 0.0')
            start_time = 0.0
            start_now = True
    else:
        start_now = True

    param_labels = ['radius1', 'center1','radius2', 'center2', 'd_h', 'n_points', 'heading_offset',
                    'duration', 'max_forward_speed']
    params = dict()

    for label in param_labels:
        if not rospy.has_param('~' + label):
            print('%s must be provided for the trajectory generation!' % label)
            sys.exit(-1)

        params[label] = rospy.get_param('~' + label)

    if len(params['center1']) != 3:
        print('Center1 of circle must have 3 components (x, y, z)')
        sys.exit(-1)

    if len(params['center2']) != 3:
        print('Center2 of circle must have 3 components (x, y, z)')
        sys.exit(-1)

    if params['n_points'] <= 2:
        print('Number of points must be at least 2')
        sys.exit(-1)

    if params['max_forward_speed'] <= 0:
        print('Velocity limit must be positive')
        sys.exit(-1)

    try:
        print('try1')
        rospy.wait_for_service('start_screw_trajectory', timeout=20)
    except rospy.ROSException:
        print('Service not available! Closing node...')
        sys.exit(-1)

    try:
        print('try2')
        traj_gen = rospy.ServiceProxy('start_screw_trajectory', InitScrewTrajectory)
    except rospy.ServiceException:
        print('Service call failed, error')
        sys.exit(-1)

    print('Generating trajectory that starts at t=%fs' % start_time)

    # print("radius1 = ", params['radius1'])
    # print("radius2 = ", params['radius2'])
    # print("d_h = ", params['d_h'])

    success = traj_gen(Time(rospy.Time(start_time)),
                       start_now,
                       params['radius1'],
                       Point(params['center1'][0], params['center1'][1], params['center1'][2]),
                       params['radius2'],
                       Point(params['center2'][0], params['center2'][1], params['center2'][2]),
                       False,
                       0.0,
                       params['d_h'],
                       params['n_points'],
                       params['heading_offset'] * pi / 180,
                       params['max_forward_speed'],
                       params['duration'])

    if success:
        print('Trajectory successfully generated!')
    else:
        print('Failed')

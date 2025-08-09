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
import numpy as np
from uuv_control_interfaces import DPPIDControllerBase
from gazebo_msgs.srv import ApplyBodyWrench, ApplyBodyWrenchRequest


class ROV_PIDController(DPPIDControllerBase):
    """PID controller for the dynamic positioning of ROVs."""

    _LABEL = 'PID'
    def __init__(self):
        self._tau = np.zeros(6)
        if rospy.has_param('~pidmethod'):
            pidmethod = rospy.get_param('~pidmethod')
        else:
            rospy.logfatal('Fail to load pidmethod!')
            raise rospy.ROSException('Fail to load pidmethod!')
            # raise rospy.ROSException('Fail to load pidmethod!')
        DPPIDControllerBase.__init__(self, pidmethod, False)
        self._is_init = True

    def update_controller(self):
        if not self._is_init:
            return False
        # Update PID control action
        if self.pidmethod == 0:
            self._tau = self.update_pid()
        else:
            self._tau = self.update_fuzzypid()
        self.publish_control_wrench(self._tau)
        return True

if __name__ == '__main__':
    print('Starting PID')
    rospy.init_node('rov_pid_controller')

    try:
        node = ROV_PIDController()
        rospy.spin()
    except rospy.ROSInterruptException:
        print('caught exception')
    print('exiting')

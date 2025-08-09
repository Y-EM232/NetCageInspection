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

import numpy as np
import rospy
from uuv_control_msgs.srv import *
from std_msgs.msg import Int32
from uuv_control_interfaces.dp_controller_base import DPControllerBase
from uuv_control_interfaces.fuzzyrule import fuzzyrule
from uuv_control_interfaces.fuzzyrule import controller_param


class DPPIDControllerBase(DPControllerBase):
    """
    This is an abstract class for PID-based controllers. The base class method
    update_controller must be overridden in other for a controller to work.
    """

    def __init__(self, pidmethod, *args):
        # Start the super class
        DPControllerBase.__init__(self, *args)
        self._logger.info('Initializing: PID controller')
        # Proportional gains
        self._Kp = np.zeros(shape=(6, 6))
        # Derivative gains
        self._Kd = np.zeros(shape=(6, 6))
        # Integral gains
        self._Ki = np.zeros(shape=(6, 6))
        # Error for the vehicle pose
        self._error_pose = np.zeros(6)
        # Rov state num2str
        self.rov_state_ = ["FORWARD", "TURN", "STOP", "RESET"]

        # if method is pid
        self.pidmethod = pidmethod
        if self.pidmethod == 0:
            rospy.logfatal('Select PID!')
            # Integrator component
            self._int = np.zeros(6)
            
            if rospy.has_param('~Kp'):
                Kp_diag = rospy.get_param('~Kp')
                if len(Kp_diag) == 6:
                    self._Kp = np.diag(Kp_diag)
                else:
                    raise rospy.ROSException('Kp matrix error: 6 coefficients needed')
            self._logger.info('Kp=' + str([self._Kp[i, i] for i in range(6)]))

            if rospy.has_param('~Kd'):
                Kd_diag = rospy.get_param('~Kd')
                if len(Kd_diag) == 6:
                    self._Kd = np.diag(Kd_diag)
                else:
                    raise rospy.ROSException('Kd matrix error: 6 coefficients needed')
            self._logger.info('Kd=' + str([self._Kd[i, i] for i in range(6)]))

            if rospy.has_param('~Ki'):
                Ki_diag = rospy.get_param('~Ki')
                if len(Ki_diag) == 6:
                    self._Ki = np.diag(Ki_diag)
                else:
                    raise rospy.ROSException('Ki matrix error: 6 coefficients needed')
            self._logger.info('Ki=' + str([self._Ki[i, i] for i in range(6)]))
            
            self._services['set_pid_params'] = rospy.Service(
                'set_pid_params',
                SetPIDParams,
                self.set_pid_params_callback)
            self._services['get_pid_params'] = rospy.Service(
                'get_pid_params',
                GetPIDParams,
                self.get_pid_params_callback)
            
            self._logger.info('PID controller ready!')
            rospy.logfatal('PID controller ready!')
        
        # if method is fuzzy pid:
        elif self.pidmethod == 1:
            rospy.logwarn('Select fuzzypid!')
            if rospy.has_param('~isload'):
                isload = rospy.get_param('~isload')
            else:
                rospy.logfatal("Fail to load isload!")
                raise rospy.ROSException('Fail to load isload!')
            self.rule = fuzzyrule()
            self.param = controller_param()
            if isload[0] == 1:
                self.rule.LoadRule()
            if isload[1] == 1:
                self.param.LoadControllerParam()
            self.delta_kpid = np.zeros(shape=(7, 7, 6, 3))

            self.is_state_set = 0
            
            # two type of init pid
            self.kpid_move = np.copy(self.rule.kpid_move)
            self.kpid_rotate = np.copy(self.rule.kpid_rotate)
            # Last error_pose
            self.error_pose_pre = np.zeros(6)
            # Integrator component
            self._int = np.zeros(shape=(6,self.param.indmax))
            # Integeator index
            self._indi = 0
            # Integrator now sum
            self._intsum = np.zeros(shape=(6))
            # Last error differential
            self.error_diff_pre = np.zeros(6)
            
            self.is_state_init = 0
            self.rov_state = 0
            self.rov_state_sub = rospy.Subscriber("/rexrov/rov_state", Int32, self.rov_state_callback)

            self._services['set_pid_params'] = rospy.Service(
                'set_pid_params',
                SetPIDParams,
                self.set_pid_params_callback)
            self._services['get_pid_params'] = rospy.Service(
                'get_pid_params',
                GetPIDParams,
                self.get_pid_params_callback)

            rospy.logfatal('FuzzyPID controller ready!')
            
        # method couldn't be recognized        
        else:
            raise rospy.ROSException('PID method not set!')
        
        
        # Whether to publish control data
        self.define_publisher(self.pidmethod)

    def _reset_controller(self):
        super(DPPIDControllerBase, self)._reset_controller()
        if self.pidmethod == 0:
            self._error_pose = np.zeros(6)
            self._int = np.zeros(6)
        elif self.pidmethod == 1:
            self.delta_kpid = np.zeros(shape=(7, 7, 6, 3))
            self.kpid_move = np.copy(self.rule.kpid_move)
            self.kpid_rotate = np.copy(self.rule.kpid_rotate)
            self.error_pose_pre = np.zeros(6)
            self._int = np.zeros(shape=(6,self.param.indmax))
            self._indi = 0
            self._intsum = np.zeros(shape=(6))
            self.error_diff_pre = np.zeros(6)

    def set_pid_params_callback(self, request):
        kp = request.Kp
        kd = request.Kd
        ki = request.Ki
        if len(kp) != 6 or len(kd) != 6 or len(ki) != 6:
            return SetPIDParamsResponse(False)
        self._Kp = np.diag(kp)
        self._Ki = np.diag(ki)
        self._Kd = np.diag(kd)
        return SetPIDParamsResponse(True)

    def get_pid_params_callback(self, request):
        return GetPIDParamsResponse(
            [self._Kp[i, i] for i in range(6)],
            [self._Kd[i, i] for i in range(6)],
            [self._Ki[i, i] for i in range(6)])

    def update_pid(self):
        if not self.odom_is_init:
            return
        # Update integrator
        self._int += 0.5 * (self.error_pose_euler + self._error_pose) * self._dt
        # Store current pose error
        self._error_pose = self.error_pose_euler
        _tau = np.dot(self._Kp, self.error_pose_euler) \
            + np.dot(self._Kd, self._errors['vel']) \
            + np.dot(self._Ki, self._int)
        # Publish control data
        if self.is_start:
            self.publish_pid_data(_tau, self.error_pose_euler)
        return _tau

    def update_fuzzypid(self):
        if not self.odom_is_init:
            return
        # Compute ep and ecp
        ep = self.error_pose_euler
        ecp = self._errors['vel'] # (self.error_pose_euler - self.error_pose_pre) / self._dt
        # Compute ei and eci
        self._intsum -= self._int[:,self._indi]
        self._int[:,self._indi] = 0.5 * (self.error_pose_euler + self.error_pose_pre) * self._dt
        self._intsum += self._int[:,self._indi]
        ei = self._intsum
        eci = self._int[:,self._indi] / self._dt
        self._indi += 1
        if self._indi == self.param.indmax:
            self._indi = 0
        # Compute ed and ecd
        ed = np.copy(ecp)
        ecd = (ed - self.error_diff_pre) / self._dt
        self.error_diff_pre = ed
        # Compute delta kp, ki, kd
        e = np.stack([ep, ei, ed], axis = 1)
        ec = np.stack([ecp, eci, ecd], axis = 1)
        delta_kpid = np.zeros(shape=(3, 6))
        delta_kpid = self.get_Fuzzy(e, ec) * self._dt
        # Update kp/i/d
        if self.rov_state == 0 or self.rov_state == 2:
            kpid = self.kpid_move
        elif self.rov_state == 1:
            kpid = self.kpid_rotate
        isPositive = kpid >= 0
        kpid += delta_kpid
        for i in range(3):
            for j in range(6):
                if self.rule.islocknp[i][j] > 0:
                    if isPositive[i][j] and kpid[i][j] < 0:
                        kpid[i][j] = 0
                    elif not isPositive[i][j] and kpid[i][j] >= 0:
                        kpid[i][j] = -1e-20
        self._Kp = np.diag(kpid[0, :])
        self._Ki = np.diag(kpid[1, :])
        self._Kd = np.diag(kpid[2, :])
        if self.rov_state == 0 or self.rov_state == 2:
            self.kpid_move = kpid
        elif self.rov_state == 1:
            self.kpid_rotate = kpid
        # Compute output force
        _tau = np.dot(self._Kp, ep) \
            + np.dot(self._Ki, ei) \
            + np.dot(self._Kd, ed)
        # Publish control data
        if self.is_start:
            self.publish_fuzzypid_data(_tau, kpid, e, ec)
        return _tau
        
    def get_Fuzzy(self, emat, ecmat):
        # Row means dimensions and column means kp/i/d
        delta_kpid = np.zeros(shape=(3, 6))
        for ind in range(6):
            # Delta kp/i/d in one dimension
            delta_dimension = np.zeros(3)
            for i in range(3):
                # Select erange && ecrange
                erange = self.rule.erange[ind, :, i]
                ecrange = self.rule.ecrange[ind, :, i]
                # Select e and ec in emat and ecmat
                e = emat[ind, i]
                ec = ecmat[ind, i]
                # Set e weight and ec weight
                ew = np.zeros(7)
                ecw = np.zeros(7)
                # Compute ew
                if e <= erange[0]:
                    ew[0] = 1
                elif e > erange[6]:
                    ew[6] = 1
                else:
                    for j in range(7):
                        if e > erange[j] and e <= erange[j + 1]:
                            delta = erange[j + 1] - erange[j]
                            ew[j] = (erange[j + 1] - e) / delta
                            ew[j + 1] = (e - erange[j]) / delta
                            break
                # Compute ecw
                if ec <= ecrange[0]:
                    ecw[0] = 1
                elif ec > ecrange[6]:
                    ecw[6] = 1
                else:
                    for j in range(7):
                        if ec > ecrange[j] and ec <= ecrange[j + 1]:
                            delta = ecrange[j + 1] - ecrange[j]
                            ecw[j] = (ecrange[j + 1] - ec) / delta
                            ecw[j + 1] = (ec - ecrange[j]) / delta
                            break
                # Compute Delta kp/i/d
                fuzzyrule = np.copy(self.delta_kpid[:, :, ind, i])
                eind = (np.nonzero(ew))[0]
                ecind = (np.nonzero(ecw))[0]
                for j in range(len(eind)):
                    for k in range(len(ecind)):
                        tempr = eind[j]
                        tempc = ecind[k]
                        delta_dimension[i] += ew[tempr] * ecw[tempc] * fuzzyrule[j, k]
            delta_kpid[:, ind] = delta_dimension
        return delta_kpid
            
    def rov_state_callback(self, msg):
        self.is_state_set = 1
        rov_state = msg.data
        if not rov_state == self.rov_state or rov_state == -1:
            self.rov_state = rov_state
            rospy.logfatal("ROV state has been changed to %d", rov_state)
            if self.rov_state == 0 or self.rov_state == 2:
                # Update kp/i/d
                _Kp = self.kpid_move[0,:]
                _Ki = self.kpid_move[1,:]
                _Kd = self.kpid_move[2,:]
                if len(_Kp) == 6 and len(_Ki) == 6 and len(_Kd) == 6:
                    self._Kp = np.diag(_Kp)
                    self._Ki = np.diag(_Ki)
                    self._Kd = np.diag(_Kd)
                else:
                    rospy.logfatal("When mod transform to FORWARD, fail to initial Kpid!")
                # Update fuzzy rule
                for i in range(3):
                    self.delta_kpid[:, :, :, i] = self.rule.delta_kpid[:, :, :, i] * self.rule.delta_set_move[i]
                    
            elif self.rov_state == 1:
                _Kp = self.kpid_rotate[0,:]
                _Ki = self.kpid_rotate[1,:]
                _Kd = self.kpid_rotate[2,:]
                if len(_Kp) == 6 and len(_Ki) == 6 and len(_Kd) == 6:
                    self._Kp = np.diag(_Kp)
                    self._Ki = np.diag(_Ki)
                    self._Kd = np.diag(_Kd)
                else:
                    rospy.logfatal("When mod transform to rotate, fail to initial Kpid!")
                # Update fuzzy rule
                for i in range(3):
                    self.delta_kpid[:, :, :, i] = self.rule.delta_kpid[:, :, :, i] * self.rule.delta_set_rotate[i]
        else:
            rospy.loginfo_throttle(1, "ROV state: %s", self.rov_state_[self.rov_state])
                   

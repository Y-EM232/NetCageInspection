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
import os
import yaml
from waypoint import Waypoint
from uuv_control_msgs.msg import WaypointSet as WaypointSetMessage
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


class WaypointSet(object):

    FINAL_WAYPOINT_COLOR = [1.0, 131.0 / 255, 0.0]
    OK_WAYPOINT = [31. / 255, 106. / 255, 226. / 255]
    FAILED_WAYPOINT = [1.0, 0.0, 0.0]

    def __init__(self, scale=0.1, inertial_frame_id='world', max_surge_speed=None):
        assert inertial_frame_id in ['world', 'world_ned']
        self._waypoints = list()
        self._violates_constraint = False
        self._scale = scale
        self._inertial_frame_id = inertial_frame_id
        self._max_surge_speed = max_surge_speed

    def __str__(self):
        if self.num_waypoints:
            msg = '================================\n'
            msg += 'List of waypoints\n'
            msg += '================================\n'
            for i in range(self.num_waypoints):
                msg += self.get_waypoint(i).__str__()
                msg += '---\n'
            msg += 'Number of waypoints = %d\n' % self.num_waypoints
            msg += 'Number of valid waypoints = %d\n' % self.num_waypoints
            msg += 'Inertial frame ID = %s\n' % self._inertial_frame_id
            return msg
        else:
            return 'Waypoint set is empty'

    @property
    def num_waypoints(self):
        return len(self._waypoints)

    @property
    def x(self):
        return [wp.x for wp in self._waypoints]

    @property
    def y(self):
        return [wp.y for wp in self._waypoints]

    @property
    def z(self):
        return [wp.z for wp in self._waypoints]

    @property
    def is_empty(self):
        return len(self._waypoints) == 0

    @property
    def inertial_frame_id(self):
        return self._inertial_frame_id

    @inertial_frame_id.setter
    def inertial_frame_id(self, frame_id):
        assert frame_id in ['world', 'world_ned']
        self._inertial_frame_id = frame_id

    def clear_waypoints(self):
        self._waypoints = list()

    def set_constraint_status(self, index, flag):
        if index < 0 or index >= len(self._waypoints):
            return False
        self._waypoints[index].violates_constraint = flag
        return True

    def get_waypoint(self, index):
        if index < 0 or index >= len(self._waypoints):
            return None
        return self._waypoints[index]

    def add_waypoint(self, waypoint, add_to_beginning=False):
        if len(self._waypoints):
            if self._waypoints[-1] != waypoint:
                if not add_to_beginning:
                    self._waypoints.append(waypoint)
                else:
                    self._waypoints = [waypoint] + self._waypoints
            else:
                print 'Cannot add repeated waypoint'
                return False
        else:
            if not add_to_beginning:
                self._waypoints.append(waypoint)
            else:
                self._waypoints = [waypoint] + self._waypoints
        return True

    def add_waypoint_from_msg(self, msg):
        waypoint = Waypoint()
        waypoint.from_message(msg)
        return self.add_waypoint(waypoint)

    def get_start_waypoint(self):
        if len(self._waypoints):
            return self._waypoints[0]
        else:
            return None

    def get_last_waypoint(self):
        if len(self._waypoints):
            return self._waypoints[-1]
        return None

    def remove_waypoint(self, waypoint):
        new_waypoints = list()
        for point in self._waypoints:
            if point == waypoint:
                continue
            new_waypoints.append(point)
        self._waypoints = new_waypoints

    def read_from_file(self, filename):
        if not os.path.isfile(filename):
            print 'Invalid waypoint filename, file', filename
            return False
        try:
            self.clear_waypoints()
            with open(filename, 'r') as wp_file:
                wps = yaml.load(wp_file)
                if isinstance(wps, list):
                    for wp_data in wps:
                        wp = Waypoint(
                            x=wp_data['point'][0],
                            y=wp_data['point'][1],
                            z=wp_data['point'][2],
                            max_forward_speed=wp_data['max_forward_speed'],
                            heading_offset=wp_data['heading'],
                            use_fixed_heading=wp_data['use_fixed_heading'],
                            inertial_frame_id='world')
                        self.add_waypoint(wp)
                    self._inertial_frame_id = 'world'
                else:
                    assert 'inertial_frame_id' in wps
                    assert 'waypoints' in wps
                    assert wps['inertial_frame_id'] in ['world', 'world_ned']
                    self._inertial_frame_id = wps['inertial_frame_id']
                    for wp_data in wps['waypoints']:
                        wp = Waypoint(
                            x=wp_data['point'][0],
                            y=wp_data['point'][1],
                            z=wp_data['point'][2],
                            max_forward_speed=wp_data['max_forward_speed'],
                            heading_offset=wp_data['heading'],
                            use_fixed_heading=wp_data['use_fixed_heading'],
                            inertial_frame_id=wps['inertial_frame_id'])
                        self.add_waypoint(wp)
        except Exception, e:
            print 'Error while loading the file'
            print str(e)
            return False
        return True

    def export_to_file(self, path, filename):
        try:
            output = dict(inertial_frame_id=self._inertial_frame_id,
                          waypoints=list())
            for wp in self._waypoints:
                wp_elem = dict(point=[float(wp.x), float(wp.y), float(wp.z)],
                               max_forward_speed=float(wp._max_forward_speed),
                               heading=float(wp._heading_offset if wp._heading_offset is not None else 0.0),
                               use_fixed_heading=bool(wp._use_fixed_heading))
                output['waypoints'].append(wp_elem)
            with open(os.path.join(path, filename), 'w') as wp_file:
                yaml.dump(output, wp_file, default_flow_style=False)
            return True
        except Exception, e:
            print 'Error occured while exporting waypoint file'
            print str(e)
            return False

    def to_message(self):
        msg = WaypointSetMessage()
        msg.header.stamp = rospy.Time().now()
        msg.header.frame_id = self._inertial_frame_id
        msg.waypoints = list()
        for wp in self._waypoints:
            wp_msg = wp.to_message()
            wp_msg.header.frame_id = self._inertial_frame_id
            msg.waypoints.append(wp_msg)
        return msg

    def from_message(self, msg):
        self.clear_waypoints()
        self.inertial_frame_id = msg.header.frame_id
        for pnt in msg.waypoints:
            self.add_waypoint_from_msg(pnt)

    def dist_to_waypoint(self, pos, index=0):
        wp = self.get_waypoint(index)
        if wp is not None:
            return wp.dist(pos)
        return None

    def set_radius_of_acceptance(self, index, radius):
        if index >= 0 and index < len(self._waypoints):
            self._waypoints[index].radius_of_acceptance = radius

    def get_radius_of_acceptance(self, index):
        if index >= 0 and index < len(self._waypoints):
            return self._waypoints[index].radius_of_acceptance
        else:
            return None

    def to_path_marker(self, clear=False):
        path = Path()
        t = rospy.Time.now()
        path.header.stamp = t
        path.header.frame_id = self._inertial_frame_id
        if self.num_waypoints > 1 and not clear:
            for i in range(self.num_waypoints):
                wp = self.get_waypoint(i)
                pose = PoseStamped()
                pose.header.stamp = rospy.Time(i)
                pose.header.frame_id = self._inertial_frame_id
                pose.pose.position.x = wp.x
                pose.pose.position.y = wp.y
                pose.pose.position.z = wp.z
                path.poses.append(pose)
        return path

    def to_marker_list(self, clear=False):
        list_waypoints = MarkerArray()
        t = rospy.Time.now()
        if self.num_waypoints == 0 or clear:
            marker = Marker()
            marker.header.stamp = t
            marker.header.frame_id = self._inertial_frame_id
            marker.id = 0
            marker.type = Marker.SPHERE
            marker.action = 3
            list_waypoints.markers.append(marker)
        else:
            for i in range(self.num_waypoints):
                wp = self.get_waypoint(i)
                marker = Marker()
                marker.header.stamp = t
                marker.header.frame_id = self._inertial_frame_id
                marker.id = i
                marker.type = Marker.SPHERE
                marker.action = Marker.ADD
                marker.pose.position.x = wp.x
                marker.pose.position.y = wp.y
                marker.pose.position.z = wp.z
                marker.scale.x = self._scale
                marker.scale.y = self._scale
                marker.scale.z = self._scale
                marker.color.a = 1.0
                if wp == self.get_last_waypoint():
                    color = wp.get_final_color()
                else:
                    color = wp.get_color()
                marker.color.r = color[0]
                marker.color.g = color[1]
                marker.color.b = color[2]
                list_waypoints.markers.append(marker)
        return list_waypoints

    def generate_circle(self, radius, center, num_points, max_forward_speed,
                        theta_offset=0.0, heading_offset=0.0, append=False):
        if radius <= 0:
            print 'Invalid radius, value=', radius
            return False

        if num_points <= 0:
            print 'Invalid number of samples, value=', num_points
            return False

        if max_forward_speed <= 0:
            print 'Invalid absolute maximum velocity, value=', max_forward_speed
            return False

        if not append:
            # Clear current list
            self.clear_waypoints()

        step_theta = 2 * np.pi / num_points
        for i in range(num_points):
            angle = i * step_theta + theta_offset
            x = np.cos(angle) * radius + center.x
            y = np.sin(angle) * radius + center.y
            z = center.z
            wp = Waypoint(x, y, z, max_forward_speed,
                          heading_offset)
            self.add_waypoint(wp)
        return True

    def generate_sigmoid(self, radius, center, num_points, max_forward_speed,
                        theta_offset=0.0, heading_offset=0.0, append=False):
        if radius <= 0:
            print('Invalid radius, value=', radius)
            return False

        if num_points <= 0:
            print('Invalid number of samples, value=', num_points)
            return False

        if max_forward_speed <= 0:
            print('Invalid absolute maximum velocity, value=', max_forward_speed)
            return False

        if not append:
            # Clear current list
            self.clear_waypoints()

        step_theta = 2 * np.pi / num_points
        for i in range(num_points/2):
            angle = i * step_theta + theta_offset
            x = np.cos(angle) * radius + center.x
            y = np.sin(angle) * radius + center.y
            z = center.z
            wp = Waypoint(x, y, z, max_forward_speed,
                          heading_offset)
            self.add_waypoint(wp)

        center_x = center.x - 2 * radius
        center_y = center.y
        for i in range(num_points/2):
            angle = i * step_theta + theta_offset
            x = np.cos(-angle) * radius + center_x
            y = np.sin(-angle) * radius + center_y
            z = center.z
            wp = Waypoint(x, y, z, max_forward_speed,
                          heading_offset)
            self.add_waypoint(wp)
        return True

    def generate_screw(self, radius1, center1, radius2, center2, d_h, num_points, max_forward_speed,
                        theta_offset=0.0, heading_offset=0.0, append=False):
        
        print("ok1")




        if radius1 <= 0:
            print('Invalid radius1, value=', radius1)
            return False

        if radius2 <= 0:
            print('Invalid radius2, value=', radius2)
            return False

        if d_h <= 0:
            print('Invalid d_h, value=', d_h)
            return False

        if num_points <= 0:
            print('Invalid number of samples, value=', num_points)
            return False

        if max_forward_speed <= 0:
            print('Invalid absolute maximum velocity, value=', max_forward_speed)
            return False

        if not append:
            # Clear current list
            self.clear_waypoints()

        print("ok2")

        step_theta = 2 * np.pi / num_points
        
        num_h = abs(center1.z - center2.z) / d_h
        d_r = abs(radius1 - radius2) / num_h
        skip_n = 0

        print("radius1 = ", radius1)
        print("radius2 = ", radius2)
        print("num_h = ", num_h)
        print("d_r = ", d_r)


        for j in range(int(num_h) + 1):


            print("j = ", j)

            (P0x, P0y) = (-(radius1 - d_r * j),-(radius1 - d_r * j) )

            (P1x, P1y) = (+(radius1 - d_r * j),-(radius1 - d_r * j) )

            (P2x, P2y) = (+(radius1 - d_r * j),+(radius1 - d_r * j) )

            (P3x, P3y) = (-(radius1 - d_r * j),+(radius1 - d_r * j) )

            print("P0x = ", P0x, "P0y = ", P0y)

            for i in range(num_points + 1):

                x = (P1x - P0x) / num_points * i + P0x
                y = (P1y - P0y) / num_points * i + P0y
                z = center1.z - d_h * j

                print("x = ", x, "y = ", y, "z = ", z)

                wp = Waypoint(x, y, z, max_forward_speed,
                            heading_offset)
                self.add_waypoint(wp)

            for i in range(1,num_points + 1):

                x = (P2x - P1x) / num_points * i + P1x
                y = (P2y - P1y) / num_points * i + P1y
                z = center1.z - d_h * j
                wp = Waypoint(x, y, z, max_forward_speed,
                            heading_offset)
                self.add_waypoint(wp)

            for i in range(1,num_points + 1):

                x = (P3x - P2x) / num_points * i + P2x
                y = (P3y - P2y) / num_points * i + P2y
                z = center1.z - d_h * j
                wp = Waypoint(x, y, z, max_forward_speed,
                            heading_offset)
                self.add_waypoint(wp)
            
            for i in range(1,num_points + 1):

                x = (P0x - P3x) / num_points * i + P3x
                y = (P0y - P3y) / num_points * i + P3y
                z = center1.z - d_h * j
                wp = Waypoint(x, y, z, max_forward_speed,
                            heading_offset)
                self.add_waypoint(wp)

            







                # if i == 0 and j > 0 :
                #     theta_offset = theta_offset + step_theta*2
                # else:
                #     angle = i * step_theta + theta_offset
                #     x = np.cos(angle) * (radius1 + j * d_r) + center1.x
                #     y = np.sin(angle) * (radius1 + j * d_r) + center1.y
                #     z = center1.z - d_h * j
                    
                # wp = Waypoint(x, y, z, max_forward_speed,
                #             heading_offset)
                # self.add_waypoint(wp)
                # print("ok_ok")

        return True


        

    def generate_helix(self, radius, center, num_points, max_forward_speed, delta_z,
                       num_turns, theta_offset=0.0, heading_offset=0.0,
                       append=False):
        if radius <= 0:
            print 'Invalid radius, value=', radius
            return False

        if num_points <= 0:
            print 'Invalid number of samples, value=', num_points
            return False

        if num_turns <= 0:
            print 'Invalid number of turns, value=', num_points
            return False

        if max_forward_speed <= 0:
            print 'Invalid absolute maximum velocity, value=', max_forward_speed
            return False

        if not append:
            # Clear current list
            self.clear_waypoints()

        total_angle = 2 * np.pi * num_turns
        step_angle = total_angle / num_points
        step_z = float(delta_z) / num_points
        for i in range(num_points):
            angle = theta_offset + i * step_angle
            x = radius * np.cos(angle) + center.x
            y = radius * np.sin(angle) + center.y
            z = step_z * i + center.z

            wp = Waypoint(x, y, z, max_forward_speed,
                          heading_offset)
            self.add_waypoint(wp)
        return True

import rospy
import numpy as np

class fuzzyrule:
    def __init__(self):
        # Set initial move/rotate kpid of 6 dimensions
        # Size of kpid_move && kpid_rotate is 3*6, means kp/i/d*dimensions
        self.kpid_move = np.zeros(shape=(3,6))
        self.kpid_rotate = np.zeros(shape=(3,6))

        # Set range_set: could adjust erange && ecrange overall in each kp/i/d conveniently
        # Size of range_set is 2*3, means erange/ecrange*k/i/d
        self.range_set = np.zeros(shape=(2,3))

        # Set e range && ec range
        # Size of erange && ecrange is 6*7*3, means dimensions*rangeSegment*kp/i/d
        self.erange = np.zeros(shape=(6,7,3))
        self.ecrange = np.zeros(shape=(6,7,3))

        # Set delta_set_move/rotate: could adjust each kp/i/d_set overall conveniently
        # Size of deltaset is 3, means kp/i/d_set
        self.delta_set_move = np.zeros(shape=(3))
        self.delta_set_rotate = np.zeros(shape=(3))

        # Set kpid_set
        # Size of kpid_set is 6*7*3, means dimensions*delta_range*kp/i/d
        self.kpid_set = np.zeros(shape=(6,7,3))

        # Set delta_kpid
        # Size of delta_kpid is 7*7*6*3, means erange*ecrange*dimensions*kp/i/d
        self.delta_kpid = np.zeros(shape=(7,7,6,3))
        
        # Set islocknp: to lock the negative and positive of every kp/i/d, if initial equals 0 will lock positive
        # Size of delta_kpid is 3*6, means kp/i/d*dimensions
        self.islocknp = np.zeros(shape=(3,6))
    
    def LoadRule(self):
        # Load kpid_move and kpid_rotate
        if rospy.has_param('~fuzzy_pid/kpid_move'):
            self.kpid_move = np.array(rospy.get_param('~fuzzy_pid/kpid_move')).reshape(3,6)
        else:
            rospy.logfatal('Fail to load kpid_move')
            raise rospy.ROSException('Fail to load kpid_move!')
        if rospy.has_param('~fuzzy_pid/kpid_rotate'):
            self.kpid_rotate = np.array(rospy.get_param('~fuzzy_pid/kpid_rotate')).reshape(3,6)
        else:
            rospy.logfatal('Fail to load kpid_rotate')
            raise rospy.ROSException('Fail to load kpid_rotate!')
        
        # Load erange/ecrange
        if rospy.has_param('~fuzzy_pid/range_set'):
            self.range_set = np.array(rospy.get_param('~fuzzy_pid/range_set')).reshape(2,3)
        else:
            rospy.logfatal('Fail to load range_set')
            raise rospy.ROSException('Fail to load rang_set!')
        if rospy.has_param('~fuzzy_pid/kp_erange') and \
            rospy.has_param('~fuzzy_pid/ki_erange') and \
            rospy.has_param('~fuzzy_pid/kd_erange') and \
            rospy.has_param('~fuzzy_pid/kp_ecrange') and \
            rospy.has_param('~fuzzy_pid/ki_ecrange') and \
            rospy.has_param('~fuzzy_pid/kd_ecrange'):
            self.erange[:,:,0] = np.array(rospy.get_param('~fuzzy_pid/kp_erange')).reshape(6,7)
            self.erange[:,:,1] = np.array(rospy.get_param('~fuzzy_pid/ki_erange')).reshape(6,7)
            self.erange[:,:,2] = np.array(rospy.get_param('~fuzzy_pid/kd_erange')).reshape(6,7)
            self.ecrange[:,:,0] = np.array(rospy.get_param('~fuzzy_pid/kp_ecrange')).reshape(6,7)
            self.ecrange[:,:,1] = np.array(rospy.get_param('~fuzzy_pid/ki_ecrange')).reshape(6,7)
            self.ecrange[:,:,2] = np.array(rospy.get_param('~fuzzy_pid/kd_ecrange')).reshape(6,7)
            for i in range(3):
                erange_set = self.range_set[0, i]
                ecrange_set = self.range_set[1, i]
                for j in range(6):
                    for k in range(7):
                        self.erange[j, k, i] = self.erange[j, k, i] * erange_set
                        self.ecrange[j, k, i] = self.ecrange[j, k, i] * ecrange_set
        else:
            rospy.logfatal('Fail to load erange/ecrange')
            raise rospy.ROSException('Fail to load erange/ecrange!')
        
        # Load delta_kp/i/d
        if rospy.has_param('~fuzzy_pid/delta_set_move'):
            self.delta_set_move = np.array(rospy.get_param('~fuzzy_pid/delta_set_move'))
        else:
            rospy.logfatal('Fail to load delta_set_move')
            raise rospy.ROSException('Fail to load delta_set_move!')
        if rospy.has_param('~fuzzy_pid/delta_set_rotate'):
            self.delta_set_rotate = np.array(rospy.get_param('~fuzzy_pid/delta_set_rotate'))
        else:
            rospy.logfatal('Fail to load delta_set_rotate')
            raise rospy.ROSException('Fail to load delta_set_rotate!')
        if rospy.has_param('~fuzzy_pid/delta_kp') and \
            rospy.has_param('~fuzzy_pid/delta_ki') and \
            rospy.has_param('~fuzzy_pid/delta_kd'):
            self.kpid_set[:,:,0] = np.array(rospy.get_param('~fuzzy_pid/delta_kp')).reshape(6,7)
            self.kpid_set[:,:,1] = np.array(rospy.get_param('~fuzzy_pid/delta_ki')).reshape(6,7)
            self.kpid_set[:,:,2] = np.array(rospy.get_param('~fuzzy_pid/delta_kd')).reshape(6,7)
        else:
            rospy.logfatal('Fail to load kpid_set')
            raise rospy.ROSException('Fail to load kpid_set!')

        # Load kp/i/d_rule and initilize delta_kpid
        if rospy.has_param('~fuzzy_pid/kp_rule') and \
            rospy.has_param('~fuzzy_pid/ki_rule') and \
            rospy.has_param('~fuzzy_pid/kd_rule'):
            dict = {'nb':0., 'nm':0., 'ns':0., 'zo':0., 'ps':0., 'pm':0., 'pb':0.}
            kprule = np.array(rospy.get_param('~fuzzy_pid/kp_rule'))
            kirule = np.array(rospy.get_param('~fuzzy_pid/ki_rule'))
            kdrule = np.array(rospy.get_param('~fuzzy_pid/kd_rule'))
            delta_rule = np.stack([kprule, kirule, kdrule], axis=0)
            for i in range(6):
                for j in range(3):
                    dict['nb'] = self.kpid_set[i,0,j]
                    dict['nm'] = self.kpid_set[i,1,j]
                    dict['ns'] = self.kpid_set[i,2,j]
                    dict['zo'] = self.kpid_set[i,3,j]
                    dict['ps'] = self.kpid_set[i,4,j]
                    dict['pm'] = self.kpid_set[i,5,j]
                    dict['pb'] = self.kpid_set[i,6,j]
                    for m in range(7):
                        for n in range(7):
                            self.delta_kpid[m,n,i,j] = dict[delta_rule[j,7*m+n]]
        else:
            rospy.logfatal('Fail to load delta_kpid')
            raise rospy.ROSException('Fail to load delta_kpid!')
        
        # Load islocknp
        if rospy.has_param('~fuzzy_pid/islocknp'):
            self.islocknp = np.array(rospy.get_param('~fuzzy_pid/islocknp')).reshape(3,6)
        else:
            rospy.logfatal('Fail to load islocknp')
            raise rospy.ROSException('Fail to load islocknp!')
        
        rospy.loginfo('Success Load FuzzyRule!')

class controller_param:
    def __init__(self):
        # Max position bias to be multied in ki
        self.indmax = 1000
        # Max force that thrusters could give
        self.thruster_max = 30.
        # Max force change rate of thrusters
        self.Fchangerate = 100.
    
    def LoadControllerParam(self):
        if rospy.has_param('~controller_param/indmax'):
            self.indmax = rospy.get_param('~controller_param/indmax')
        else:
            rospy.logfatal('Fail to load indmax')
            raise rospy.ROSException('Fail to load indmax!')
        
        if rospy.has_param('~controller_param/thruster_max'):
            self.thruster_max = rospy.get_param('~controller_param/thruster_max')
        else:
            rospy.logfatal('Fail to load thruster_max')
            raise rospy.ROSException('Fail to load thruster_max!')
        
        if rospy.has_param('~controller_param/Fchangerate'):
            self.Fchangerate = rospy.get_param('~controller_param/Fchangerate')
        else:
            rospy.logfatal('Fail to load Fchangerate')
            raise rospy.ROSException('Fail to load Fchangerate!')

        rospy.loginfo('Success Load ControllerParams!')
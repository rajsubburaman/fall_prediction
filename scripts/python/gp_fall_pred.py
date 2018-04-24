#!/usr/bin/env python
import roslib
import rospy
import numpy as np
import pickle
import sys
from scipy.io import loadmat

from sklearn.gaussian_process import GaussianProcessRegressor
from sklearn.gaussian_process.kernels import (RBF, Matern, ExpSineSquared, RationalQuadratic)
from sklearn.metrics.classification import accuracy_score, log_loss
from sklearn.gaussian_process import GaussianProcessClassifier

from fall_detection.msg import fallState
from fall_detection.srv import *
from std_srvs.srv import Empty
from std_msgs.msg import String



class gp_predictor():

    def __init__(self):

        # ROS services
        self.pause_gazebo = rospy.ServiceProxy("/gazebo/pause_physics", Empty)
        self.gp_server = rospy.Service('GP_FPred_server', select_features, self.gp_fpred_server)

        # ROS subscribers
        self.subs_fall_data = rospy.Subscriber("/bigman/fall_data", fallState, self.falldata_callback)

        # ROS messages
        self.inst_fallData = None

        # Variables
        self.sel_fall = {'feature': '', 'scenario': [1]}
        self.feat_struct = {'CoG': [0, 0, 0, 0], 'IMU': [0.1, 0.5, 0.03, 0.21],
                            'ZMP': [0, 0], 'FPS': [0, 0, 0, 0, 0, 0, 0, 0], 'OPF': [0, 0]}
        self.avg_rang_dat = {'CoG': [], 'IMU': [], 'ZMP': [], 'FPS': [], 'OPF': []}
        self.sel_feat = []
        self.gp_model = None
        self.predicting_flag = False


        # ROS loop
        while not rospy.is_shutdown():
             rospy.wait_for_message("/bigman/fall_data", fallState)
             self.get_features()
             if self.predicting_flag == True:
                self.gp_model.predict(self.sel_feat)
             #self.pause_client()
             rospy.sleep(0.004)

    def falldata_callback(self, msg):
        self.inst_fallData = msg


    def get_features(self):
        self.feat_struct['CoG'] = np.concatenate((self.inst_fallData.position[:],
                                                  self.inst_fallData.velocity[:]), axis=0)
        self.feat_struct['IMU'] = np.concatenate((self.inst_fallData.orientation[:],
                                                  self.inst_fallData.angular_vel[:]), axis=0)
        self.feat_struct['ZMP'] = [self.inst_fallData.zmp[:]]
        self.feat_struct['FPS'] = [self.inst_fallData.Lfeet_force[:],
                                   self.inst_fallData.Rfeet_force[:],
                                   self.inst_fallData.Lfeet_conArea[:],
                                   self.inst_fallData.Rfeet_conArea[:],
                                   self.inst_fallData.rob_conArea[:]]
        self.feat_struct['OPF'] = [self.inst_fallData.OptF_max[:]]

        if self.predicting_flag == True:
           if self.sel_fall['feature'] == 'ALL':
              self.sel_feat = []
              feat_keys = self.feat_struct.keys()
              for j in range(0, len(feat_keys)):
                  temp_feat = self.feat_struct[feat_keys[j]]
                  temp_avg_rang = self.avg_rang_dat[feat_keys[j]]
                  self.sel_feat.append(self.mean_normalize_features(temp_feat, temp_avg_rang))
           else:
               temp_feat = self.feat_struct[self.sel_fall['feature']]
               temp_avg_rang = self.avg_rang_dat[self.sel_fall['feature']]
               self.sel_feat = self.mean_normalize_features(temp_feat, temp_avg_rang)



    def mean_normalize_features(self, _feat, _avg_rang_feat):
        for l in range(0, len(_feat)):
            _feat[l] = (_feat[l] - _avg_rang_feat[l, 0])/_avg_rang_feat[l, 1]
            return _feat


    def gp_fpred_server(self, req):
        self.sel_fall['feature'] = req.feature
        self.sel_fall['scenario'] = req.scenario

        # Load the trained gp model
        model_filename = 'gp_' + req.feature + '_scn' + req.scenario
        self.gp_model = pickle.load(open(self.filepath + model_filename, 'rb'))

        # Load the avg and range data for mean normalizing the incoming data
        av_rang_matfile = 'mat_files/machine_learning/FPred_NTdata_6040_scn' + req.scenario + '_02_av.mat'
        temp_lst = loadmat(self.filepath + av_rang_matfile)
        temp_keys = self.avg_rang_dat.keys()
        pfeat = 0

        # OPF and robConA values need to be swapped in the mat file
        temp_val = temp_lst['avg_range_dat']
        for j in range(0, len(temp_keys)):
            nfeat = len(self.feat_struct[temp_keys[j]])
            nfeat = nfeat + pfeat
            self.avg_rang_dat[temp_keys[j]] = temp_val[pfeat:nfeat, pfeat:nfeat]
            pfeat = nfeat

        self.predicting_flag = True

        return 'Selected' + self.sel_fall['feature'] + 'feature and fall scenario' + self.sel_fall['scenario']


    def pause_client(self):
        rospy.wait_for_service('/gazebo/pause_physics')
        try:
            srv = Empty
            pause_gazebo = rospy.ServiceProxy('/gazebo/pause_physics', srv)
            resp1 = pause_gazebo()
            return resp1
        except rospy.ServiceException as e:
            print("Service call failed: %s" % e)

if __name__ == '__main__':
    rospy.init_node('gp_predictor')
    try:
       ne = gp_predictor()
    except rospy.ROSInterruptException: pass
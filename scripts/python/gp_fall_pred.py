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
        self.feat_struct = {'cog': [0, 0, 0, 0], 'imu': [0.1, 0.5, 0.03, 0.21],
                            'zmp': [0, 0], 'fps': [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], 'opf': [0, 0]}
        self.avg_rang_dat = {'cog': [[], []], 'imu': [[], []], 'zmp': [[], []], 'fps': [[], []], 'opf': [[], []]}
        self.sel_feat = []
        self.feat_keys = ['cog', 'imu', 'zmp', 'fps', 'opf']
        self.gp_model = None
        self.predicting_flag = False
        self.pred_res = 0
        self.pred_prob = []
        self.prob_lst = []
        self.filepath = '/home/rajesh/PhD_Work/Fall_Detection/'


        # ROS loop
        while not rospy.is_shutdown():
             rospy.wait_for_message("/bigman/fall_data", fallState)
             self.get_features()
             if self.predicting_flag == True:
                self.pred_res = self.gp_model.predict(self.sel_feat)
                self.pred_prob = self.gp_model.predict_proba(self.sel_feat)
                s = 'current probability ---'
                print(s)
                print(self.pred_prob[:, 1])
                print(self.pred_res)
                if self.pred_prob[:, 1] >= 0.6:
                   if len(self.prob_lst) < 2.0:
                      self.prob_lst.append(self.pred_prob[:, 1])
                   else:
                      self.prob_lst[-1] = self.pred_prob[:, 1]
                   print(self.prob_lst)
                   av_prob = (sum(self.prob_lst))/2.0
                   s = 'average probability ---'
                   print(s)
                   print(av_prob)
                   if av_prob >= 0.6:
                      self.pred_res = 1
                   else:
                      self.pred_res = 0
                else:
                   self.prob_lst[:] = []
                   self.pred_res = 0
             if self.pred_res == 1:
                s = 'fall predicted !!!'
                print(s)
                self.gp_result_client()
                #self.pause_client()
             s = '---------------------------------------------------------------'
             print(s)
             rospy.sleep(0.004)

    def falldata_callback(self, msg):
        self.inst_fallData = msg


    def get_features(self):
        self.feat_struct['cog'] = np.concatenate((self.inst_fallData.position[:],
                                                  self.inst_fallData.velocity[:]), axis=0)
        self.feat_struct['imu'] = np.concatenate((self.inst_fallData.orientation[:],
                                                  self.inst_fallData.angular_vel[:]), axis=0)
        self.feat_struct['zmp'] = self.inst_fallData.zmp[:]
        self.feat_struct['fps'] = np.concatenate((self.inst_fallData.Lfeet_force[:],
                                                  self.inst_fallData.Rfeet_force[:],
                                                  self.inst_fallData.rob_conArea[:]), axis=0)
        self.feat_struct['opf'] = self.inst_fallData.OptF_max[:]

        if self.predicting_flag == True:
           if self.sel_fall['feature'] == 'all':
              self.sel_feat = []
              for j in range(0, len(self.feat_keys)):
                  temp_feat = self.feat_struct[self.feat_keys[j]]
                  temp_avg_rang = self.avg_rang_dat[self.feat_keys[j]]
                  self.sel_feat.append(self.mean_normalize_features(temp_feat, temp_avg_rang))
           else:
               temp_feat = np.array(self.feat_struct[self.sel_fall['feature']])
               #s = 'before mean normalization'
               #print(s)
               #print(temp_feat)
               temp_avg_rang = np.array(self.avg_rang_dat[self.sel_fall['feature']])
               self.sel_feat = self.mean_normalize_features(temp_feat, temp_avg_rang)
               #s = 'avg range data:'
               #print(s)
               #print(temp_avg_rang)

    def mean_normalize_features(self, _feat, _avg_rang_feat):
        s = 'raw feature:'
        print(s)
        print(_feat)
        for l in range(0, len(_feat)):
            _feat[l] = (_feat[l] - _avg_rang_feat[l, 0])/_avg_rang_feat[l, 1]
        _feat = _feat.reshape(1, -1)
        sel_feat_size = np.size(self.avg_rang_dat[self.sel_fall['feature']], 0)
        sel_feat_size = 6
        temp = np.ndarray(shape=(1, sel_feat_size), dtype=float, order='C')
        #temp[:, :sel_feat_size] = _feat[:, :sel_feat_size]
        temp[:, :3] = _feat[:, 6:9]
        temp[:, 3:6] = _feat[:, 15:18]
        temp = temp.reshape(1, -1)
        s = 'mean normalized:'
        print(s)
        print(_feat)
        s = 'selected features for prediction'
        print(s)
        print(temp)
        return temp

    def gp_fpred_server(self, req):
        self.sel_fall['feature'] = req.feature
        self.sel_fall['scenario'] = req.scenario

        # Load the trained gp model
        model_filename = 'gp_' + req.feature + '_scn_m' + str(req.scenario)
        print(model_filename)
        self.gp_model = pickle.load(open(self.filepath + model_filename, 'rb'))
        print(self.gp_model.kernel_)
        # Load the avg and range data for mean normalizing the incoming data
        av_rang_matfile = 'mat_files/machine_learning/FPred_NTdata_6040_scn' + str(req.scenario) + '_tempM250_170618_av.mat'
        temp_lst = loadmat(self.filepath + av_rang_matfile)
        pfeat = 0

        # OPF and robConA values need to be swapped in the mat file
        temp_val = temp_lst['avg_range_dat']
        for j in range(0, len(self.feat_keys)):
            print(len(self.feat_struct[self.feat_keys[j]]))
            indiv_feat = len(self.feat_struct[self.feat_keys[j]])
            nfeat = indiv_feat + pfeat
            self.avg_rang_dat[self.feat_keys[j]][:] = temp_val[pfeat:nfeat][:]
            print(self.feat_keys[j])
            print(self.avg_rang_dat[self.feat_keys[j]][:])
            pfeat = nfeat

        self.predicting_flag = True
        #self.pause_client()
        return 'Selected' + ' ' + self.sel_fall['feature'] + ' ' + 'feature and fall scenario' + ' ' + str(self.sel_fall['scenario'])

    def pause_client(self):
        rospy.wait_for_service('/gazebo/pause_physics')
        try:
            srv = Empty
            pause_gazebo = rospy.ServiceProxy('/gazebo/pause_physics', srv)
            resp1 = pause_gazebo()
            return resp1
        except rospy.ServiceException as e:
            print("Service call failed: %s" % e)

    def gp_result_client(self):
        rospy.wait_for_service('gp_prediction_srv')
        gp_res_proxy = rospy.ServiceProxy('gp_prediction_srv', gp_prediction)
        try:
           req1 = gp_prediction()
           req1.pred_success = self.pred_res
           resp1 = True
           resp1 = gp_res_proxy(self.pred_res)
        except rospy.ServiceException as e:
            print("Service call failed: %s" % e)


if __name__ == '__main__':
    rospy.init_node('gp_predictor')
    try:
       ne = gp_predictor()
    except rospy.ROSInterruptException: pass

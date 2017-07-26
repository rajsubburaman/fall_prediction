#ifndef _FALL_DETECTION_MOD_H
#define _FALL_DETECTION_MOD_H

#include <iostream>
#include <fstream>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/src/Core/DenseBase.h>
#include "ros/ros.h"
#include "std_msgs/String.h"
#include "std_msgs/Float64.h"
#include <std_msgs/Float32.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_srvs/Empty.h>
#include <fall_detection/PushStructCmd.h>
#include <fall_detection/FpredParam.h>
#include <sensor_msgs/JointState.h>
#include <gazebo_msgs/ModelStates.h>
#include <sensor_msgs/Imu.h>
#include <gazebo_msgs/ContactsState.h>
#include <gazebo_msgs/LinkStates.h>
#include <geometry_msgs/WrenchStamped.h>
#include <sstream>
#include <iostream>
#include <urdf/model.h>
#include <rbdl/rbdl_config.h>
#include <rbdl/rbdl.h>
#include <rbdl/Model.h>
#include <rbdl/addons/urdfreader/urdfreader.h>
#include <rbdl/Joint.h>
#include <Robot_Model.h>
#include <dataFilter.h>
#include <KalmanFilter.h>
#include <map>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>

#include <tf/tf.h>
#include "kdl_conversions/kdl_msg.h" //backwards compatability for deprecated methods
#include "tf/transform_datatypes.h"
#include "kdl/frames.hpp"

#include <random>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PolygonStamped.h>
#include <fall_detection/fallState.h>
#include <fall_detection/RvizMarkers.h>
#include <fall_detection/MultiArray.h>
#include <custom_msg/RvizMarkersSep.h>
#include <custom_srvs/InitCtrlFall.h>

using namespace RigidBodyDynamics;
using namespace Eigen;
using namespace cv;

static const std::string OPENCV_WINDOW = "Optical Flow";

class fall_detection_mod
{
private:
    // Nodel handle
    ros::NodeHandle n;

    // Subscribers
    ros::Subscriber sub1, sub2, sub3, sub4, sub5, sub6, sub7, sub8, sub9, sub10;

    // Publishers
    ros::Publisher pub1, pub2, pub3, rviz_pub;
    ros::Publisher larm_1, larm_2, larm_3, larm_4, larm_5, larm_6, larm_7,
                   rarm_1, rarm_2, rarm_3, rarm_4, rarm_5, rarm_6, rarm_7,
                   lleg_1, lleg_2, lleg_3, lleg_4, lleg_5, lleg_6,
                   rleg_1, rleg_2, rleg_3, rleg_4, rleg_5, rleg_6,
                   torso_1, torso_2, torso_3, neck_1, neck_2;

    // Services
    ros::ServiceServer apply_force, set_fpred_param;
    ros::ServiceClient pause_Sim, act_CtrlFall, Deact_CtrlFall;

    // Sensor msgs
    sensor_msgs::JointState sen_jnt;
    sensor_msgs::JointState sen_Pjnt;
    gazebo_msgs::LinkStates sen_lnkSt;
    gazebo_msgs::ModelStates sen_baseSt;
    sensor_msgs::Imu sen_IMU;
    geometry_msgs::Wrench sen_LFT, sen_RFT;
    gazebo_msgs::ContactsState sen_LCon, sen_RCon, sen_PCon;
    sensor_msgs::ImageConstPtr camL_img;
    geometry_msgs::PolygonStamped sen_Polyg;


    Model rob_mod;
    Robot_Model *robot1 = NULL;
    dataFilter *senData_filt = NULL;
    kalmanFilter *fp_kalman_filt = NULL;
    Joint rob_jnt;

    VectorXd Q, Qd, Qdd;
    VectorXd Q_sense, Qd_sense, IMU_sense, R_FT_sense, L_FT_sense, R_PR_sense, L_PR_sense, zk_vec;
    Vector3d robCOM, CoG_vel, CoG_vel_dt, CoG_Acc, rob_ZMP, set_Vel;
    Vector3d Lf_conPos_Uthres, Lf_conPos_Lthres, Rf_conPos_Uthres, Rf_conPos_Lthres, Pf_mag, Capture_point;
    Vector2d dist_Vel, velLimit, Mtime_Limit;
    MatrixXd lft_SupPolygon, rft_SupPolygon, rob_SupPolygon, norm_mat, thres_mat, footThres;

    std::vector<Vector3d> link_vel;
    std::vector<VectorXd> lft_Force;
    std::vector<MatrixXd> lft_senBlks;
    std::vector<MatrixXd> rft_senBlks;
    std::vector<Vector3d> temp_RfConPos;
    std::vector<Vector3d> temp_LfConPos;
    std::vector<Vector3d> vel_d;
    std::map<std::string, double> jnt_angs;
    std::map<std::string, double> jnt_vels;

    VectorXd Rob_Orient, xk_1;
    std::vector<unsigned int> Lact_senBlks;
    std::vector<unsigned int> Ract_senBlks;
    std::vector<unsigned int> con_state;
    std::vector<VectorXi> con_statePos;
    std::vector<double> Max_fall_indicator;
    std::vector<double> Min_fall_indicator;
    std::vector<double> rob_ftArea;
    std::vector<double> F_ind;
    std::vector<double> ini_vec;
    std::vector<Vector3d> Pforce_mag;
    std::vector<double> Pf_set;
    std::ofstream outfile;
    std::string thres_filepath;
    std::string rob_chain[31];

    double dt,t1,t2;
    double Pforce, Zpos, Pangle;
    double lft_Area, rft_Area;
    double tol, con_ratio, con_datSize, indThres;
    double ros_time, fpred_time, fdetect_time, dist_det, velC_size;
    unsigned int monitor_bwidth, retract_ram;
    unsigned int dataCount, threshold_set, dist_dir,vel_dcount;
    unsigned int Rft_force_mon, Lft_force_mon, ext_Lft_con, ext_Rft_con, Mcon;

    unsigned int fcount;
    int rcount;
    bool push_rob;

    double m_w, h_w, h_t;
    double h_frate,Pfrate,h_frate_ac,h_frate_zmp,h_frate_of;
    double m_frate,m_frate_zmp,m_frate_of;
    double imu_wt,con_wt,cg_wt,zmp_wt,vis_wt,cap_wt;

    Mat gray, prevGray, opt_image;
    std::vector<cv::Point2f> points[2];
    int MAX_COUNT;
    float pixel_size;
    bool needToInit;
    double op_flow;

    struct Contact
    {
        std::vector<Vector3d> Pos;
        std::vector<Vector3d> Normal;
        std::vector<Vector3d> Force;
        std::vector<std::string> Name;
    };

    struct UnFiltData
    {
        std::vector<Vector3d> ufilt_CGpos;
        std::vector<Vector3d> ufilt_CGvel;
        std::vector<Vector3d> ufilt_CGacc;
        std::vector<Vector3d> ufilt_IMUorient;
        std::vector<Vector3d> ufilt_IMUangvel;
        std::vector<Vector3d> ufilt_IMUlinacc;
        std::vector<Vector3d> ufilt_ZMP;
        std::vector<Vector3d> ufilt_lft_Force;
        std::vector<Vector3d> ufilt_rft_Force;
        std::vector<double> ufilt_opt_flow;
        std::vector<double> ufilt_lft_conArea;
        std::vector<double> ufilt_rft_conArea;
    };

    struct FiltData
    {
        MatrixXd filt_CGpos;
        MatrixXd filt_CGvel;
        MatrixXd filt_CGacc;
        MatrixXd filt_IMUorient;
        MatrixXd filt_IMUangvel;
        MatrixXd filt_IMUlinacc;
        MatrixXd filt_ZMP;
        MatrixXd filt_lft_Force;
        MatrixXd filt_rft_Force;
        VectorXd filt_lft_conArea;
        VectorXd filt_rft_conArea;
        VectorXd filt_opt_flow;
    };

    struct Thresholds
    {
        std::vector<double> CGPos_lmt;
        std::vector<double> CGVel_lmt;
        std::vector<double> CGAcc_lmt;
        std::vector<double> IMUorient_lmt;
        std::vector<double> IMUangvel_lmt;
        std::vector<double> IMUlinacc_lmt;
        std::vector<double> ZMP_lmt;
        double Lft_force_lmt;
        double Rft_force_lmt;
        double Lft_area_lmt;
        double Rft_area_lmt;
        double Lfq_Con;
        double Rfq_Con;
        double LftF_grad;
        double RftF_grad;
        double OpF_vel;
        double OpF_grad;
    };

    Contact LfCon, RfCon, PfCon;
    UnFiltData rob_unfiltData;
    FiltData rob_filtData;
    Thresholds max_thres, min_thres, max_thres1, min_thres1,
               max_thres2, min_thres2, max_thres3, min_thres3,
               max_thres4, min_thres4;
    fall_detection::fallState fallData;
    fall_detection::RvizMarkers rvizData;
    custom_msg::RvizMarkersSep rvizD;

public:

      unsigned int fall_predict, fall_detect, pause_node;
      fall_detection_mod(Model model0);
      ~fall_detection_mod();
      void get_iniParam(const char* filename);
      void init_Param();
      void init_Subs();
      void init_Pubs();
      void init_Srvs();
      void clear_thresData(Thresholds &d_thres);
      void set_thresholds();
      void Init();      
      void Extract_data();
      void Filter_data();
      void Publish_data();
      void Retract_force();
      void UpdateSim_timestep();

      void print_MatVec(const char* filename,
                        const std::vector<Vector3d> &mat);

      void print_Vec2(const char* filename,
                      const std::vector<unsigned int> &vec2);

      void print_Vec3(const char* filename,
                      const std::vector<VectorXi> &vec3);

      void print_Vec4(const char *filename,
                      const std::vector<double> &vec4);

      void print_Mat(const char* filename,
                     const MatrixXd &mat);

      void print_MatV(const char* filename,
                      const VectorXd &vec);

      void print_falldata(const char* filename);

      double sDeviation(const VectorXd &inVec);

      void fsole_proj(Vector3d &dist_vec,
                      Vector3d &sole_vec,
                      Vector3d &con_vec);

      void updateVec(std::vector<Vector3d> &ufilt_data,
                     Vector3d &inst_data);

      void thres_struct_mat(Thresholds &dat_thres,
                            unsigned int &pos);

      void thres_mat_struct(VectorXd &dat_vec,
                            const char *thres_type);

      void motion_vec(Vector4d &v_angle);
      void recal_threshold(Vector4d &v_angle);
      void det_montime();

      double normalize_vel(const double &inst_val,
                           const double &max_val,
                           const double &min_val);

      double normalize_data(const double &inst_val,
                            const double &max_val,
                            const double &min_val);

      double normalize_data2(const double &inst_val2,
                             const double &max_val2,
                             const double &min_val2);

      double normalize_ind(const double &IMU_ind,
                           const double &CON_ind,
                           const double &maxIMU_ind,
                           const double &maxCON_ind);

      double normIndiv_ind(const VectorXd &pos_ind,
                           const VectorXd &neg_ind);

      void filter_dataM(const std::vector<Vector3d> &_sen_data,
                        const double &_h_w,
                        const double &_m_w,
                        MatrixXd &fdat_mat);

      void filter_dataV(const std::vector<double> &_sen_data,
                        const double &_h_w,
                        const double &_m_w,
                        VectorXd &fdat_vec);

      VectorXd gradient(const VectorXd &filt_data);

      void Get_threshold(const char *filename,
                         std::string &thres_type);

      void add_noise(Vector3d &data,
                     const double &mean,
                     const double &std_dev);

      void Set_fallindV2(const Vector3d &inst_vec,
                         const std::vector<double> &Ulmt_vec,
                         const std::vector<double> &Llmt_vec,
                         const unsigned int vsize,
                         const double &int_wt,
                         const char *RelOp);

      void Set_fallindD(const double &inst_val,
                        const double &lmt_val,
                        const double &c_modf,
                        const char *RelOp);

      void Set_fallindV(const Vector3d &inst_val,
                        const std::vector<double> &lmt_val,
                        const unsigned int vsize,
                        const char *RelOp);

      void Foot_conMonitor(unsigned int &Lfoot_Ocon,
                           unsigned int &Rfoot_Ocon);

      void Get_footFallindD(const double &F_grad,
                            const double &Fg_Llmt,
                            const double &Fg_Ulmt,
                            const double &A_grad,
                            const double &Ag_lmt,
                            const double &Am);

      void actJoints_Callback(const sensor_msgs::JointState &msg_Ajnt);
      void baseJoints_Callback(const gazebo_msgs::ModelStates &msg_Bjnt);
      void IMU_Callback(const sensor_msgs::Imu &msg_Imu);
      void L_FT_Callback(const geometry_msgs::WrenchStamped &msg_LFT);
      void R_FT_Callback(const geometry_msgs::WrenchStamped &msg_RFT);
      void L_PR_Callback(const gazebo_msgs::ContactsState &msg_LPR);
      void R_PR_Callback(const gazebo_msgs::ContactsState &msg_RPR);
      void Trans_Platform_Callback(const sensor_msgs::JointState &msg_APjnt);

      bool Push(fall_detection::PushStructCmd::Request &req,
                fall_detection::PushStructCmd::Response &resp);

      bool Set_FpredParam(fall_detection::FpredParam::Request &req,
                          fall_detection::FpredParam::Response &resp);

      void PF_callback(const gazebo_msgs::ContactsState &msg_PF);
      void SupPolyg_callback(const geometry_msgs::PolygonStamped &msg_SupPolyg);
      void OptFlow_image();
      void LeftCam_Callback(const sensor_msgs::ImageConstPtr &msg_img);
      void visionNode_Callback(const std_msgs::Float64 &msg_flow);
      void capture_point();
      void cfall_server();
      void Dcfall_server();
};
#endif

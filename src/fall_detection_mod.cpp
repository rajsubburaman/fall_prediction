#include <fall_detection_mod.h>
//#include <fstream>
//#include <iostream>
//#include <sstream>
//#include <math.h>
//#include <Eigen/SVD>
//#include <string>
#include <opencv2/video/tracking.hpp>
//#include <opencv2/imgproc/imgproc.hpp>
//#include <opencv2/highgui/highgui.hpp>
//#include <fall_detection/fallState.h>

#define DEG2RAD    (M_PI/180.0)

/* This is fall_det_supPolygon branch */
fall_detection_mod::fall_detection_mod(Model model0)
{
    rob_mod = model0;
    Q = VectorXd::Zero(rob_mod.dof_count);
    Qd = VectorXd::Zero(rob_mod.dof_count);
    Qdd = VectorXd::Zero(rob_mod.dof_count);

    robot1 = new Robot_Model(rob_mod,Q,Qd);
    senData_filt = new dataFilter();
}

fall_detection_mod::~fall_detection_mod()
{
    cv::destroyWindow(OPENCV_WINDOW);
}

void fall_detection_mod::Init()
{
    std::cout<<"-------------------------------------Enters initialization module --------------------------"<<std::endl;
    init_Param();
    init_Subs();
    init_Pubs();
    init_Srvs();
    set_thresholds();
    /*VectorXd x(20);
    x <<0.1885,0.1596,0.1058,	0.0584,	0.1885,	0.1886,	0.0935,	0.0669,	0.0449,	0.0255,	-0.1304,
        0.0686,	0.0960,	0.0960,	0.1318,	0.1837,	0.1897,	0.1064,	0.1608,	0.1896;
    VectorXd y(20);
    y <<0.2727,	0.2727,	0.2726,	0.2726,	0.2287,	0.1127,	0.1126,	0.1126,	0.1126,	0.1126,	-0.2723,
        -0.1128,-0.1129,-0.1129,-0.1130,-0.1132,-0.2281,-0.2730,-0.2731,-0.2732;
    std::cout<<"No problem until here"<<std::endl;
    VectorXd z(20);
    z.setConstant(20,0.345);

    MatrixXd leftX = MatrixXd::Zero(10,3);
    leftX.col(0) = x.head(10);
    leftX.col(1) = y.head(10);
    leftX.col(2) = z.head(10);
    MatrixXd rightX = MatrixXd::Zero(10,3);
    rightX.col(0) = x.tail(10);
    rightX.col(1) = y.tail(10);
    rightX.col(2) = z.tail(10);
    MatrixXd check_Polyg;
    robot1->Get_SupPolygon2(leftX,rightX,check_Polyg);
    std::cout<<"Support Polygon: "<<std::endl;
    std::cout<<check_Polyg<<std::endl;*/

    double total_mass;
    Vector3d CoG(0.0,0.0,0.0);
    /*Q(8) = -0.28; Q(9) = 0.53; Q(10) = -0.28; Q(14) = -0.28; Q(15) = 0.53; Q(16) = -0.28;
    Q(22) = 0.09; Q(23) = 0.28; Q(24)= -1.05; Q(25)= -1.52; Q(27) = 1.23;
    Q(31) = -0.12; Q(32)= -0.26; Q(33)= -1.05; Q(34)= 1.52; Q(36) = -1.22;*/
    robot1->Get_COG(Q,Qd,total_mass,CoG);
    std::cout<<"Robot's static CoG: "<<CoG<<std::endl;
    //senData_filt->FiltCheck();
}

void fall_detection_mod::init_Param()
{
    dt = 0.001;
    t1 = 0;
    push_rob = false;
    dataCount = 0;
    monitor_bwidth = 50;
    rcount = 49;
    tol = 0.01;
    m_w = 51.0; h_w = 21.0; h_t = 1.0;
    con_ratio = 1.025; Mcon = 10;

    Q_sense = VectorXd::Zero(rob_mod.dof_count);
    Qd_sense = VectorXd::Zero(rob_mod.dof_count);

    IMU_sense = VectorXd::Zero(10);
    L_FT_sense = VectorXd::Zero(6);
    R_FT_sense = VectorXd::Zero(6);
    CoG_vel_dt.setZero(3);
    lin_vel.setZero(3);
    set_Vel.setZero(3);
    Lf_conPos_Uthres.setZero(3);
    Lf_conPos_Lthres.setZero(3);
    Rf_conPos_Uthres.setZero(3);
    Rf_conPos_Lthres.setZero(3);
    dist_Vel.setZero(2);
    Rob_Orient = VectorXd::Zero(2);
    Capture_point.setZero(3);

    unsigned int Jnt_size = rob_mod.dof_count-6;
    sen_jnt.position.reserve(Jnt_size);
    sen_jnt.velocity.reserve(Jnt_size);

    //h_frate = 51; h_frate_ac = 121; h_frate_zmp = 201; Pfrate = 11;
    //m_frate = 31; m_frate_zmp = 81;

    //h_frate = 11; h_frate_ac = 21; h_frate_zmp = 51; Pfrate = 11;
    //m_frate = 11; m_frate_zmp = 41;

    h_frate = 5; h_frate_ac = 5; h_frate_zmp = 21; Pfrate = 5; h_frate_of = 21;
    m_frate = 5; m_frate_zmp = 21; m_frate_of = 21;

    cg_wt = 0.0;//0.175;
    zmp_wt = 0.0;//0.05;
    imu_wt = 0.0;//0.125;
    con_wt = 1.0;//0.4;
    vis_wt = 0.0;//0.25; // 0.3, 0.1, 0.3, 0.3

    threshold_set = 0;
    dist_dir = 0;
    Pangle = 0.0;
    retract_ram = 0; fcount = 0;
    fall_predict = 0; fall_detect = 0;
    ext_Lft_con = 0; ext_Rft_con = 0;
    norm_mat.resize(4,3);
    norm_mat << 1, 0, 0,
            0, 1, 0,
            -1, 0, 0,
            0, -1, 0;

    thres_mat = MatrixXd::Zero(30,4);

    cv::namedWindow(OPENCV_WINDOW,WINDOW_NORMAL);
    MAX_COUNT = 50;
    pixel_size = 0.264; // in mm
    needToInit = true;

    std::string temp_chain[] = {"LHipLat","LHipYaw","LHipSag","LKneeSag","LAnkSag","LAnkLat"
                                "RHipLat","RHipYaw","RHipSag","RKneeSag","RAnkSag","RAnkLat",
                                "WaistLat","WaistSag","WaistYaw","LShSag","LShLat","LShYaw",
                                "LElbj","LForearmPlate","LWrj1","LWrj2","NeckYawj","NeckPitchj",
                                "RShSag","RShLat","RShYaw","RElbj","RForearmPlate","RWrj1","RWrj2"} ;
    for(unsigned int i=0; i<31; i++)
    {
        rob_chain[i] = temp_chain[i];
    }
}

// ROS Subscribers initialization
void fall_detection_mod::init_Subs()
{
    if(USE_REAL_SYSTEM)
    {
        sub1 = n.subscribe("joint_states", 1, &fall_detection_mod::actJoints_Callback, this);
        sub3 = n.subscribe("bigman/sensor/IMU", 1, &fall_detection_mod::IMU_Callback, this);
        sub9 = n.subscribe("multisense/camera/left/image_raw", 1, &fall_detection_mod::LeftCam_Callback, this);
    }
    else
    {
    sub1 = n.subscribe("bigman/joint_states", 25, &fall_detection_mod::actJoints_Callback, this);
    sub2 = n.subscribe("gazebo/model_states", 25, &fall_detection_mod::baseJoints_Callback, this);
    sub3 = n.subscribe("bigman/sensor/IMU", 25, &fall_detection_mod::IMU_Callback, this);
    sub4 = n.subscribe("bigman/sensor/ft_sensor/LAnkle", 1, &fall_detection_mod::L_FT_Callback, this);
    sub5 = n.subscribe("bigman/sensor/ft_sensor/RAnkle", 1, &fall_detection_mod::R_FT_Callback, this);
    sub6 = n.subscribe("bigman/sensor/bumper/LFoot_bumper", 1, &fall_detection_mod::L_PR_Callback, this);
    sub7 = n.subscribe("bigman/sensor/bumper/RFoot_bumper", 1, &fall_detection_mod::R_PR_Callback, this);
    //sub8 = n.subscribe("gazebo/link_states",1, &fall_detection_mod::lnState_Callback, this);
    sub8 = n.subscribe("pushstruct/sensor/bumper/Link2_bumper", 1, &fall_detection_mod::PF_callback, this);
    sub9 = n.subscribe("multisense/camera/left/image_raw", 1, &fall_detection_mod::LeftCam_Callback, this);
    //sub10 = n.subscribe("support_polygon", 1, &fall_detection_mod::SupPolyg_callback, this);
    }
}

// ROS Publishers initialization
void fall_detection_mod::init_Pubs()
{
    if(USE_REAL_SYSTEM)
    {
        pub1 = n.advertise<fall_detection::fallState>("bigman/fall_data",1);
    }
    else
    {
    pub1 = n.advertise<fall_detection::fallState>("bigman/fall_data",1);
    pub2 = n.advertise<std_msgs::Float64>("pushstruct/joint1_position_controller/command",1);
    pub3 = n.advertise<std_msgs::Float64>("pushstruct/joint2_position_controller/command",1);
    rviz_pub = n.advertise<custom_msg::RvizMarkersSep>("bigman/rviz_data",1);

    larm_1 = n.advertise<std_msgs::Float64>("bigman/LShSag_position_controller/command",1);
    larm_2 = n.advertise<std_msgs::Float64>("bigman/LShLat_position_controller/command",1);
    larm_3 = n.advertise<std_msgs::Float64>("bigman/LShYaw_position_controller/command",1);
    larm_4 = n.advertise<std_msgs::Float64>("bigman/LElbj_position_controller/command",1);
    larm_5 = n.advertise<std_msgs::Float64>("bigman/LForearmPlate_position_controller/command",1);
    larm_6 = n.advertise<std_msgs::Float64>("bigman/LWrj1_position_controller/command",1);
    larm_7 = n.advertise<std_msgs::Float64>("bigman/LWrj2_position_controller/command",1);

    rarm_1 = n.advertise<std_msgs::Float64>("bigman/RShSag_position_controller/command",1);
    rarm_2 = n.advertise<std_msgs::Float64>("bigman/RShLat_position_controller/command",1);
    rarm_3 = n.advertise<std_msgs::Float64>("bigman/RShYaw_position_controller/command",1);
    rarm_4 = n.advertise<std_msgs::Float64>("bigman/RElbj_position_controller/command",1);
    rarm_5 = n.advertise<std_msgs::Float64>("bigman/RForearmPlate_position_controller/command",1);
    rarm_6 = n.advertise<std_msgs::Float64>("bigman/RWrj1_position_controller/command",1);
    rarm_7 = n.advertise<std_msgs::Float64>("bigman/RWrj2_position_controller/command",1);

    lleg_1 = n.advertise<std_msgs::Float64>("bigman/LHipLat_position_controller/command",1);
    lleg_2 = n.advertise<std_msgs::Float64>("bigman/LHipYaw_position_controller/command",1);
    lleg_3 = n.advertise<std_msgs::Float64>("bigman/LHipSag_position_controller/command",1);
    lleg_4 = n.advertise<std_msgs::Float64>("bigman/LKneeSag_position_controller/command",1);
    lleg_5 = n.advertise<std_msgs::Float64>("bigman/LAnkSag_position_controller/command",1);
    lleg_6 = n.advertise<std_msgs::Float64>("bigman/LAnkLat_position_controller/command",1);

    rleg_1 = n.advertise<std_msgs::Float64>("bigman/RHipLat_position_controller/command",1);
    rleg_2 = n.advertise<std_msgs::Float64>("bigman/RHipYaw_position_controller/command",1);
    rleg_3 = n.advertise<std_msgs::Float64>("bigman/RHipSag_position_controller/command",1);
    rleg_4 = n.advertise<std_msgs::Float64>("bigman/RKneeSag_position_controller/command",1);
    rleg_5 = n.advertise<std_msgs::Float64>("bigman/RAnkSag_position_controller/command",1);
    rleg_6 = n.advertise<std_msgs::Float64>("bigman/RAnkLat_position_controller/command",1);

    torso_1 = n.advertise<std_msgs::Float64>("bigman/WaistLat_position_controller/command",1);
    torso_2 = n.advertise<std_msgs::Float64>("bigman/WaistSag_position_controller/command",1);
    torso_3 = n.advertise<std_msgs::Float64>("bigman/WaistYaw_position_controller/command",1);

    neck_1 = n.advertise<std_msgs::Float64>("bigman/NeckYawj_position_controller/command",1);
    neck_2 = n.advertise<std_msgs::Float64>("bigman/NeckPitchj_position_controller/command",1);
    }
}

// ROS Service initialization
void fall_detection_mod::init_Srvs()
{
    apply_force = n.advertiseService("Push",&fall_detection_mod::Push,this);
    pause_Sim = n.serviceClient<std_srvs::Empty>("gazebo/pause_physics");
}

// To clear the Threshold data structure
void fall_detection_mod::clear_thresData(Thresholds &d_thres)
{
    d_thres.CGAcc_lmt.clear();
    d_thres.CGPos_lmt.clear();
    d_thres.CGVel_lmt.clear();
    d_thres.IMUangvel_lmt.clear();
    d_thres.IMUlinacc_lmt.clear();
    d_thres.IMUorient_lmt.clear();
    d_thres.ZMP_lmt.clear();

}

// Reading the threshold for 4 major scenarios
void fall_detection_mod::set_thresholds()
{
    std::string full_name;
    const char *c;
    std::string thres_type[] = {"max","min"};
    std::string p_name = "/home/rajesh/catkin_ws/src/fall_detection/src/";
    // For without balancing controller use max_limitNV/min_limitNV.txt
    std::string max_fname[] = {"max_Tlimit_C1.txt","max_Tlimit_C2.txt","max_Tlimit_C3.txt","max_Tlimit_C4.txt"};
    std::string min_fname[] = {"min_Tlimit_C1.txt","min_Tlimit_C2.txt","min_Tlimit_C3.txt","min_Tlimit_C4.txt"};


    for(unsigned int j=0;j<4;j++)
    {
        full_name = p_name + max_fname[j];
        c = full_name.c_str();
        Get_threshold(c,thres_type[0]);

        full_name = p_name + min_fname[j];
        c = full_name.c_str();
        Get_threshold(c,thres_type[1]);

        if(j==0)
        {
            max_thres1 = max_thres;
            min_thres1 = min_thres;

            clear_thresData(max_thres);
            clear_thresData(min_thres);
        }
        else if(j==1)
        {
            max_thres2 = max_thres;
            min_thres2 = min_thres;

            clear_thresData(max_thres);
            clear_thresData(min_thres);
        }
        else if(j==2)
        {
            max_thres3 = max_thres;
            min_thres3 = min_thres;

            clear_thresData(max_thres);
            clear_thresData(min_thres);
        }
        else
        {
            max_thres4 = max_thres;
            min_thres4 = min_thres;

            clear_thresData(max_thres);
            clear_thresData(min_thres);
        }
    }

    Get_threshold("/home/rajesh/catkin_ws/src/fall_detection/src/max_Tlimit_C1.txt",thres_type[0]);
    Get_threshold("/home/rajesh/catkin_ws/src/fall_detection/src/min_Tlimit_C1.txt",thres_type[1]);
}

// For printing vectors of Vector3d to a file
void fall_detection_mod::print_MatVec(const char* filename,const std::vector<Vector3d> &mat)
{
    std::ofstream outfile;
    outfile.open(filename, std::ios_base::app);
    for(unsigned int i=0;i<mat.size();i++)
    {
        for(unsigned int j=0;j<3;j++){

            outfile << mat[i](j)<<" ";
        }
        outfile<<"\n";
    }
}

// For printing vector of unsigned int to a file
void fall_detection_mod::print_Vec2(const char *filename, const std::vector<unsigned int> &vec2)
{
    std::ofstream outfile;
    outfile.open(filename, std::ios_base::app);
    for(unsigned int i=0;i<vec2.size();i++)
    {
        outfile << vec2[i]<<"\n";

    }
}

// For printing vector of VectorXi to a file
void fall_detection_mod::print_Vec3(const char *filename, const std::vector<VectorXi> &vec3)
{
    unsigned int vsize = 0;
    std::ofstream outfile;
    outfile.open(filename, std::ios_base::app);
    for(unsigned int i=0;i<vec3.size();i++)
    {
        vsize = vec3[i].size();
        for(unsigned int j=0; j<vsize; j++)
        {
            outfile << vec3[i](j)<<" ";
        }
        outfile <<"\n";
    }
}

// For printing vector of double to a file
void fall_detection_mod::print_Vec4(const char *filename, const std::vector<double> &vec4)
{
    std::ofstream outfile;
    outfile.open(filename, std::ios_base::app);
    for(unsigned int i=0;i<vec4.size();i++)
    {
        outfile << vec4[i]<<" ";
    }
    outfile <<"\n";
}


// For printing Matrix to a file
void fall_detection_mod::print_Mat(const char* filename,const MatrixXd &mat)
{
    std::ofstream outfile;
    outfile.open(filename, std::ios_base::app);
    for(unsigned int i=0;i<mat.rows();i++){
        for(unsigned int j=0;j<mat.cols();j++){

            outfile << mat(i,j)<<" ";
        }
        outfile<<"\n";
    }
}

// For printing VectorXd to a file
void fall_detection_mod::print_MatV(const char* filename,const VectorXd &vec)
{
    std::ofstream outfile;
    outfile.open(filename, std::ios_base::app);
    for(unsigned int i=0;i<vec.size();i++)
    {
        outfile << vec(i)<<"\n";

    }
}

void fall_detection_mod::print_falldata(const char *filename)
{
    std::ofstream outfile;
    outfile.open(filename, std::ios_base::app);
    //outfile << Pforce <<" "<< Zpos<<" ";
    outfile << Rob_Orient(0)<<" "<<Rob_Orient(1)<<" ";
    outfile << fpred_time <<" ";
    outfile << fdetect_time <<" ";
    outfile << fdetect_time - fpred_time <<" ";
    outfile <<"\n";
}

// Computes standard deviation given a VectorXd
double fall_detection_mod::sDeviation(const VectorXd &inVec)
{   
    double mean = 0.0, sum_dev = 0.0;
    mean = inVec.sum()/inVec.size();

    for(unsigned int j=0;j<inVec.size();j++)
    {
        sum_dev+=(inVec(j)-mean)*(inVec(j)-mean);
    }

    return (sqrt(sum_dev/inVec.size()));
}

void fall_detection_mod::UpdateSim_timestep()
{
    t2 = ros::Time::now().toSec();
    dt = t2-t1;
    t1=t2;
}

// Computes the projection of foot sole position on the xy plane
void fall_detection_mod::fsole_proj(Vector3d &dist_vec, Vector3d &sole_vec, Vector3d &con_vec)
{
    Vector3d temp(0.0,0.0,0.0);
    double Rh = 1.1273;
    /*double ang_x = 0.0, ang_y = 0.0;
    ang_x = atan(std::abs(sole_vec(2)-con_vec(2))/std::abs(con_vec(0)-sole_vec(0)));
    temp = sole_vec;
    temp(0) = sqrt(pow(sole_vec(2)-con_vec(2),2.0)+pow(con_vec(0)-sole_vec(0),2.0));
    std::cout<<"x foot_pos: "<<temp(0)<<std::endl;
    if(con_vec(0)<0.0)
        temp(0) = -temp(0);
    //temp(0) = (con_vec(0)-sole_vec(0))/cos(ang_x);

    ang_y = atan(std::abs(sole_vec(2)-con_vec(2))/std::abs(con_vec(1)-sole_vec(1)));
    temp(1) = sqrt(pow(sole_vec(2)-con_vec(2),2.0)+pow(con_vec(1)-sole_vec(1),2.0));
    if(con_vec(1)<0.0)
        temp(1) = -temp(1);
    std::cout<<"y foot_pos: "<<temp(1)<<std::endl;*/
    Matrix3d Rotz;
    Rotz << cos(Q_sense(5)), -sin(Q_sense(5)), 0,
            sin(Q_sense(5)), cos(Q_sense(5)), 0,
            0, 0, 1;
    Vector3d trans_mot (0.0,0.0,0.0);
    //if((std::abs(Q_sense(3))<=0.015))
    trans_mot(1) = Q_sense(1)+(Rh*sin(Q_sense(3))); // '+' sign because tilting in +ve X axis moves the body in -ve Y direction.
    // else
    //   trans_mot(1) = 0;

    //if((std::abs(Q_sense(4))<=0.015))
    trans_mot(0) = Q_sense(0)-(Rh*sin(Q_sense(4)));
    //else
    //   trans_mot(0) = 0;


    temp = (Rotz.transpose())*(con_vec-trans_mot);
    //temp(0) = temp(0) + 0.01;
    temp(2) = con_vec(2);
    dist_vec = temp;
}

// Updates the vector holding raw data with recent data
void fall_detection_mod::updateVec(std::vector<Vector3d> &ufilt_data, Vector3d &inst_data)
{
    if(ufilt_data.size()<monitor_bwidth)
    {
        ufilt_data.push_back(inst_data);
    }
    else
    {
        ufilt_data.erase(ufilt_data.begin());
        ufilt_data.push_back(inst_data);
    }
}

// Constructs a matrix using the threshold vector
void fall_detection_mod::thres_struct_mat(Thresholds &dat_thres, unsigned int &pos)
{
    VectorXd temp;
    temp.resize(30);
    temp.setZero(30);
//    std::cout<<"Enters struct mat !"<<std::endl;
    for(unsigned int i=0;i<dat_thres.CGPos_lmt.size();i++)
    {
        temp(i) = dat_thres.CGPos_lmt[i];
        temp(3+i) = dat_thres.CGVel_lmt[i];
        temp(6+i) = dat_thres.CGAcc_lmt[i];
        temp(9+i) = dat_thres.IMUorient_lmt[i];
        temp(12+i) = dat_thres.IMUangvel_lmt[i];
        temp(15+i) = dat_thres.IMUlinacc_lmt[i];
        if(i<2)
            temp(18+i) = dat_thres.ZMP_lmt[i];
    }
    temp(20) = dat_thres.Lft_force_lmt;
    temp(21) = dat_thres.Rft_force_lmt;
    temp(22) = dat_thres.Lft_area_lmt;
    temp(23) = dat_thres.Rft_area_lmt;
    temp(24) = dat_thres.Lfq_Con;
    temp(25) = dat_thres.Rfq_Con;
    temp(26) = dat_thres.LftF_grad;
    temp(27) = dat_thres.RftF_grad;
    temp(28) = dat_thres.OpF_vel;
    temp(29) = dat_thres.OpF_grad;

    thres_mat.col(pos) = temp;
//    std::cout<<"Completes threshold struct to mat !"<<std::endl;
}

// Stores values in the threshold data structure
void fall_detection_mod::thres_mat_struct(VectorXd &dat_vec, const char *thres_type)
{
    if(thres_type=="max")
    {
        clear_thresData(max_thres);
        for(unsigned int j=0; j<20; j++)
        {
            if(j<3)
                max_thres.CGPos_lmt.push_back(dat_vec(j));
            else if((j>=3)&&(j<6))
                max_thres.CGVel_lmt.push_back(dat_vec(j));
            else if((j>=6)&&(j<9))
                max_thres.CGAcc_lmt.push_back(dat_vec(j));
            else if((j>=9)&&(j<12))
                max_thres.IMUorient_lmt.push_back(dat_vec(j));
            else if((j>=12)&&(j<15))
                max_thres.IMUangvel_lmt.push_back(dat_vec(j));
            else if((j>=15)&&(j<18))
                max_thres.IMUlinacc_lmt.push_back(dat_vec(j));
            else if((j>=18)&&(j<20))
                max_thres.ZMP_lmt.push_back(dat_vec(j));
        }
        max_thres.Lft_force_lmt = dat_vec(20);
        max_thres.Rft_force_lmt = dat_vec(21);
        max_thres.Lft_area_lmt = dat_vec(22);
        max_thres.Rft_area_lmt = dat_vec(23);
        max_thres.Lfq_Con = dat_vec(24);
        max_thres.Rfq_Con = dat_vec(25);
        max_thres.LftF_grad = dat_vec(26);
        max_thres.RftF_grad = dat_vec(27);
        max_thres.OpF_vel = dat_vec(28);
        max_thres.OpF_grad = dat_vec(29);
    }
    else if(thres_type=="min")
    {
        clear_thresData(min_thres);
        for(unsigned int j=0; j<20; j++)
        {
            if(j<3)
                min_thres.CGPos_lmt.push_back(dat_vec(j));
            else if((j>=3)&&(j<6))
                min_thres.CGVel_lmt.push_back(dat_vec(j));
            else if((j>=6)&&(j<9))
                min_thres.CGAcc_lmt.push_back(dat_vec(j));
            else if((j>=9)&&(j<12))
                min_thres.IMUorient_lmt.push_back(dat_vec(j));
            else if((j>=12)&&(j<15))
                min_thres.IMUangvel_lmt.push_back(dat_vec(j));
            else if((j>=15)&&(j<18))
                min_thres.IMUlinacc_lmt.push_back(dat_vec(j));
            else if((j>=18)&&(j<20))
                min_thres.ZMP_lmt.push_back(dat_vec(j));
        }
        min_thres.Lft_force_lmt = dat_vec(20);
        min_thres.Rft_force_lmt = dat_vec(21);
        min_thres.Lft_area_lmt = dat_vec(22);
        min_thres.Rft_area_lmt = dat_vec(23);
        min_thres.Lfq_Con = dat_vec(24);
        min_thres.Rfq_Con = dat_vec(25);
        min_thres.LftF_grad = dat_vec(26);
        min_thres.RftF_grad = dat_vec(27);
        min_thres.OpF_vel = dat_vec(28);
        min_thres.OpF_grad = dat_vec(29);
    }
//    std::cout<<"Completes threshold mat to struct !"<<std::endl;
}

// Online threshold interpolation based on the CoG velocity vector
void fall_detection_mod::motion_vec(Vector4d &v_angle)
{
    std::cout<<"/************************************** motion_vec ****************************************/"<<std::endl;
    unsigned int minInd;
    unsigned int velInd;
    double vel_thres = 0.03;
    v_angle.setZero();
    VectorXd tempVec, tempVec1;
    Vector4d vel_max(0.0,0.0,0.0,0.0);
    Vector4i vel_ind(0.0,0.0,0.0,0.0);
    std::cout<<"Set CoG velocity: "<<set_Vel<<std::endl;
    std::cout<<"Disturbance direction: "<<dist_dir<<std::endl;
    std::cout<<"Pushing angle value: "<<Pangle<<std::endl;
    Vector3d dist_vel(0.0,0.0,0.0);

    //dist_vel = tempMat.colwise
    if(threshold_set==0)
    {
        /*tempVec = rob_filtData.filt_CGvel.col(0);
        tempVec1 = rob_filtData.filt_CGvel.col(1);
        vel_max(0) = tempVec.maxCoeff(&vel_ind(0));
        vel_max(1) = tempVec.minCoeff(&vel_ind(1));
        if(vel_max(1)<0.0)
            vel_max(1) = -vel_max(1);
        vel_max(2) = tempVec1.maxCoeff(&vel_ind(2));
        vel_max(3) = tempVec1.minCoeff(&vel_ind(3));
        if(vel_max(3)<0.0)
            vel_max(3) = -vel_max(3);
        vel_max.maxCoeff(&velInd);
        dist_vel = rob_filtData.filt_CGvel.row(vel_ind(velInd));
        std::cout<<"dist_vel: "<<dist_vel.transpose()<<std::endl;*/
        std_srvs::Empty srv;
        // if(vel_max.maxCoeff(&velInd)>=vel_thres)
        //{
        //pause_Sim.call(srv);
        //std::cout<<"Simulation paused (Disturbance detection) !!!"<<std::endl;
        //std::cout<<rob_filtData.filt_CGvel<<std::endl;
        //  dist_vel = rob_filtData.filt_CGvel.row(vel_ind(velInd));
        //}

        if((std::abs(CoG_vel(0))>=0.5)||(std::abs(CoG_vel(1))>=0.5))
        {
            set_Vel = CoG_vel;
            for(unsigned int i=0;i<4;i++)
            {
                robot1->Planar_angleWN(norm_mat.row(i),CoG_vel,2,v_angle(i));
            }
            Pangle = v_angle.minCoeff(&minInd);
            std::cout<<"Pushing angle value: "<<Pangle<<std::endl;

            if(Pangle<=10)
            {
                dist_dir = minInd;
                std::cout<<"Motion direction: "<<minInd<<std::endl;
                threshold_set = 1;

                if((dist_dir==1)||(dist_dir==3))  //
                    con_ratio = 1.02;
                else
                    con_ratio = 1.025;

                switch (minInd)
                {
                case 0:
                    clear_thresData(max_thres);
                    clear_thresData(min_thres);
                    max_thres = max_thres1;
                    min_thres = min_thres1;
                    break;
                case 1:
                    clear_thresData(max_thres);
                    clear_thresData(min_thres);
                    max_thres = max_thres2;
                    min_thres = min_thres2;
                    break;
                case 2:
                    clear_thresData(max_thres);
                    clear_thresData(min_thres);
                    max_thres = max_thres3;
                    min_thres = min_thres3;
                    break;
                case 3:
                    clear_thresData(max_thres);
                    clear_thresData(min_thres);
                    max_thres = max_thres4;
                    min_thres = min_thres4;
                    break;
                default:
                    break;
                }
            }
            else
            {
                recal_threshold(v_angle);
            }
            vel_dcount = dataCount+1;
            /*pause_Sim.call(srv);
            std::cout<<"Simulation paused (Disturbance detection) !!!"<<std::endl;*/
            std::cout<<"Set Velocity: "<<set_Vel<<std::endl;
        }
    }
    std::cout<<"/------------------------------------------------ end (motion_vec) -------------------------------------/"<<std::endl;
}

// Threshold interpolation is done below
void fall_detection_mod::recal_threshold(Vector4d &v_angle)
{
    Vector4d temp;
    VectorXd temp1, temp2, temp3;
    temp = v_angle;
    unsigned int cpos;

    cpos = 0;
    thres_struct_mat(max_thres1,cpos);
    cpos = 1;
    thres_struct_mat(max_thres2,cpos);
    cpos = 2;
    thres_struct_mat(max_thres3,cpos);
    cpos = 3;
    thres_struct_mat(max_thres4,cpos);

    unsigned int mInd1, mInd2;
    double val1, val2, mval = 90.0;
    val1 = temp.minCoeff(&mInd1);
    temp(mInd1) = 180;
    val2 = temp.minCoeff(&mInd2);

    temp1.resize(30);
    temp1.setZero(30);
    temp1 = thres_mat.col(mInd1)*(val2/mval);

    temp2.resize(30);
    temp2.setZero(30);
    temp2 = thres_mat.col(mInd2)*(val1/mval);

    temp3 = temp2+temp1;
    thres_mat_struct(temp3,"max");
    dist_dir = ((mInd1+1)*10) + (mInd2+1);

    cpos = 0;
    thres_struct_mat(min_thres1,cpos);
    cpos = 1;
    thres_struct_mat(min_thres2,cpos);
    cpos = 2;
    thres_struct_mat(min_thres3,cpos);
    cpos = 3;
    thres_struct_mat(min_thres4,cpos);

    temp1.resize(30);
    temp1.setZero(30);
    temp1 = thres_mat.col(mInd1)*(val2/mval);

    temp2.resize(30);
    temp2.setZero(30);
    temp2 = thres_mat.col(mInd2)*(val1/mval);

    temp3.resize(30);
    temp3.setZero(30);
    temp3 = temp2+temp1;
    thres_mat_struct(temp3,"min");

    if(((dist_dir==21)&&(Pangle<=25))||((dist_dir==23)&&(Pangle<=25))
            ||((dist_dir==41)&&(Pangle<=25))||((dist_dir==43)&&(Pangle<=25)))
        con_ratio = 1.05;
    else
        con_ratio = 1.05;

    threshold_set = 1;
}

void fall_detection_mod::det_montime()
{
    std::cout<<"/******************************************* det_montime ***********************************/"<<std::endl;
    std::cout<<"dataCount: "<<dataCount<<" vel_dcount: "<<vel_dcount<<std::endl;
    if((dataCount<=vel_dcount)&&(threshold_set==1))
    {
        if(vel_d.size()==0)
            vel_d.push_back(set_Vel);

        vel_d.push_back(CoG_vel);
    }
    else if((dataCount>vel_dcount)&&(threshold_set==1))
    {
        if(vel_d.size()>=monitor_bwidth)
        {
            vel_d.erase(vel_d.begin());
            vel_d.push_back(CoG_vel);
        } else
        {
            vel_d.push_back(CoG_vel);
        }
        MatrixXd imp_vel = MatrixXd::Zero(vel_d.size(),3);
        std::cout<<imp_vel.rows()<<std::endl;
        MatrixXd temp_imp_vel = MatrixXd::Zero(vel_d.size(),3);

        for (unsigned int k=0;k<vel_d.size();k++)
        {
            imp_vel.row(k) = vel_d[k];
        }

        temp_imp_vel = imp_vel.cwiseAbs();
        std::cout<<"disturbance velX(t-1): "<<dist_Vel(0)<<std::endl;
        std::cout<<"disturbance velY(t-1): "<<dist_Vel(1)<<std::endl;
        std::cout<<"Maximum velocity: "<<temp_imp_vel.col(0).maxCoeff()<<" "<<temp_imp_vel.col(1).maxCoeff()<<std::endl;
        std::cout<<"Minimum velocity: "<<temp_imp_vel.col(0).minCoeff()<<" "<<temp_imp_vel.col(1).minCoeff()<<std::endl;

        double nvel = 0.0;
        if(temp_imp_vel.col(0).maxCoeff()>=temp_imp_vel.col(1).maxCoeff())
            nvel = normalize_vel(temp_imp_vel.col(0).maxCoeff(),0.75,0.15);
        else if (temp_imp_vel.col(1).maxCoeff()>=temp_imp_vel.col(0).maxCoeff())
            nvel = normalize_vel(temp_imp_vel.col(1).maxCoeff(),0.75,0.15);
        int prd = 100;
        if(((dist_dir==21))||((dist_dir==23))||((dist_dir==41))||((dist_dir==43))||(dist_dir==2))
            prd=200;

        if((temp_imp_vel.col(0).maxCoeff()>dist_Vel(0))||(temp_imp_vel.col(1).maxCoeff()>dist_Vel(1)))
        {
            std::cout<<"Fall monitoring period updated !!"<<std::endl;
            dist_Vel(0)=temp_imp_vel.col(0).maxCoeff();
            dist_Vel(1)=temp_imp_vel.col(1).maxCoeff();
        Mcon = exp(-5*nvel)*prd;
        if(Mcon>prd)
            Mcon = prd;
        else if(Mcon==0)
            Mcon = 1;
        }
        std::cout<<"Fall monitoring period: "<<Mcon<<std::endl;

    }
    std::cout<<"/------------------------------------------------ end (det_montime) -------------------------------------/"<<std::endl;

}

double fall_detection_mod::normalize_vel(const double &inst_val, const double &max_val, const double &min_val)
{
    double norm_val;
    norm_val = (inst_val-(max_val+min_val)/2)/((max_val-min_val)/2);
    //norm_val = std::abs(norm_val);

    return(norm_val);
}

// Normalize data to 1
double fall_detection_mod::normalize_data(const double &inst_val, const double &max_val, const double &min_val)
{
    double norm_val;
    norm_val = (inst_val-(max_val+min_val)/2)/((max_val-min_val)/2);
    norm_val = std::abs(norm_val);
    if(norm_val >1.0)
        norm_val = 1.0;
    else if(norm_val < 0.9)
        norm_val = 0.0;
    else
        norm_val = norm_val;

    return(norm_val);
}

double fall_detection_mod::normalize_data2(const double &inst_val2, const double &max_val2, const double &min_val2)
{
    double norm_val;
    norm_val = (inst_val2-(max_val2+min_val2)/2)/((max_val2-min_val2)/2);
    norm_val = std::abs(norm_val);
//    std::cout<<"Normalized penalty value: "<<norm_val<<std::endl;
    if(norm_val >=con_ratio)  //1.2
        norm_val = 1.0;
    else if(norm_val < con_ratio)
        norm_val = 0.0;
    else
        norm_val = norm_val;

    return(norm_val);
}

// Normalize the indicator cumulative values 1
double fall_detection_mod::normalize_ind(const double &IMU_ind, const double &CON_ind,
                                         const double &maxIMU_ind, const double &maxCON_ind)
{
//    std::cout<<"IMU_ind: "<<IMU_ind<<std::endl;
//    std::cout<<"CON_ind: "<<CON_ind<<std::endl;
    double norm_ind = 0.0;
    double nIMU_ind = 0.0;
    nIMU_ind = (IMU_ind/maxIMU_ind);
    if(nIMU_ind > 1.0)
        nIMU_ind = 1.0;
    norm_ind = (nIMU_ind*imu_wt) + ((CON_ind/maxCON_ind)*con_wt);
    if(norm_ind > 1.0)
        norm_ind = 1.0;
    else
        norm_ind = norm_ind;
//    std::cout<<"Normalized indicator: "<<norm_ind<<std::endl;
    return(norm_ind);
}

// Optimally combining the individual indicators and normalizing the sum to 1
double fall_detection_mod::normIndiv_ind(const VectorXd &pos_ind, const VectorXd &neg_ind)
{
    VectorXd indiv_ind = VectorXd::Zero(5);
    double norm_ind;
    VectorXd indiv_norm = VectorXd::Zero(5);
    VectorXd m_ind = VectorXd::Zero(5);
    VectorXd ind_wt = VectorXd::Zero(5);
    m_ind << 2.0, 1.0, 2.0, 4.0, 2.0;

    ind_wt(0) = cg_wt; ind_wt(1) = zmp_wt; ind_wt(2) = imu_wt;
    ind_wt(3) = con_wt; ind_wt(4) = vis_wt;


    indiv_ind(0) = pos_ind.head(4).sum()+neg_ind.head(4).sum();
    indiv_ind(1) = pos_ind.segment(4,2).sum()+neg_ind.segment(4,2).sum();
    indiv_ind(2) = pos_ind.segment(6,4).sum()+neg_ind.segment(6,4).sum();
    indiv_ind(3) = pos_ind.segment(10,2).sum()+neg_ind.segment(10,2).sum();
    indiv_ind(4) = pos_ind.tail(2).sum()+neg_ind.tail(2).sum();
    std::cout<<"Ind weights: "<<ind_wt.transpose()<<std::endl;
    std::cout<<"Indiv_ind: "<<indiv_ind.transpose()<<std::endl;
    for(unsigned int j=0; j<5; j++)
    {
        indiv_norm(j) = indiv_ind(j)/m_ind(j);
        if(indiv_norm(j)>1.0)
            indiv_norm(j) = 1.0;
        indiv_norm(j) = indiv_norm(j)*ind_wt(j);
    }
    norm_ind = indiv_norm.sum();
    return(norm_ind);
}

// Filtering raw data using hampel and median filter (sliding window technique) --> Input is a vector of Vector3d
void fall_detection_mod::filter_dataM(const std::vector<Vector3d> &_sen_data, const double &_h_w,
                                      const double &_m_w, MatrixXd &fdat_mat)
{   
    VectorXd tempY, tempX;
    std::vector<unsigned int> _index;
    fdat_mat.resize(_sen_data.size(),3);
    tempY.setZero(_sen_data.size());
    tempX.setZero(_sen_data.size());
    h_w = _h_w;
    m_w = _m_w;

    for(unsigned int j=0; j<3; j++)
    {
        for(unsigned int i=0; i<tempY.size(); i++)
        {
            tempY(i) = _sen_data[i](j);
        }

        senData_filt->hampel_sw(tempY,h_w,h_t,_index,tempX);
        tempY = tempX;
        tempX.setZero(tempY.size());
        senData_filt->medfilt1_sw(tempY,m_w,tempX);
        fdat_mat.col(j) = tempX;
    }
    _index.clear();
}

// Filtering raw data using hampel and median filter (sliding window technique) --> Input is a vector of double
void fall_detection_mod::filter_dataV(const std::vector<double> &_sen_data, const double &_h_w,
                                      const double &_m_w, VectorXd &fdat_vec)
{
    VectorXd tempY, tempX;
    std::vector<unsigned int> _index;

    fdat_vec.setZero(_sen_data.size());

    tempY.setZero(_sen_data.size());
    tempX.setZero(_sen_data.size());
    h_w = _h_w;
    m_w = _m_w;
    for(unsigned int i=0; i<tempY.size(); i++)
    {
        tempY(i) = _sen_data[i];
    }
    /*senData_filt->hampel_sw(tempY,h_w,h_t,_index,tempX);
    tempY = tempX;
    tempX.setZero(tempY.size());
    senData_filt->medfilt1_sw(tempY,m_w,tempX);
    fdat_vec = tempX;
    _index.clear();*/
    fdat_vec = tempY;

}

// Computing the gradient given a vector (VectorXd) as input
VectorXd fall_detection_mod::gradient(const VectorXd &filt_data)
{
    double temp, temp1, temp2, temp3, temp4;
    VectorXd grad_data;
    grad_data.resize(filt_data.size());
    grad_data.setZero(filt_data.size());
    for(unsigned int i=1; i<filt_data.size(); i++)
    {
        if(i==1)
        {
            temp = filt_data(i) - filt_data(i-1);
            grad_data(i-1) = temp;
        }
        else if(i==filt_data.size()-1)
        {

            temp = filt_data(i) - filt_data(i-1);
            grad_data(i) = temp;
        }
        else
        {
            temp1 = filt_data(i) - filt_data(i-1);
            temp2 = filt_data(i+1) - filt_data(i);
            temp3 = (temp1 + temp)/2;
            temp4 = (temp1 + temp2)/2;
            temp = temp1;
            grad_data(i-1) = temp3;
            grad_data(i) = temp4;
        }
    }
    return(grad_data);
}

// Reading the threshold from a file and storing it in a vector
void fall_detection_mod::Get_threshold(const char *filename, std::string &thres_type)
{
    std::string line;
    const char *line1;
    unsigned int count1 = 0, count2 = 0;
    unsigned int store1 = 0, store2 = 0;
    unsigned int store3 = 0, store4 = 0;
    unsigned int store5 = 0, store6 = 0;
    unsigned int store7 = 0, store8 = 0;
    unsigned int store9 = 0, store10 = 0;
    unsigned int store11 = 0, store12 = 0;
    unsigned int store13 = 0, store14 = 0;
    unsigned int store15 = 0, store16 = 0;
    unsigned int store17 = 0;
    std::ifstream myfile (filename);
    std::cout<<"thres type: "<<thres_type<<std::endl;
    if (myfile.is_open())
    {
        while ( getline (myfile,line))
        {
            line1 = line.c_str();
            if(line=="CGPos")
            {
                store1 = 1;
            }
            else if(line=="CGVel")
            {
                store2 = 1; store1 = 0;
            }
            else if(line=="CGAcc")
            {
                store3 = 1; store2 = 0;
            }
            else if(line=="IMUorient")
            {
                store4 = 1; store3 = 0;
            }
            else if(line=="IMUangvel")
            {
                store5 = 1; store4 = 0;
            }
            else if(line=="IMUlinacc")
            {
                store6 = 1; store5 = 0;
            }
            else if(line=="ZMP")
            {
                store7 = 1; store6 = 0;
            }
            else if(line=="LfeetForce")
            {
                store8 = 1; store7 = 0;
            }
            else if(line=="RfeetForce")
            {
                store9 = 1; store8 = 0;
            }
            else if(line=="LfeetArea")
            {
                store10 = 1; store9 = 0;
            }
            else if(line=="RfeetArea")
            {
                store11 = 1; store10 = 0;
            }
            else if(line=="Lfqcon")
            {
                store12 = 1; store11 = 0;
            }
            else if(line=="Rfqcon")
            {
                store13 = 1; store12 = 0;
            }
            else if(line=="LftFgrad")
            {
                store14 = 1; store13 = 0;
            }
            else if(line=="RftFgrad")
            {
                store15 = 1; store14 = 0;
            }
            else if(line=="OpFvel")
            {
                store16 = 1; store15 = 0;
            }
            else if(line=="OpFgrad")
            {
                store17 = 1; store16 = 0;
            }

            if((store1==1)&&(line!="CGPos"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.CGPos_lmt.push_back(a);
                else
                    min_thres.CGPos_lmt.push_back(a);
            }
            if((store2==1)&&(line!="CGVel"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.CGVel_lmt.push_back(a);
                else
                    min_thres.CGVel_lmt.push_back(a);
            }
            if((store3==1)&&(line!="CGAcc"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.CGAcc_lmt.push_back(a);
                else
                    min_thres.CGAcc_lmt.push_back(a);
            }
            if((store4==1)&&(line!="IMUorient"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.IMUorient_lmt.push_back(a);
                else
                    min_thres.IMUorient_lmt.push_back(a);
            }
            if((store5==1)&&(line!="IMUangvel"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.IMUangvel_lmt.push_back(a);
                else
                    min_thres.IMUangvel_lmt.push_back(a);
            }
            if((store6==1)&&(line!="IMUlinacc"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.IMUlinacc_lmt.push_back(a);
                else
                    min_thres.IMUlinacc_lmt.push_back(a);
            }
            if((store7==1)&&(line!="ZMP"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                a = 0.9*a;
                if(thres_type=="max")
                    max_thres.ZMP_lmt.push_back(a);
                else
                    min_thres.ZMP_lmt.push_back(a);
            }
            if((store8==1)&&(line!="LfeetForce"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.Lft_force_lmt = a;
                else
                    min_thres.Lft_force_lmt = a;
            }
            if((store9==1)&&(line!="RfeetForce"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.Rft_force_lmt = a;
                else
                    min_thres.Rft_force_lmt = a;
            }
            if((store10==1)&&(line!="LfeetArea"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.Lft_area_lmt = a;
                else
                    min_thres.Lft_area_lmt = a;
            }
            if((store11==1)&&(line!="RfeetArea"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.Rft_area_lmt = a;
                else
                    min_thres.Rft_area_lmt = a;
            }
            if((store12==1)&&(line!="Lfqcon"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.Lfq_Con = a;
                else
                    min_thres.Lfq_Con = a;
            }
            if((store13==1)&&(line!="Rfqcon"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.Rfq_Con = a;
                else
                    min_thres.Rfq_Con = a;
            }
            if((store14==1)&&(line!="LftFgrad"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                if(thres_type=="max")
                    max_thres.LftF_grad = a;
                else
                    min_thres.LftF_grad = a;
            }
            if((store15==1)&&(line!="RftFgrad"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                //std::cout<<"thres type: "<<thres_type<<std::endl;
                if(thres_type=="max")
                    max_thres.RftF_grad = a;
                else
                    min_thres.RftF_grad = a;
            }
            if((store16==1)&&(line!="OpFvel"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                //std::cout<<"thres type: "<<thres_type<<std::endl;
                if(thres_type=="max")
                    max_thres.OpF_vel = a;
                else
                    min_thres.OpF_vel = a;
            }
            if((store17==1)&&(line!="OpFgrad"))
            {
                std::istringstream iss(line);
                double a;
                if (!(iss >> a)) { break; } // error
                //std::cout<<"thres type: "<<thres_type<<std::endl;
                if(thres_type=="max")
                    max_thres.OpF_grad = a;
                else
                    min_thres.OpF_grad = a;
            }
        }
        myfile.close();
        std::cout<<"Threshold data extracted successfully!!!"<<std::endl;
    }
}

void fall_detection_mod::add_noise(Vector3d &data, const double &mean, const double &std_dev)
{
    std::default_random_engine generator;
    //std::normal_distribution<double> dist(mean, std_dev);

    auto dist = std::bind(std::normal_distribution<double>{mean, std_dev},
                          std::mt19937(std::random_device{}()));

    // Add Gaussian noise
    for (unsigned int i=0;i<3;i++) {
        data(i) = data(i) + dist();
    }
    std::cout<<"after noise added: "<<data.transpose()<<std::endl;
}

// Setting the fallinidcator value, given a vector as input (2nd version)
void fall_detection_mod::Set_fallindV2(const Vector3d &inst_vec, const std::vector<double> &Ulmt_vec,
                                       const std::vector<double> &Llmt_vec, const unsigned int vsize, const double &int_var, const char *RelOp)
{
    double penalty = 0.0;
    std::cout<<"Corrected !!"<<std::endl;
    for(unsigned int i=0; i<vsize; i++)
    {
        if(RelOp == "geq")
        {
            std::cout<<"geq: "<<i<<std::endl;
            std::cout<<"inst val: "<<inst_vec(i)<<" Ulimit val: "<<Ulmt_vec[i]<<" Llimit val: "<<Llmt_vec[i]<<std::endl;
            penalty = normalize_data(inst_vec(i),Ulmt_vec[i],Llmt_vec[i]);
            if((penalty==1.0)&&(inst_vec(i)>Ulmt_vec[i]))
                Max_fall_indicator.push_back(int_var*1.0);
            else
                Max_fall_indicator.push_back(0.0);
        }
        else
        {
            std::cout<<"leq: "<<i<<std::endl;
            std::cout<<"inst val: "<<inst_vec(i)<<std::endl;
            penalty =normalize_data(inst_vec(i),Ulmt_vec[i],Llmt_vec[i]);
            if((penalty==1.0)&&(inst_vec(i)<Llmt_vec[i]))
                Min_fall_indicator.push_back(int_var*1.0);
            else
                Min_fall_indicator.push_back(0.0);
        }
    }
}

// Setting the fallindicator value, given an instantaneous value
void fall_detection_mod::Set_fallindD(const double &inst_val, const double &lmt_val, const char *RelOp)
{
    double diff_val;

    if(RelOp=="geq")
    {
        diff_val = inst_val-lmt_val;
        std::cout<<"geq: "<<std::endl;
        std::cout<<"inst val: "<<inst_val<<" limit val: "<<lmt_val<<std::endl;
        if(diff_val>tol)
            Max_fall_indicator.push_back(1);
        else
            Max_fall_indicator.push_back(0);
    }
    else
    {
        diff_val = lmt_val - inst_val;
        if(diff_val>tol)
            Min_fall_indicator.push_back(1);
        else
            Min_fall_indicator.push_back(0);
    }
}

// Setting the fallinidcator value, given a vector as input (1st version)
void fall_detection_mod::Set_fallindV(const Vector3d &inst_val, const std::vector<double> &lmt_val,
                                      const unsigned int vsize, const char *RelOp)
{
    double diff_val;

    for(unsigned int i=0; i<vsize; i++)
    {
        if(RelOp=="geq")
        {
            diff_val = inst_val(i)-lmt_val[i];
            std::cout<<"geq: "<<i<<std::endl;
            std::cout<<"inst val: "<<inst_val(i)<<" limit val: "<<lmt_val[i]<<std::endl;
            if(diff_val>tol)
                Max_fall_indicator.push_back(1);
            else
                Max_fall_indicator.push_back(0);
        }
        else
        {
            diff_val = lmt_val[i] - inst_val(i);
            if(diff_val>tol)
                Min_fall_indicator.push_back(1);
            else
                Min_fall_indicator.push_back(0);
        }
    }
}
// Monitors the foot contact's location
void fall_detection_mod::Foot_conMonitor(unsigned int &Lfoot_Ocon, unsigned int &Rfoot_Ocon)
{
    MatrixXd temp_Lcons = MatrixXd::Zero(1,3);
    MatrixXd temp_Rcons = MatrixXd::Zero(1,3);
    Vector3d temp_max(0.0,0.0,0.0);
    Vector3d temp_min(0.0,0.0,0.0);
    unsigned int Lf_cnt = 0;
    unsigned int Rf_cnt = 0;

    if((temp_RfConPos.size()>=1))//&&(temp_RfConPos.size()<=2))
    {
        temp_Rcons.resize(temp_RfConPos.size(),3);
        for(unsigned int i=0; i<temp_RfConPos.size(); i++)
        {
            temp_Rcons.row(i) = temp_RfConPos[i];
        }
        temp_max = temp_Rcons.colwise().maxCoeff();
        temp_min = temp_Rcons.colwise().minCoeff();
        std::cout<<"temp_max: "<<temp_max.transpose()<<std::endl;
        std::cout<<"temp_min: "<<temp_min.transpose()<<std::endl;
        std::cout<<"Rf_conPos_Lthres: "<<Rf_conPos_Lthres.transpose()<<std::endl;
        std::cout<<"Rf_conPos_Uthres: "<<Rf_conPos_Uthres.transpose()<<std::endl;
        for(unsigned int j=0; j<temp_Rcons.rows(); j++)
        {
            /*if(temp_max(j)>=Rf_conPos_Uthres(j))
            {
                //if(Rf_conPos_Uthres(j)-temp_max(j)<0.005)
                if((temp_max(j)-Rf_conPos_Uthres(j))>0.02)
                    Rf_cnt = Rf_cnt + 1;
            }*/
            /* else
            {
                Rf_cnt = Rf_cnt + 1;
            }*/
            for(unsigned int i=0; i<2; i++)
            {
                double penalty = 0.0;

                penalty = normalize_data2(temp_Rcons(j,i),Rf_conPos_Uthres(i),Rf_conPos_Lthres(i));
                std::cout<<"Penalty: "<<penalty<<std::endl;
                if (penalty>=1.0)
                    Rf_cnt = Rf_cnt + 1;
            }


            /* if(temp_min(j)<0.0)
            {
                if(temp_min(j)<=Rf_conPos_Lthres(j))
                {
                    //if(Rf_conPos_Lthres(j)-temp_min(j)>-0.005)
                    if((Rf_conPos_Lthres(j)-temp_min(j))>0.02)
                        Rf_cnt = Rf_cnt + 1;
                }
               /* else
                {
                    Rf_cnt = Rf_cnt + 1;
                }
            }*/
        }
        if(Rf_cnt>=1)
            ext_Rft_con = ext_Rft_con + 1;
        else
            ext_Rft_con = 1;
    }

    if((temp_RfConPos.size()==0)||(temp_RfConPos.empty()))
    {
        Rf_cnt = 1;
    }

    std::cout<<"Rfoot contacts: "<<temp_RfConPos.size()<<std::endl;

    temp_max.setZero(3);
    if((temp_LfConPos.size()>=1))
    {
        temp_Lcons.resize(temp_LfConPos.size(),3);
        for(unsigned int i=0; i<temp_LfConPos.size(); i++)
        {
            temp_Lcons.row(i) = temp_LfConPos[i];
        }


        temp_max = temp_Lcons.colwise().maxCoeff();
        temp_min = temp_Lcons.colwise().minCoeff();
        std::cout<<"temp_max: "<<temp_max.transpose()<<std::endl;
        std::cout<<"temp_min: "<<temp_min.transpose()<<std::endl;
        std::cout<<"Lf_conPos_Lthres: "<<Lf_conPos_Lthres.transpose()<<std::endl;
        std::cout<<"Lf_conPos_Uthres: "<<Lf_conPos_Uthres.transpose()<<std::endl;
        for(unsigned int j=0; j<temp_Lcons.rows(); j++)
        {


            for(unsigned int i=0; i<2; i++)
            {
                double penalty = 0.0;
                penalty = normalize_data2(temp_Lcons(j,i),Lf_conPos_Uthres(i),Lf_conPos_Lthres(i));
                std::cout<<"Penalty: "<<penalty<<std::endl;
                if (penalty>=1.0)
                    Lf_cnt = Lf_cnt + 1;
            }

            /* if(temp_max(j)>=Lf_conPos_Uthres(j))
            {
                //if(Lf_conPos_Uthres(j)-temp_max(j)<0.005) //For only foot contact sensor set 0.02
                if((temp_max(j)-Lf_conPos_Uthres(j))>0.02)
                    Lf_cnt = Lf_cnt + 1;
            }
            /*else
            {
                Lf_cnt = Lf_cnt + 1;
            }*/

            /* if(temp_min(j)<0.0)
            {
                if(temp_min(j)<=Lf_conPos_Lthres(j))
                {
                   // if(Lf_conPos_Lthres(j)-temp_min(j)>-0.005)
                    if((Lf_conPos_Lthres(j)-temp_min(j))>0.02)
                        Lf_cnt = Lf_cnt + 1;
                }
                /*else
                {
                    Lf_cnt = Lf_cnt + 1;
                }
            }*/
        }
        if(Lf_cnt>=1)
            ext_Lft_con = ext_Lft_con + 1;
        else
            ext_Lft_con = 1;
    }

    if((temp_LfConPos.size()==0)||(temp_LfConPos.empty()))
    {
        Lf_cnt = 1;
    }

    std::cout<<"Lfoot contacts: "<<temp_LfConPos.size()<<std::endl;
    std::cout<<"Rf_count: "<<Rf_cnt<<std::endl;
    std::cout<<"ext_Rft_con: "<<ext_Rft_con<<std::endl;
    std::cout<<"Lf_count: "<<Lf_cnt<<std::endl;
    std::cout<<"ext_Lft_con: "<<ext_Lft_con<<std::endl;


    if(Rf_cnt>=1)
        Rfoot_Ocon = 1;
    else
        Rfoot_Ocon = 1;

    if(Lf_cnt>=1)
        Lfoot_Ocon = 1;
    else
        Lfoot_Ocon = 1;

    std::cout<<"Rfoot_con: "<<Rfoot_Ocon<<std::endl;
    std::cout<<"Lfoot_con: "<<Lfoot_Ocon<<std::endl;

}

// Monitors the gradient of foot contact area and assigns indicator
void fall_detection_mod::Get_footFallindD(const double &F_grad, const double &Fg_Llmt, const double &Fg_Ulmt,
                                          const double &A_grad, const double &Ag_lmt, const double &Am)
{
    double diff_val = 0.0;
    diff_val = Ag_lmt-A_grad;
    std::cout<<"F_grad :"<<F_grad<<std::endl;
    std::cout<<"Fg_Llmt: "<<Fg_Llmt<<" Fg_Ulmt: "<<Fg_Ulmt<<std::endl;
    std::cout<<"A_grad :"<<A_grad<<std::endl;
    std::cout<<"Ag_lmt :"<<Ag_lmt<<std::endl;
    std::cout<<"Am :"<<Am<<std::endl;
    std::cout<<"diff_val :"<<diff_val<<std::endl;
    VectorXd rob_footArea = VectorXd::Zero(rob_ftArea.size());
    for(unsigned int i=0; i<rob_ftArea.size(); i++)
    {
        rob_footArea(i) = rob_ftArea[i];
    }
    //std::cout<<"Robot contact area: "<<std::endl;
    //std::cout<<rob_footArea.transpose()<<std::endl;
    double mean_robA = rob_footArea.tail(10).sum()/10;
    std::cout<<"Robot mean contact area: "<<mean_robA<<std::endl;
    if((F_grad>Fg_Llmt)||(F_grad<Fg_Ulmt))
    {
        if((Am<=0.003)&&(diff_val>=0.0075)&&(mean_robA<=0.01))  //Am = 0.005
        {
            std::cout<<"Sets foot indicator to high (cond1)"<<std::endl;
            Max_fall_indicator.push_back(1.0);
            Min_fall_indicator.push_back(1.0);
        }
        else
        {
            Max_fall_indicator.push_back(0);
            Min_fall_indicator.push_back(0);
        }
    }
    else if((F_grad<Fg_Llmt)||(F_grad>Fg_Ulmt))
    {
        if((Am<=0.003)&&(diff_val>=0.0075)&&(mean_robA<=0.01))
        {
            std::cout<<"Sets foot indicator to high (cond2)"<<std::endl;
            Max_fall_indicator.push_back(1.0);
            Min_fall_indicator.push_back(1.0);
        }
        else
        {
            Max_fall_indicator.push_back(0);
            Min_fall_indicator.push_back(0);
        }
    }
    else
    {
        std::cout<<"Enters else loop !"<<std::endl;
        Max_fall_indicator.push_back(0);
        Min_fall_indicator.push_back(0);
    }
}

// Gets the joint values from the simulator
void fall_detection_mod::actJoints_Callback(const sensor_msgs::JointState &msg_Ajnt)
{
    std::cout<<"-------------------------------- Reading Joint state data ------------------------"<<std::endl;
    sen_jnt = msg_Ajnt;
}



/*void fall_detection_mod::lnState_Callback(const gazebo_msgs::LinkStates &msg_lnkSt)
{
    //std::cout<<"-------------------------------- Reading link state data ------------------------"<<std::endl;
    sen_lnkSt = msg_lnkSt;

}*/

// Gets the model xyz and RPY values from the simulator
void fall_detection_mod::baseJoints_Callback(const gazebo_msgs::ModelStates &msg_Bjnt)
{
    //std::cout<<"-------------------------------- Reading actuated and base joint data ------------------------"<<std::endl;
    sen_baseSt = msg_Bjnt;

}


// Gets the IMU data from the simulator
void fall_detection_mod::IMU_Callback(const sensor_msgs::Imu &msg_Imu)
{
    std::cout<<"------------------------------------ Reading IMU data ----------------------------"<<std::endl;
    sen_IMU = msg_Imu;
}

// Gets the left feet force-torque sensor data from the simulator
void fall_detection_mod::L_FT_Callback(const geometry_msgs::WrenchStamped &msg_LFT)
{
    //std::cout<<"------------------------------------ Reading LFT data ----------------------------"<<std::endl;
    sen_LFT = msg_LFT.wrench;
}

// Gets the right feet force-torque sensor data from the simulator
void fall_detection_mod::R_FT_Callback(const geometry_msgs::WrenchStamped &msg_RFT)
{
    //std::cout<<"------------------------------------ Reading RFT data ----------------------------"<<std::endl;
    sen_RFT = msg_RFT.wrench;

}

// Gets the left feet contact sensor data from the simulator
void fall_detection_mod::L_PR_Callback(const gazebo_msgs::ContactsState &msg_LPR)
{
    //std::cout<<"------------------------------------ Reading LPR data ----------------------------"<<std::endl;
    sen_LCon = msg_LPR;
}

// Gets the right feet contact sensor data from the simulator
void fall_detection_mod::R_PR_Callback(const gazebo_msgs::ContactsState &msg_RPR)
{
    //std::cout<<"------------------------------------ Reading RPR data ----------------------------"<<std::endl;
    sen_RCon = msg_RPR;
}

// Gets the pushing contact sensor data from the simulator
void fall_detection_mod::PF_callback(const gazebo_msgs::ContactsState &msg_PF)
{
    //std::cout<<"------------------------------------ Reading PF data ----------------------------"<<std::endl;
    sen_PCon = msg_PF;
}

void fall_detection_mod::SupPolyg_callback(const geometry_msgs::PolygonStamped &msg_SupPolyg)
{
    sen_Polyg = msg_SupPolyg;
}

// Gets the left camera image from stereo vision
void fall_detection_mod::LeftCam_Callback(const sensor_msgs::ImageConstPtr &msg_img)
{
    cv_bridge::CvImagePtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvCopy(msg_img, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    opt_image = cv_ptr->image;
    cvtColor(opt_image, gray, COLOR_BGR2GRAY);
}

void fall_detection_mod::OptFlow_image()
{
    std::cout<<"Enters OptFlow image !!!"<<std::endl;
    TermCriteria termcrit(TermCriteria::COUNT|TermCriteria::EPS,20,0.03);
    Size subPixWinSize(10,10), winSize(31,31);

    MatrixXf fPts;
    Vector2f pvel_pos, pvel_neg;
    VectorXf pvel_mag;
    std::cout<<"Opt image size: "<<opt_image.rows<<"x"<<opt_image.cols<<std::endl;
    if((opt_image.rows>0)&&(opt_image.cols>0))
    {
        if( needToInit )
        {
            // automatic initialization
            std::cout<<"Before extraction !!!"<<std::endl;
            goodFeaturesToTrack(gray, points[1], MAX_COUNT, 0.01, 10, Mat(), 3, 0, 0.04);
            std::cout<<"After extraction !"<<std::endl;
            cornerSubPix(gray, points[1], subPixWinSize, Size(-1,-1), termcrit);
            std::cout<<"No. of features: "<<points[1].size()<<std::endl;
        }
        else if( !points[0].empty() )
        {
            std::cout<<"Feature point tracking"<<std::endl;
            vector<uchar> status;
            vector<float> err;
            if(prevGray.empty())
                gray.copyTo(prevGray);

            calcOpticalFlowPyrLK(prevGray, gray, points[0], points[1], status, err, winSize,
                    3, termcrit, 0, 0.001);
            std::cout<<"Exits optical flow routine"<<std::endl;
            size_t i, k;
            fPts = MatrixXf::Zero(points[1].size(),2);
            pvel_mag = VectorXf::Zero(points[1].size());

            Point2f im_temp1;
            std::cout<<"Sim time step: "<<dt<<std::endl;
            for( i = k = 0; i < points[1].size(); i++ )
            {
                if( !status[i] )
                    continue;

                im_temp1 = (points[1][i] - points[0][i])*0.264;
                fPts(i,0) =im_temp1.x/dt; fPts(i,1) =im_temp1.y/dt;
                pvel_mag(i) = sqrt((pow(fPts(i,0),2.0))+(pow(fPts(i,1),2.0)));
                points[1][k++] = points[1][i];
                circle( opt_image, points[1][i], 3, Scalar(0,255,0), -1, 8);

            }
            //pvel_pos = fPts.colwise().maxCoeff();
            //std::cout<<"Max velocity: "<<fPts.colwise().maxCoeff()<<std::endl;
            //pvel_neg = fPts.colwise().minCoeff();
            //std::cout<<"Min velocity: "<<fPts.colwise().minCoeff()<<std::endl;
            points[1].resize(k);


            fallData.OptF_max.clear();
            fallData.OptF_max.push_back(pvel_mag.maxCoeff());

            if(rob_unfiltData.ufilt_opt_flow.size()<monitor_bwidth)
            {
                rob_unfiltData.ufilt_opt_flow.push_back(pvel_mag.maxCoeff());
            }
            else
            {
                rob_unfiltData.ufilt_opt_flow.erase(rob_unfiltData.ufilt_opt_flow.begin());
                rob_unfiltData.ufilt_opt_flow.push_back(pvel_mag.maxCoeff());
            }
            std::cout<<"Exits Feature point tracking !!!"<<std::endl;
        }

        needToInit = false;
        cv::imshow("Optical Flow",opt_image);
        cv::waitKey(5);

        std::swap(points[1], points[0]);
        cv::swap(prevGray, gray);

        /*std_srvs::Empty srv;
        if(((pvel_pos.maxCoeff()>500)||(pvel_neg.minCoeff()<-500))&&(fall_predict == 0)&&(dataCount>25))
        {
            fall_predict = 1;
            std::cout<<"Fall detected !!!"<<std::endl;
            pause_Sim.call(srv);
        }*/
    }
}

void fall_detection_mod::capture_point()
{
    double Z_ht = 1.15;
    MatrixXd tempMat(rob_unfiltData.ufilt_CGvel.size(),3);
    Vector3d temp(0.0,0.0,0.0);
    for(unsigned int i=0; i<rob_unfiltData.ufilt_CGvel.size();i++)
    {
        tempMat.row(i) = rob_unfiltData.ufilt_CGvel[i];
    }
    temp = tempMat.colwise().maxCoeff();
    Capture_point = CoG_vel*(sqrt(Z_ht/-rob_mod.gravity(2)));
    std::cout<<"gravity: "<<-rob_mod.gravity(2)<<std::endl;
    std::cout<<"Robot raw velocity: "<<temp.transpose()<<std::endl;
    std::cout<<"Capture point computed: "<<Capture_point.transpose()<<std::endl;

    rvizD.CapPoint.clear();
    for(unsigned int i=0;i<3;i++)
    {
        rvizD.CapPoint.push_back(Capture_point(i));
    }
}

// Extract the data from the gazebo_msgs and store in respective vectors
void fall_detection_mod::Extract_data()
{
    std::cout<<"/************************************** Extract_data **************************************/"<<std::endl;
    unsigned int Jnt_size = rob_mod.dof_count-6;
//    std::cout<<"CGpos limit: "<<max_thres1.CGPos_lmt[0]<<std::endl;
//    std::cout<<"Lft force gradient limit: "<<max_thres1.LftF_grad<<std::endl;

    UpdateSim_timestep();
    fallData.dt = dt;
    if(sen_jnt.position.size()>1)
    {
        for(unsigned int i=0; i<Jnt_size; i++)
        {
            jnt_angs[sen_jnt.name[i]] = sen_jnt.position[i];
            jnt_vels[sen_jnt.name[i]] = sen_jnt.velocity[i];
        }
        for(unsigned int j=0; j<Jnt_size; j++)
        {
            Q_sense[j+6] = jnt_angs.find(rob_chain[j])->second;
            if(j>=29)
            std::cout<<"Last joint angle: "<<jnt_angs.find(rob_chain[j])->second<<std::endl;
            Qd_sense[j+6] = jnt_vels.find(rob_chain[j])->second;
        }
        Q_sense(30+6) = 0.0;
    }

    if(sen_baseSt.pose.size()>=1)
    {
        geometry_msgs::Pose BPdata;
        geometry_msgs::Twist BOdata;

        double rob_mass;
        robCOM.setZero(3);

        BPdata = sen_baseSt.pose[1];
        BOdata = sen_baseSt.twist[1];

        Vector4d _Quat(0.0,0.0,0.0,0.0); Vector3d _Eul(0.0,0.0,0.0);

        _Quat[0] = BPdata.orientation.x;  _Quat[1] = BPdata.orientation.y;  _Quat[2] = BPdata.orientation.z;
        _Quat[3] = BPdata.orientation.w;

        geometry_msgs::Quaternion Qmsg;
        Qmsg.x=_Quat[0]; Qmsg.y=_Quat[1];
        Qmsg.z=_Quat[2];  Qmsg.w=_Quat[3];

        tf::Quaternion tfQt;
//        std::cout<<"Quaternion: "<<_Quat.transpose()<<std::endl;
        tf::quaternionMsgToTF(Qmsg,tfQt);
        tfScalar r,p,y;
        tf::Matrix3x3(tfQt).getRPY(r,p,y,1);

        // Base position and orientation
        Q_sense[0] = BPdata.position.x;  Q_sense[1] = BPdata.position.y;  Q_sense[2] = BPdata.position.z;
        Q_sense[3] = r; Q_sense[4] = p; Q_sense[5] = y;

        // Base linear and angular velocity
        Qd_sense[0] = BOdata.linear.x; Qd_sense[1] = BOdata.linear.y; Qd_sense[2] = BOdata.linear.z;
        Qd_sense[3] = BOdata.angular.x; Qd_sense[4] = BOdata.angular.y; Qd_sense[5] = BOdata.angular.z;

        //std::cout<<"Q values: "<<Q_sense.transpose()<<std::endl;
        //std::cout<<"Qd values: "<<Qd_sense.transpose()<<std::endl;
        robot1->Get_COG(Q_sense,Qd_sense,rob_mass,robCOM);
        //std::cout<<"--------Robot Mass: "<<rob_mass<<std::endl;
        std::cout<<"Robot COM: "<<robCOM.transpose()<<std::endl;

        robot1->Get_COG_Velocity(Q_sense,Qd_sense,link_vel,CoG_vel);

        CoG_Acc.setZero(3);
        CoG_Acc = (CoG_vel-CoG_vel_dt)/dt;
        robot1->Get_ZMP(robCOM,CoG_Acc,rob_ZMP);

        /* if(rob_filtData.filt_CGvel.size()>=49)
        {
            Vector4d vec_angle;
            motion_vec(vec_angle);
        }*/

        //add_noise(robCOM,0.0,0.025);
        std::cout<<"Robot COM (after adding noise): "<<robCOM.transpose()<<std::endl;

        det_montime();

        CoG_vel_dt = CoG_vel;

        fallData.position.clear();
        fallData.velocity.clear();
        fallData.acceleration.clear();
        fallData.zmp.clear();
        rvizD.CoG.clear();
        for(unsigned int i=0; i<3; i++)
        {
            fallData.position.push_back(robCOM[i]);
            rvizD.CoG.push_back(robCOM[i]);
            fallData.velocity.push_back(CoG_vel[i]);
            fallData.acceleration.push_back(CoG_Acc[i]);
            fallData.zmp.push_back(rob_ZMP[i]);
        }

        if(rob_unfiltData.ufilt_CGpos.size()<monitor_bwidth)
        {
            rob_unfiltData.ufilt_CGpos.push_back(robCOM);
            rob_unfiltData.ufilt_CGvel.push_back(CoG_vel);
            rob_unfiltData.ufilt_CGacc.push_back(CoG_Acc);
            rob_unfiltData.ufilt_ZMP.push_back(rob_ZMP);
        }
        else
        {
            rob_unfiltData.ufilt_CGpos.erase(rob_unfiltData.ufilt_CGpos.begin());
            rob_unfiltData.ufilt_CGpos.push_back(robCOM);
            rob_unfiltData.ufilt_CGvel.erase(rob_unfiltData.ufilt_CGvel.begin());
            rob_unfiltData.ufilt_CGvel.push_back(CoG_vel);
            rob_unfiltData.ufilt_CGacc.erase(rob_unfiltData.ufilt_CGacc.begin());
            rob_unfiltData.ufilt_CGacc.push_back(CoG_Acc);
            rob_unfiltData.ufilt_ZMP.erase(rob_unfiltData.ufilt_ZMP.begin());
            rob_unfiltData.ufilt_ZMP.push_back(rob_ZMP);
        }
    }



    geometry_msgs::Quaternion IMU_orient;
    geometry_msgs::Vector3 IMU_angVel;
    geometry_msgs::Vector3 IMU_linAcc;

    Vector4d _IMU_orient(0.0,0.0,0.0,0.0);
    Vector3d _IMU_angVel(0.0,0.0,0.0);
    Vector3d _IMU_linAcc(0.0,0.0,0.0);

    IMU_orient = sen_IMU.orientation;
    IMU_angVel = sen_IMU.angular_velocity;
    IMU_linAcc = sen_IMU.linear_acceleration;

    _IMU_orient[0] = IMU_orient.x; _IMU_orient[1] = IMU_orient.y; _IMU_orient[2] = IMU_orient.z; _IMU_orient[3] = IMU_orient.w;
    _IMU_angVel[0] = IMU_angVel.x; _IMU_angVel[1] = IMU_angVel.y; _IMU_angVel[2] = IMU_angVel.z;
    _IMU_linAcc[0] = IMU_linAcc.x; _IMU_linAcc[1] = IMU_linAcc.y; _IMU_linAcc[2] = IMU_linAcc.z;

    std::cout<<"Euler angles: "<<_IMU_orient[0]<<" "<<_IMU_orient[1]<<" "<<_IMU_orient[2]<<std::endl;
    for(unsigned int i=0;i<IMU_sense.rows();i++)
    {
        if(i<4)
            IMU_sense[i] = _IMU_orient[i];
        else if((i>=4)&&(i<7))
            IMU_sense[i] = _IMU_angVel[i-4];
        else
            IMU_sense[i] = _IMU_linAcc[i-7];
    }
    Vector3d _Eul(0.0,0.0,0.0);

    /*geometry_msgs::Quaternion Qmsg;
    Qmsg.x=_IMU_orient[0];
    Qmsg.y=_IMU_orient[1];  Qmsg.z=_IMU_orient[2];  Qmsg.w=_IMU_orient[3];
    tf::Quaternion tfQt;

    tf::quaternionMsgToTF(Qmsg,tfQt);
    tfScalar r,p,y;
    tf::Matrix3x3(tfQt).getRPY(r,p,y,1);*/
    _Eul[0] = _IMU_orient[0]*DEG2RAD; _Eul[1] = _IMU_orient[1]*DEG2RAD; _Eul[2] = _IMU_orient[2]*DEG2RAD;

/************************************** CoG, CoGvel and ZMP estimation (with real system) *******************************/
    // Base position and orientation
    Vector3d temp_relPos(0.0,0.0,0.0);
    Vector3d temp_Wpos(0.0,0.0,0.0);
    Vector3d temp_Lfpos(0.0,0.0,0.0);
    Vector3d temp_vel(0.0,0.0,0.0);
    VectorXd Q_base = VectorXd::Zero(rob_mod.dof_count);
    Q_base = Q_sense;
    Q_base(0) = 0; Q_base(1) = 0; Q_base(2) = 0;
    Q_base(3) = 0; Q_base(4) = 0; Q_base(5) = 0;
    std::cout<<"Q_base: "<<std::endl;
    std::cout<<Q_base.transpose()<<std::endl;
    temp_Wpos = CalcBodyToBaseCoordinates(rob_mod,Q_base,rob_mod.GetBodyId("Waist"),temp_relPos,false);
    temp_Lfpos = CalcBodyToBaseCoordinates(rob_mod,Q_base,rob_mod.GetBodyId("l_sole"),temp_relPos,false);
    //Q_sense[0] = BPdata.position.x;  Q_sense[1] = BPdata.position.y;  Q_sense[2] = BPdata.position.z;
    std::cout<<"Waist pos: "<<temp_Wpos.transpose()<<std::endl;
    std::cout<<"Lfoot pos: "<<temp_Lfpos.transpose()<<std::endl;

    Matrix3d RotX;
    RotX << 1, 0, 0,
            0, cos(_Eul[0]), -sin(_Eul[0]),
            0, sin(_Eul[0]), cos(_Eul[0]);

    Matrix3d RotY;
    RotY << cos(_Eul[1]), 0, sin(_Eul[1]),
            0, 1, 0,
            -sin(_Eul[1]), 0, cos(_Eul[1]);

    Matrix3d RotZ;
    RotZ << cos(_Eul[2]), -sin(_Eul[2]), 0,
            sin(_Eul[2]), cos(_Eul[2]), 0,
            0, 0, 1;

    /*** Q_sense(2) value to be multiplied by Rx(theta)*Ry(theta) ***/
    double ht = temp_Wpos(2)-temp_Lfpos(2);
    Vector3d temp_ht;
    temp_ht =temp_Wpos;
    temp_ht(2) = ht;
    Vector3d temp_RotHt(0.0,0.0,0.0);
    temp_RotHt = temp_ht.transpose()*RotY*RotX;
    std::cout<<"temp_RotHt: "<<temp_RotHt.transpose()<<std::endl;
    std::cout<<"lin_vel: "<<lin_vel.transpose()<<std::endl;
    Q_sense[0] = temp_RotHt(0); Q_sense[1] = temp_RotHt(1); Q_sense[2] = temp_RotHt(2);
    Q_sense[3] = _Eul[0]; Q_sense[4] = _Eul[1]; Q_sense[5] = _Eul[2];


    // Base linear and angular velocity
    Vector3d gravity_acc(0.0,0.0,-9.8);
    gravity_acc = gravity_acc.transpose()*RotZ*RotY*RotX;
    temp_vel = lin_vel + ((_IMU_linAcc - gravity_acc)*dt);

    /*Vector3d temp_linPos = Q_sense.head(3);
    temp_vel = (temp_linPos-lin_vel)/dt;
    std::cout<<"Q_sense(3): "<<Q_sense.head(3).transpose()<<std::endl;*/
    std::cout<<"dt: "<<dt<<std::endl;
    std::cout<<"IMU acc: "<<_IMU_linAcc.transpose()<<std::endl;
    std::cout<<"gravity_acc: "<<gravity_acc.transpose()<<std::endl;
    std::cout<<"temp_vel: "<<temp_vel.transpose()<<std::endl;

    lin_vel = temp_vel;

    //Qd_sense[0] = BOdata.linear.x; Qd_sense[1] = BOdata.linear.y; Qd_sense[2] = BOdata.linear.z;
    Qd_sense[0] = temp_vel(0); Qd_sense[1] = temp_vel(1); Qd_sense[2] = temp_vel(2);
    Qd_sense[3] = _IMU_angVel[0]*DEG2RAD; Qd_sense[4] = _IMU_angVel[1]*DEG2RAD; Qd_sense[5] = _IMU_angVel[2]*DEG2RAD;

    std::cout<<"Q values: "<<Q_sense.transpose()<<std::endl;
    //std::cout<<"Qd values: "<<Qd_sense.transpose()<<std::endl;
    double rob_mass = 0;
    robot1->Get_COG(Q_sense,Qd_sense,rob_mass,robCOM);
    //std::cout<<"--------Robot Mass: "<<rob_mass<<std::endl;
    std::cout<<"Robot COM: "<<robCOM.transpose()<<std::endl;

    robot1->Get_COG_Velocity(Q_sense,Qd_sense,link_vel,CoG_vel);

    CoG_Acc.setZero(3);
    CoG_Acc = (CoG_vel-CoG_vel_dt)/dt;
    robot1->Get_ZMP(robCOM,CoG_Acc,rob_ZMP);

    /* if(rob_filtData.filt_CGvel.size()>=49)
    {
        Vector4d vec_angle;
        motion_vec(vec_angle);
    }*/

    //add_noise(robCOM,0.0,0.025);
    //std::cout<<"Robot COM (after adding noise): "<<robCOM.transpose()<<std::endl;

    det_montime();

    CoG_vel_dt = CoG_vel;

    fallData.position.clear();
    fallData.velocity.clear();
    fallData.acceleration.clear();
    fallData.zmp.clear();
    rvizD.CoG.clear();
    for(unsigned int i=0; i<3; i++)
    {
        fallData.position.push_back(robCOM[i]);
        rvizD.CoG.push_back(robCOM[i]);
        fallData.velocity.push_back(CoG_vel[i]);
        fallData.acceleration.push_back(CoG_Acc[i]);
        fallData.zmp.push_back(rob_ZMP[i]);
    }

    if(rob_unfiltData.ufilt_CGpos.size()<monitor_bwidth)
    {
        rob_unfiltData.ufilt_CGpos.push_back(robCOM);
        rob_unfiltData.ufilt_CGvel.push_back(CoG_vel);
        rob_unfiltData.ufilt_CGacc.push_back(CoG_Acc);
        rob_unfiltData.ufilt_ZMP.push_back(rob_ZMP);
    }
    else
    {
        rob_unfiltData.ufilt_CGpos.erase(rob_unfiltData.ufilt_CGpos.begin());
        rob_unfiltData.ufilt_CGpos.push_back(robCOM);
        rob_unfiltData.ufilt_CGvel.erase(rob_unfiltData.ufilt_CGvel.begin());
        rob_unfiltData.ufilt_CGvel.push_back(CoG_vel);
        rob_unfiltData.ufilt_CGacc.erase(rob_unfiltData.ufilt_CGacc.begin());
        rob_unfiltData.ufilt_CGacc.push_back(CoG_Acc);
        rob_unfiltData.ufilt_ZMP.erase(rob_unfiltData.ufilt_ZMP.begin());
        rob_unfiltData.ufilt_ZMP.push_back(rob_ZMP);
    }
/************************************** End of CoG, CoGvel and ZMP estimation ******************************/

    fallData.orientation.clear();
    fallData.angular_vel.clear();
    fallData.linear_acc.clear();
    for(unsigned int i=0; i<3; i++)
    {
        //std::cout<<"Storing IMU data !!!"<<std::endl;
        //std::cout<<"Euler angles: "<<_Eul[i]<<std::endl;
        fallData.orientation.push_back(_Eul[i]);
        fallData.angular_vel.push_back(_IMU_angVel[i]);
        fallData.linear_acc.push_back(_IMU_linAcc[i]);
    }
    if(rob_unfiltData.ufilt_IMUorient.size()<monitor_bwidth)
    {
        rob_unfiltData.ufilt_IMUorient.push_back(_Eul);
        rob_unfiltData.ufilt_IMUangvel.push_back(_IMU_angVel);
        rob_unfiltData.ufilt_IMUlinacc.push_back(_IMU_linAcc);
    }
    else
    {
        rob_unfiltData.ufilt_IMUorient.erase(rob_unfiltData.ufilt_IMUorient.begin());
        rob_unfiltData.ufilt_IMUorient.push_back(_Eul);
        rob_unfiltData.ufilt_IMUangvel.erase(rob_unfiltData.ufilt_IMUangvel.begin());
        rob_unfiltData.ufilt_IMUangvel.push_back(_IMU_angVel);
        rob_unfiltData.ufilt_IMUlinacc.erase(rob_unfiltData.ufilt_IMUlinacc.begin());
        rob_unfiltData.ufilt_IMUlinacc.push_back(_IMU_linAcc);
    }


    /*std::cout<<"-------------Orientation: "<<std::endl;
        std::cout<<_IMU_orient.transpose()<<std::endl;

        std::cout<<"-------------Angular Velocity: "<<std::endl;
        std::cout<<_IMU_angVel.transpose()<<std::endl;

        std::cout<<"-------------Linear Acceleration: "<<std::endl;
        std::cout<<_IMU_linAcc.transpose()<<std::endl;

        std::cout<<"-------------IMU data:--------------"<<std::endl;
        std::cout<<IMU_sense.transpose()<<std::endl;*/
    /*std::cout<<"--------------- Left foot contact ---------------"<<std::endl;
    L_FT_sense[0] = sen_LFT.force.x; L_FT_sense[1] = sen_LFT.force.y; L_FT_sense[2] = sen_LFT.force.z;
    L_FT_sense[3] = sen_LFT.torque.x; L_FT_sense[4] = sen_LFT.torque.y; L_FT_sense[5] = sen_LFT.torque.z;

    R_FT_sense[0] = sen_RFT.force.x; R_FT_sense[1] = sen_RFT.force.y; R_FT_sense[2] = sen_RFT.force.z;
    R_FT_sense[3] = sen_RFT.torque.x; R_FT_sense[4] = sen_RFT.torque.y; R_FT_sense[5] = sen_RFT.torque.z;*/

    fallData.Lfeet_force.clear();
    fallData.Rfeet_force.clear();
    for(unsigned int j=0; j<6; j++)
    {
        if(j<3)
            //fallData.Lfeet_force.push_back(L_FT_sense[j]);
        fallData.Lfeet_force.push_back(0.0);
        else
            //fallData.Rfeet_force.push_back(R_FT_sense[j-3]);
        fallData.Rfeet_force.push_back(0.0);
    }

    if( rob_unfiltData.ufilt_lft_Force.size()<monitor_bwidth)
    {
        rob_unfiltData.ufilt_lft_Force.push_back(L_FT_sense.segment(0,3));
        rob_unfiltData.ufilt_rft_Force.push_back(R_FT_sense.segment(0,3));
    }
    else
    {
        rob_unfiltData.ufilt_lft_Force.erase(rob_unfiltData.ufilt_lft_Force.begin());
        rob_unfiltData.ufilt_lft_Force.push_back(L_FT_sense.segment(0,3));
        rob_unfiltData.ufilt_rft_Force.erase(rob_unfiltData.ufilt_rft_Force.begin());
        rob_unfiltData.ufilt_rft_Force.push_back(R_FT_sense.segment(0,3));
    }

    Vector3d temp_Lftpos(0.0,0.0,0.0);
    Vector3d dist_Lftpos(0.0,0.0,0.0);
   // Vector3d temp_relPos(0.0,0.0,0.0);
    Vector3d temp_basepos(0.0,0.0,0.0);
    VectorXd Q_fsole = VectorXd::Zero(rob_mod.dof_count);
    //VectorXd Q_base = VectorXd::Zero(rob_mod.dof_count);

    Q_base = Q_sense;
    Q_base(0) = 0.0; Q_base(1) = 0.0; Q_base(2) = 0.0;
    temp_Lftpos = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("l_sole"),temp_relPos,true);

    gazebo_msgs::ContactState LfootCon;
    temp_LfConPos.clear();
    con_state.push_back(sen_LCon.states.size());
    VectorXi cPos = VectorXi::Zero(sen_LCon.states.size());
    unsigned int maxCon = 0;

    if(sen_LCon.states.size()>=1)
    {
        for(unsigned int j=0; j<sen_LCon.states.size();j++)
        {
            LfootCon = sen_LCon.states[j];
            cPos(j) = LfootCon.contact_positions.size();
        }
        cPos.maxCoeff(&maxCon);
        con_statePos.push_back(cPos);
        //std::cout<<"No. of contact states (Left): "<<sen_LCon.states.size()<<std::endl;
        //std::cout<<"Contact Points at each state: "<<cPos.transpose()<<std::endl;

        // LfootCon = sen_LCon.states[maxCon];
        //cPos = LfootCon.contact_positions.size();
        geometry_msgs::Vector3 tempF, tempP, tempN;
        geometry_msgs::Wrench tempW;
        Vector3d EtempF; Vector3d EtempP; Vector3d EtempN;
        std::string tempNam;
        unsigned int nCon;
        for(unsigned int k=0; k<cPos.size();k++)
        {
            LfootCon = sen_LCon.states[k];
            nCon = LfootCon.depths.size();
            for(unsigned int j=0;j<nCon;j++)
            {
                tempW = LfootCon.wrenches[j];
                EtempF[0]=tempW.force.x; EtempF[1]=tempW.force.y; EtempF[2]=tempW.force.z;
                LfCon.Force.push_back(EtempF);

                tempP = LfootCon.contact_positions[j];
                EtempP[0]=tempP.x; EtempP[1]=tempP.y; EtempP[2]=tempP.z;
                //std::cout<<"EtempP (left): "<<EtempP.transpose()<<std::endl;
                //std::cout<<"temp_Lftpos (before proj): "<<temp_Lftpos.transpose()<<std::endl;
                //fsole_proj(dist_Lftpos,temp_Lftpos,EtempP);
                //std::cout<<"Left soft hand position: "<<std::endl;
                //Q_sense(14) = 0.0;
                //std::cout<<(CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("LSoftHand"),temp_relPos,false)).transpose()<<std::endl;
                //std::cout<<"dist_Lftpos: "<<dist_Lftpos.transpose()<<std::endl;
                //std::cout<<"base position: "<<temp_basepos.transpose()<<std::endl;
                temp_LfConPos.push_back(dist_Lftpos);
                //LfCon.Pos.push_back(dist_Lftpos);
                LfCon.Pos.push_back(EtempP);

                tempN = LfootCon.contact_normals[j];
                EtempN[0]=tempN.x; EtempN[1]=tempN.y; EtempN[2]=tempN.z;
                LfCon.Normal.push_back(EtempN);

                tempNam = LfootCon.collision1_name;
                LfCon.Name.push_back(tempNam);
            }
        }

        /*for(unsigned int k=0; k<nCon; k++)
        {
            std::cout<<"--------------Contact: "<<k<<std::endl;
            //std::cout<<"Collission name 1: "<<LfCon.Name[k]<<std::endl;
            std::cout<<"Position: "<<LfCon.Pos[k].transpose()<<std::endl;
            //std::cout<<"Force: "<<LfCon.Force[k].transpose()<<std::endl;
            //std::cout<<"Normal: "<<LfCon.Normal[k].transpose()<<std::endl;
        }*/
        if(Lf_conPos_Uthres(0)==0)
        {
            MatrixXd Lft_cons = MatrixXd::Zero(4,3);

            /*for(unsigned int i=0; i<LfCon.Pos.size(); i++)
            {
                Lft_cons.row(i) = LfCon.Pos[i]-temp_Lftpos;
            }*/

            std::string fcon_name[] = {"l_foot_upper_left_link","l_foot_upper_right_link",
                                       "l_foot_lower_left_link","l_foot_lower_right_link"};
            const char *c;
            for(unsigned int i=0; i<4; i++)
            {
                c = fcon_name[i].c_str();
                Lft_cons.row(i) = CalcBodyToBaseCoordinates(rob_mod,Q_fsole,rob_mod.GetBodyId(c),temp_relPos,true);
            }
            Lf_conPos_Uthres = Lft_cons.colwise().maxCoeff();
            Lf_conPos_Lthres = Lft_cons.colwise().minCoeff();
        }

        robot1->Get_footPrSen(Q_sense,lft_senBlks,rft_senBlks);
        robot1->LPR_Analyses(LfCon.Pos,lft_senBlks,Lact_senBlks,lft_Area,lft_SupPolygon);
        lft_senBlks.clear();
        LfCon.Force.clear(); LfCon.Name.clear(); LfCon.Normal.clear();
        LfCon.Pos.clear();
    }
    else
    {
        lft_Area = 0.0;
        //std::cout<<"No contacts received from the simulator (Left foot) !!!"<<std::endl;
    }

    //std::cout<<"------------------- Right foot contact -----------------"<<std::endl;
    Vector3d temp_Rftpos(0.0,0.0,0.0);
    Vector3d dist_Rftpos(0.0,0.0,0.0);
    temp_Rftpos = CalcBodyToBaseCoordinates(rob_mod,Q_sense,rob_mod.GetBodyId("r_sole"),temp_relPos,true);
    gazebo_msgs::ContactState RfootCon;
    temp_RfConPos.clear();

    if(sen_RCon.states.size()>=1)
    {
        cPos.setZero(sen_RCon.states.size());
        for(unsigned int j=0; j<sen_RCon.states.size();j++)
        {
            RfootCon = sen_RCon.states[j];
            cPos(j) = RfootCon.contact_positions.size();
        }
        //std::cout<<"No. of contact states (Right): "<<sen_RCon.states.size()<<std::endl;
        //std::cout<<"Contact Points at each state: "<<cPos.transpose()<<std::endl;
        cPos.maxCoeff(&maxCon);

        geometry_msgs::Vector3 tempF, tempP, tempN;
        geometry_msgs::Wrench tempW;
        Vector3d EtempF; Vector3d EtempP; Vector3d EtempN;
        std::string tempNam;

        unsigned int nCon;
        for(unsigned int k=0; k<cPos.size();k++)
        {
            RfootCon = sen_RCon.states[k];
            nCon = RfootCon.depths.size();
            for(unsigned int j=0;j<nCon;j++)
            {
                tempW = RfootCon.wrenches[j];
                EtempF[0]=tempW.force.x; EtempF[1]=tempW.force.y; EtempF[2]=tempW.force.z;
                RfCon.Force.push_back(EtempF);

                tempP = RfootCon.contact_positions[j];
                EtempP[0]=tempP.x; EtempP[1]=tempP.y; EtempP[2]=tempP.z;

                //std::cout<<"EtempP (right): "<<EtempP.transpose()<<std::endl;
                //std::cout<<"temp_Rftpos (before proj): "<<temp_Rftpos.transpose()<<std::endl;
                //fsole_proj(dist_Rftpos,temp_Rftpos,EtempP);
                //RfCon.Pos.push_back(dist_Rftpos);
                RfCon.Pos.push_back(EtempP);
                //std::cout<<"dist_ftpos: "<<dist_Rftpos.transpose()<<std::endl;
                temp_RfConPos.push_back(dist_Rftpos);

                tempN = RfootCon.contact_normals[j];
                EtempN[0]=tempN.x; EtempN[1]=tempN.y; EtempN[2]=tempN.z;
                RfCon.Normal.push_back(EtempN);

                tempNam = RfootCon.collision1_name[j];
                //std::cout<<"Colliding object: "<<tempNam<<std::endl;
                RfCon.Name.push_back(tempNam);
            }
        }

        /*for(unsigned int k=0; k<nCon; k++)
        {
            std::cout<<"--------------Contact: "<<k<<std::endl;
            std::cout<<"Collission name 1: "<<RfCon.Name[k]<<std::endl;
            std::cout<<"Position: "<<RfCon.Pos[k].transpose()<<std::endl;
            std::cout<<"Force: "<<RfCon.Force[k].transpose()<<std::endl;
            std::cout<<"Normal: "<<RfCon.Normal[k].transpose()<<std::endl;
        }*/

        if(Rf_conPos_Uthres(0)==0)
        {

            MatrixXd Rft_cons = MatrixXd::Zero(4,3);

            /*for(unsigned int i=0; i<RfCon.Pos.size(); i++)
            {
                Rft_cons.row(i) = RfCon.Pos[i]-temp_Rftpos;
            }*/
            std::string fcon_name[] = {"r_foot_upper_left_link","r_foot_upper_right_link",
                                       "r_foot_lower_left_link","r_foot_lower_right_link"};
            const char *c;
            for(unsigned int i=0; i<4; i++)
            {
                c = fcon_name[i].c_str();
                Rft_cons.row(i) = CalcBodyToBaseCoordinates(rob_mod,Q_fsole,rob_mod.GetBodyId(c),temp_relPos,true);
            }

            Rf_conPos_Uthres = Rft_cons.colwise().maxCoeff();
            Rf_conPos_Lthres = Rft_cons.colwise().minCoeff();
        }

        robot1->RPR_Analyses(RfCon.Pos,rft_senBlks,Ract_senBlks,rft_Area,rft_SupPolygon);
        rft_senBlks.clear();
        RfCon.Force.clear(); RfCon.Name.clear(); RfCon.Normal.clear(); RfCon.Pos.clear();
    }
    else
    {
        rft_Area =0.0;
        //std::cout<<"No contacts received from the simulator (Right foot) !!!"<<std::endl;
    }

    /*if((lft_SupPolygon.rows()>=1)&&(rft_SupPolygon.rows()>=1))
    {
        //robot1->Get_SupPolygon(lft_SupPolygon,rft_SupPolygon,rob_SupPolygon);
        rob_SupPolygon = MatrixXd::Zero((lft_SupPolygon.rows()+rft_SupPolygon.rows()),3);
        rob_SupPolygon.topRows(lft_SupPolygon.rows()) = lft_SupPolygon;
        rob_SupPolygon.bottomRows(rft_SupPolygon.rows()) = rft_SupPolygon;
        //std::cout<<"Robot support polygon: "<<std::endl;
        //std::cout<<rob_SupPolygon<<std::endl;
    }
    else
    {
        if(lft_SupPolygon.rows()>=1)
            rob_SupPolygon = MatrixXd::Zero((lft_SupPolygon.rows()),3);
        else if(rft_SupPolygon.rows()>=1)
            rob_SupPolygon = MatrixXd::Zero((rft_SupPolygon.rows()),3);
    }*/
    rvizD.SupPolyg.clear();

    /*if(sen_Polyg.polygon.points.size()>0)
    {
    rob_SupPolygon = MatrixXd::Zero(sen_Polyg.polygon.points.size()+1,3);
    for(unsigned int i=0;i<rob_SupPolygon.rows()-1;i++)
    {
        rob_SupPolygon(i,0) = sen_Polyg.polygon.points[i].x;
        rvizD.SupPolyg.push_back(rob_SupPolygon(i,0));
        rob_SupPolygon(i,1) = sen_Polyg.polygon.points[i].y;
        rvizD.SupPolyg.push_back(rob_SupPolygon(i,1));
        rob_SupPolygon(i,2) = sen_Polyg.polygon.points[i].z;
        rvizD.SupPolyg.push_back(rob_SupPolygon(i,2));
    }
        rob_SupPolygon.row(rob_SupPolygon.rows()-1) = rob_SupPolygon.row(0);

        std::cout<<"Robot's complete support polygon:"<<std::endl;
        std::cout<<rob_SupPolygon<<std::endl;
    }*/
    if((lft_SupPolygon.rows()>=1)||(rft_SupPolygon.rows()>=1))
    {
        robot1->Get_SupPolygon2(lft_SupPolygon,rft_SupPolygon,rob_SupPolygon);
        for(unsigned int i=0;i<rob_SupPolygon.rows();i++)
        {
            for(unsigned int j=0;j<rob_SupPolygon.cols();j++)
            {
                rvizD.SupPolyg.push_back(rob_SupPolygon(i,j));
            }
        }
        //std::cout<<"Robot's complete support polygon:"<<std::endl;
        //std::cout<<rob_SupPolygon.rows()<<std::endl;
    }

    //std::cout<<"No problem with get suppolygon module also"<<std::endl;


    fallData.Lfeet_conArea.clear();
    fallData.Rfeet_conArea.clear();
    fallData.rob_conArea.clear();
    fallData.Lfeet_conArea.push_back(lft_Area);
    fallData.Rfeet_conArea.push_back(rft_Area);
    if(rob_SupPolygon.rows()>=1)
         fallData.rob_conArea.push_back(robot1->polyArea(rob_SupPolygon));
    else
         fallData.rob_conArea.push_back(0);

    if(rob_unfiltData.ufilt_lft_conArea.size()<monitor_bwidth)
    {
        rob_unfiltData.ufilt_lft_conArea.push_back(lft_Area);
        rob_unfiltData.ufilt_rft_conArea.push_back(rft_Area);
        if(rob_SupPolygon.rows()>=1)
            rob_ftArea.push_back(robot1->polyArea(rob_SupPolygon));
        else
            rob_ftArea.push_back(0);
    }
    else
    {
        rob_unfiltData.ufilt_lft_conArea.erase(rob_unfiltData.ufilt_lft_conArea.begin());
        rob_unfiltData.ufilt_lft_conArea.push_back(lft_Area);
        rob_unfiltData.ufilt_rft_conArea.erase(rob_unfiltData.ufilt_rft_conArea.begin());
        rob_unfiltData.ufilt_rft_conArea.push_back(rft_Area);
        if(rob_SupPolygon.rows()>=1)
        {
            rob_ftArea.erase(rob_ftArea.begin());
            rob_ftArea.push_back(robot1->polyArea(rob_SupPolygon));
        }
        else
        {
            rob_ftArea.erase(rob_ftArea.begin());
            rob_ftArea.push_back(0);
        }

    }

    dataCount = dataCount+1;
    std::cout<<"----------------------------------------------"<<"Data Count: "<<dataCount<<"----------------------------------------"<<std::endl;

    gazebo_msgs::ContactState PforceCon;
    std_msgs::Float64 msg,msg2;

    fallData.PushForce.clear();

    if((sen_PCon.states.size()>=1))
    {
        if(Pf_set.empty())
        {
            Pf_set.push_back(Pforce);
        }
        else if(Pf_set.size()<fcount)
        {
            Pf_set.push_back(Pforce);
            Pforce_mag.push_back(Pf_mag);
            Pf_mag.setZero(3);
        }

        if(retract_ram ==1)
            retract_ram=0;

        PforceCon = sen_PCon.states[0];
        geometry_msgs::Vector3 tempF, tempP, tempN;
        geometry_msgs::Wrench tempW;
        Vector3d EtempF; Vector3d EtempP; Vector3d EtempN;
        std::string tempNam;

        unsigned int nCon = PforceCon.depths.size();
        unsigned int dcount = 0;
        VectorXd con_depth = VectorXd::Zero(nCon);

        tempW = PforceCon.total_wrench;
        fallData.PushForce.push_back(tempW.force.x);
        fallData.PushForce.push_back(tempW.force.y);
        fallData.PushForce.push_back(tempW.force.z);

        double force_mag;
        force_mag = sqrt(pow(fallData.PushForce[0],2.0) + pow(fallData.PushForce[1],2.0) + pow(fallData.PushForce[2],2.0));

        unsigned int fpos;
        Pf_mag.minCoeff(&fpos);
        Pf_mag(fpos) = force_mag;


        /*for(unsigned int j=0;j<nCon;j++)
        {
            if(PforceCon.depths[j]>=0.001)
                dcount++;
            /*tempW = PforceCon.wrenches[j];
            EtempF[0]=tempW.force.x; EtempF[1]=tempW.force.y; EtempF[2]=tempW.force.z;
            PfCon.Force.push_back(EtempF);

            tempP = PforceCon.contact_positions[j];
            EtempP[0]=tempP.x; EtempP[1]=tempP.y; EtempP[2]=tempP.z;
            PfCon.Pos.push_back(EtempP);

            tempN = PforceCon.contact_normals[j];
            EtempN[0]=tempN.x; EtempN[1]=tempN.y; EtempN[2]=tempN.z;
            PfCon.Normal.push_back(EtempN);

            tempNam = PforceCon.collision1_name;
            PfCon.Name.push_back(tempNam);
        }*/

        /*if((tempW.force.x>=Pforce))
        {
        std::cout<<"Negating the push"<<std::endl;
        ros::Duration(0.2).sleep();
        msg.data = -Pforce;
        pub2.publish(msg);
        }*/
    }
    else
    {
        fallData.PushForce.push_back(0.0);
        fallData.PushForce.push_back(0.0);
        fallData.PushForce.push_back(0.0);
    }

    msg2.data = Zpos;
    pub3.publish(msg2);
    std::cout<<"/---------------------------------------------------- end (Extract_data) ---------------------------------"<<std::endl;
}

// Retract the ram after exerting force on the robot
void fall_detection_mod::Retract_force()
{
    std::cout<<"/***************************************** Retract_force *************************************/"<<std::endl;
    std_msgs::Float64 msg;
    std::cout<<"Pushing force x: "<<fallData.PushForce[0]<<std::endl;
    std::cout<<"Pushing force y: "<<fallData.PushForce[1]<<std::endl;
    std::cout<<"Pushing force z: "<<fallData.PushForce[2]<<std::endl;
    std::cout<<"Commanded force: "<<Pforce<<std::endl;
    double force_mag;
    force_mag = sqrt(pow(fallData.PushForce[0],2.0) + pow(fallData.PushForce[1],2.0) + pow(fallData.PushForce[2],2.0));
    std::cout<<"Measured force: "<<force_mag<<std::endl;
    if((Pforce > 0.0)&&(retract_ram==0))
    {
        if((fallData.PushForce[0]>=Pforce)||(force_mag>0.0))
        {
            ros::Duration(0.002).sleep();
            msg.data = -Pforce;
            pub2.publish(msg);
            retract_ram = 1;
            //ros::Duration(0.1).sleep();
            //std_srvs::Empty srv;
            //pause_Sim.call(srv);
        }
    }
    std::cout<<"/-------------------------------------------- end (Retract_force) ----------------------------/"<<std::endl;
}

// Filters the raw data, by calling the filtering routine
void fall_detection_mod::Filter_data()
{
    std::cout<<"/*********************************************** Filter_data *********************************/"<<std::endl;
    fallData.MaxInd.clear();
    fallData.MinInd.clear();

    if((rob_unfiltData.ufilt_CGpos.size()==monitor_bwidth)&&(rob_unfiltData.ufilt_lft_conArea.size()==monitor_bwidth)
            &&(rob_unfiltData.ufilt_IMUorient.size()==monitor_bwidth)&&(rob_unfiltData.ufilt_lft_Force.size()==monitor_bwidth))
    {

        /*------------------------------------ CG Data Filtering -------------------------------------------*/
        std::cout<<"/********** Filtering CG **********/"<<std::endl;
        std::cout<<"CG position --------"<<std::endl;
        Vector3d temp(0.0,0.0,0.0);
        //filter_dataM(rob_unfiltData.ufilt_CGpos,3,3,rob_filtData.filt_CGpos);
        rob_filtData.filt_CGpos = MatrixXd::Zero(monitor_bwidth,3);
        for(unsigned int i=0; i<rob_unfiltData.ufilt_CGpos.size();i++)
        {
            rob_filtData.filt_CGpos.row(i) = rob_unfiltData.ufilt_CGpos[i];
        }
        temp = rob_filtData.filt_CGpos.colwise().maxCoeff();
        //Set_fallindV(temp,max_thres.CGPos_lmt,2,"geq");
        Set_fallindV2(temp,max_thres.CGPos_lmt,min_thres.CGPos_lmt,2,1,"geq");
        temp.setZero(3);
        temp = rob_filtData.filt_CGpos.colwise().minCoeff();
        //Set_fallindV(temp,min_thres.CGPos_lmt,2,"leq");
        Set_fallindV2(temp,max_thres.CGPos_lmt,min_thres.CGPos_lmt,2,1,"leq");
        temp.setZero(3);

        std::cout<<"CG velocity --------"<<std::endl;

        filter_dataM(rob_unfiltData.ufilt_CGvel,h_frate_ac,h_frate_ac,rob_filtData.filt_CGvel);
        temp = rob_filtData.filt_CGvel.colwise().maxCoeff();
        //Set_fallindV(temp,max_thres.CGVel_lmt,2,"geq");
        Set_fallindV2(temp,max_thres.CGVel_lmt,min_thres.CGVel_lmt,2,1.0,"geq");
        temp.setZero(3);
        temp = rob_filtData.filt_CGvel.colwise().minCoeff();
        //Set_fallindV(temp,min_thres.CGVel_lmt,2,"leq");
        Set_fallindV2(temp,max_thres.CGVel_lmt,min_thres.CGVel_lmt,2,1.0,"leq");
        temp.setZero(3);

        Vector4d vec_angle;
        motion_vec(vec_angle);

        /*std::cout<<"CG acceleration --------"<<std::endl;
        rob_filtData.filt_CGacc = filter_dataM(rob_unfiltData.ufilt_CGacc,h_frate_ac,m_frate);
        temp = rob_filtData.filt_CGacc.colwise().maxCoeff();
        Set_fallindV(temp,max_thres.CGAcc_lmt,2,"geq");
        temp.setZero(3);
        temp = rob_filtData.filt_CGacc.colwise().minCoeff();
        Set_fallindV(temp,min_thres.CGAcc_lmt,2,"leq");
        temp.setZero(3);*/

        /*------------------------------------ ZMP Data Filtering -------------------------------------------*/
        std::cout<<"/********** Filtering ZMP **********/"<<std::endl;
        std::cout<<"ZMP position --------"<<std::endl;
        /* std::cout<<"Unfiltered data"<<std::endl;
        for(unsigned int k=0;k<50;k++)
        {
        std::cout<<rob_unfiltData.ufilt_ZMP[k].transpose()<<std::endl;
        }*/
        // print_MatVec("ZMP_ufilt_data.txt",rob_unfiltData.ufilt_ZMP);
        std::cout<<"unfilt data size: "<<rob_unfiltData.ufilt_ZMP.size()<<std::endl;
        filter_dataM(rob_unfiltData.ufilt_ZMP,h_frate_zmp,m_frate_zmp,rob_filtData.filt_ZMP);
        /*std::cout<<"filtered data"<<std::endl;
        std::cout<<rob_filtData.filt_ZMP<<std::endl;*/
        // print_Mat("ZMP_filt_data.txt",rob_filtData.filt_ZMP);
        temp = rob_filtData.filt_ZMP.colwise().maxCoeff();
        //Set_fallindV(temp,max_thres.ZMP_lmt,2,"geq");
        std::cout<<"thres size: "<<max_thres.ZMP_lmt.size()<<std::endl;
        std::cout<<"max_thres: "<<max_thres.ZMP_lmt[0]<<" "<<max_thres.ZMP_lmt[1]<<std::endl;
        Set_fallindV2(temp,max_thres.ZMP_lmt,min_thres.ZMP_lmt,2,1.0,"geq");
        temp.setZero(3);
        temp = rob_filtData.filt_ZMP.colwise().minCoeff();
        //Set_fallindV(temp,min_thres.ZMP_lmt,2,"leq");
        Set_fallindV2(temp,max_thres.ZMP_lmt,min_thres.ZMP_lmt,2,1.0,"leq");
        temp.setZero(3);
        //std_srvs::Empty srv;
        //pause_Sim.call(srv);
        /*------------------------------------ IMU Data Filtering -------------------------------------------*/
        std::cout<<"/********** Filtering IMU **********/"<<std::endl;
        std::cout<<"IMU orient --------"<<std::endl;
        temp.setZero(3);
        //filter_dataM(rob_unfiltData.ufilt_IMUorient,3,3,rob_filtData.filt_IMUorient);
        rob_filtData.filt_IMUorient = MatrixXd::Zero(monitor_bwidth,3);
        for(unsigned int i=0; i<rob_unfiltData.ufilt_IMUorient.size();i++)
        {
            rob_filtData.filt_IMUorient.row(i) = rob_unfiltData.ufilt_IMUorient[i];
        }
        temp = rob_filtData.filt_IMUorient.colwise().maxCoeff();
        //Set_fallindV(temp,max_thres.IMUorient_lmt,2,"geq");
        Set_fallindV2(temp,max_thres.IMUorient_lmt,min_thres.IMUorient_lmt,2,1.0,"geq");
        temp.setZero(3);
        temp = rob_filtData.filt_IMUorient.colwise().minCoeff();
        //Set_fallindV(temp,min_thres.IMUorient_lmt,2,"leq");
        Set_fallindV2(temp,max_thres.IMUorient_lmt,min_thres.IMUorient_lmt,2,1.0,"leq");
        temp.setZero(3);

        std::cout<<"IMU angular velocity --------"<<std::endl;
        filter_dataM(rob_unfiltData.ufilt_IMUangvel,h_frate_ac,h_frate_ac,rob_filtData.filt_IMUangvel);
        temp = rob_filtData.filt_IMUangvel.colwise().maxCoeff();
        //Set_fallindV(temp,max_thres.IMUangvel_lmt,2,"geq");
        Set_fallindV2(temp,max_thres.IMUangvel_lmt,min_thres.IMUangvel_lmt,2,1.0,"geq");
        temp.setZero(3);
        temp = rob_filtData.filt_IMUangvel.colwise().minCoeff();
        //Set_fallindV(temp,min_thres.IMUangvel_lmt,2,"leq");
        Set_fallindV2(temp,max_thres.IMUangvel_lmt,min_thres.IMUangvel_lmt,2,1.0,"leq");
        temp.setZero(3);

        /*----------------------------- Left Feet Contact sensor Data Filtering ----------------------------*/
        std::cout<<"/********** Filtering LFT Force **********/"<<std::endl;

        VectorXd lft_force_grad, rft_force_grad;
        VectorXd ft_temp;
        double con_dat_size = 5;
        temp.setZero(3);
        double temp_d, temp_d2;
        lft_force_grad.resize(rob_filtData.filt_lft_Force.rows());
        lft_force_grad.setZero(rob_filtData.filt_lft_Force.rows());

        rft_force_grad.resize(rob_filtData.filt_rft_Force.rows());
        rft_force_grad.setZero(rob_filtData.filt_rft_Force.rows());

        //std::cout<<"Lft force --------"<<std::endl;
        //std::cout<<"Unfiltered force: "<<std::endl;
        filter_dataM(rob_unfiltData.ufilt_lft_Force,h_frate_ac,m_frate,rob_filtData.filt_lft_Force);
        std::cout<<"Lft force (max): "<<std::endl;
        ft_temp = rob_filtData.filt_lft_Force.col(2);
        std::cout<<ft_temp.tail(5).maxCoeff()<<std::endl;
        std::cout<<"Force limit: "<<max_thres.Lft_force_lmt<<std::endl;
        std::cout<<"Lft force (min): "<<std::endl;
        std::cout<<ft_temp.tail(5).minCoeff()<<std::endl;
        std::cout<<"Force limit: "<<min_thres.Lft_force_lmt<<std::endl;
        if((ft_temp.tail(5).maxCoeff()<max_thres.Lft_force_lmt)&&(ft_temp.tail(5).minCoeff()<min_thres.Lft_force_lmt))
            Lft_force_mon = 1;
        else
            Lft_force_mon = 0;
        /*temp = rob_filtData.filt_lft_Force.colwise().maxCoeff();
        temp_d = sDeviation(rob_filtData.filt_lft_Force.cols(2));
        Set_fallindD(temp_d,max_thres.Lft_force_lmt,"leq");
        temp_d = 0.0;*/
        /*temp = rob_filtData.filt_lft_Force.colwise().minCoeff();
        Set_fallindD(temp(2),min_thres.Lft_force_lmt,"leq");
        temp.setZero(3);*/

        //std::cout<<"Lft force (gradient) --------"<<std::endl;
        //std::cout<<"left force gradient size: "<<lft_force_grad.size()<<std::endl;

        lft_force_grad = gradient(rob_filtData.filt_lft_Force.col(2));
        //std::cout<<"Left force gradient: "<<std::endl;
        //std::cout<<lft_force_grad<<std::endl;
        //temp_d = lft_force_grad.maxCoeff();
        temp_d = sDeviation(lft_force_grad);
        //Set_fallindD(temp_d,max_thres.LftF_grad,"leq");
        //temp_d = 0.0;
        /*temp_d = lft_force_grad.minCoeff();
        Set_fallindD(temp(2),min_thres.LftF_grad,"leq");
        temp_d = 0.0;*/
//        std::cout<<"Filtering contact area !!"<<std::endl;
        filter_dataV(rob_unfiltData.ufilt_lft_conArea,h_frate_ac,h_frate_ac,rob_filtData.filt_lft_conArea);
        /*std::cout<<"Unfiltered contact area (Left Foot): "<<std::endl;
        for(unsigned int k=0;k<50;k++)
        {
            std::cout<<rob_unfiltData.ufilt_lft_conArea[k]<<" ";
        }
        std::cout<<std::endl;*/
        //std::cout<<"Filtered contact area (Left foot): "<<std::endl;
        //std::cout<<rob_filtData.filt_lft_conArea.transpose()<<std::endl;
        //temp_d = rob_filtData.filt_lft_conArea.minCoeff();
        temp_d2 = sDeviation(rob_filtData.filt_lft_conArea.tail(con_dat_size));
        double meanA = 0.0;
        meanA = (rob_filtData.filt_lft_conArea.tail(con_dat_size).sum())/con_dat_size;//rob_filtData.filt_lft_conArea.size();
        std::cout<<"Mean area: "<<meanA<<std::endl;
        Get_footFallindD(temp_d,min_thres.LftF_grad,max_thres.LftF_grad,temp_d2,
                         max_thres.Lft_area_lmt,meanA);
        //Set_fallindD(temp_d,max_thres.Lft_area_lmt,"leq");
        temp_d = 0.0;
        temp_d2 = 0.0;

        /*----------------------------- Right Feet Contact sensor Data Filtering ----------------------------*/
        std::cout<<"/********** Filtering RFT Force **********/"<<std::endl;
        filter_dataM(rob_unfiltData.ufilt_rft_Force,h_frate_ac,m_frate,rob_filtData.filt_rft_Force);
        std::cout<<"Rft force (max): "<<std::endl;
        ft_temp = rob_filtData.filt_rft_Force.col(2);
        std::cout<<ft_temp.tail(5).maxCoeff()<<std::endl;
        std::cout<<"Force limit: "<<max_thres.Rft_force_lmt<<std::endl;
        std::cout<<"Rft force (min): "<<std::endl;
        std::cout<<ft_temp.tail(5).minCoeff()<<std::endl;
        std::cout<<"Force limit: "<<min_thres.Rft_force_lmt<<std::endl;
        if((ft_temp.tail(5).maxCoeff()<max_thres.Rft_force_lmt)&&(ft_temp.tail(5).minCoeff()<min_thres.Rft_force_lmt))
            Rft_force_mon = 1;
        else
            Rft_force_mon = 0;
        //temp_d = sDeviation(rob_filtData.filt_rft_Force.cols(2));
        //Set_fallindD(temp_d,max_thres.Rft_force_lmt,"leq");
        //temp_d=0.0;
        /*temp = rob_filtData.filt_rft_Force.colwise().minCoeff();
        Set_fallindD(temp(2),min_thres.Rft_force_lmt,"leq");
        temp.setZero(3);*/

        //std::cout<<"Rft force (gradient) --------"<<std::endl;
        rft_force_grad = gradient(rob_filtData.filt_rft_Force.col(2));
        temp_d = sDeviation(rft_force_grad);
        //Set_fallindD(temp_d,max_thres.RftF_grad,"leq");
        //temp_d = 0.0;
        /*temp_d = rft_force_grad.minCoeff();
        Set_fallindD(temp_d,min_thres.RftF_grad,"leq");
        temp_d = 0.0;*/

        /*rob_unfiltData.ufilt_lft_Force.clear();
        rob_unfiltData.ufilt_rft_Force.clear();*/
        // }

        //if(rob_unfiltData.ufilt_lft_conArea.size()==monitor_bwidth)
        //{
        filter_dataV(rob_unfiltData.ufilt_rft_conArea,h_frate_ac,h_frate_ac,rob_filtData.filt_rft_conArea);
        /*std::cout<<"Unfiltered contact area (Right Foot): "<<std::endl;
        for(unsigned int k=0;k<50;k++)
        {
            std::cout<<rob_unfiltData.ufilt_rft_conArea[k]<<" ";
        }
        std::cout<<std::endl;*/
        //std::cout<<"Filtered contact area (Right foot): "<<std::endl;
        //std::cout<<rob_filtData.filt_rft_conArea.transpose()<<std::endl;
        /*std::cout<<"filtered contact area: "<<std::endl;
        for(unsigned int k=0;k<50;k++)
        {
        std::cout<<rob_filtData.filt_rft_conArea[k]<<" ";
        }
         std::cout<<std::endl;*/
        //temp_d = rob_filtData.filt_rft_conArea.minCoeff();
        temp_d2 = sDeviation(rob_filtData.filt_rft_conArea.tail(con_dat_size));
        //Set_fallindD(temp_d,max_thres.Rft_area_lmt,"leq");
        meanA = rob_filtData.filt_rft_conArea.tail(con_dat_size).sum()/con_dat_size;//rob_filtData.filt_rft_conArea.size();
        std::cout<<"Mean area: "<<meanA<<std::endl;
        Get_footFallindD(temp_d,min_thres.RftF_grad,max_thres.RftF_grad,temp_d2,
                         max_thres.Rft_area_lmt,meanA);
        temp_d = 0.0;

        /*------------------------------------------------ Capture Point -----------------------------------*/
        std::cout<<"/********** Capture Point **********/"<<std::endl;
        capture_point();

        double trigger = 0.0;
        //for (unsigned int i=0; i<2; i++)
        //{
        bool out_polyg = robot1->supPolyg_filter(rob_SupPolygon,robCOM);
        /*if (out_polyg==1)
            trigger = 1;
        else
            trigger = 0;*/
        //trigger = trigger + normalize_data(Capture_point[i],Lf_conPos_Uthres[i],Rf_conPos_Lthres[i]);
        //trigger = trigger + normalize_data(Capture_point[i],Rf_conPos_Uthres[i],Rf_conPos_Lthres[i]);
        //}
        std::cout<<"Rf_conPos_Lthres: "<<Rf_conPos_Lthres.transpose()<<std::endl;
        std::cout<<"Lf_conPos_Uthres: "<<Lf_conPos_Uthres.transpose()<<std::endl;
        std::cout<<"rob_supPolygon size: "<<rob_SupPolygon.rows()<<"x"<<rob_SupPolygon.cols()<<std::endl;
        rvizD.CoG[2] = rob_SupPolygon.col(2).minCoeff();
        rvizD.CapPoint[2] = rob_SupPolygon.col(2).minCoeff();
        rviz_pub.publish(rvizD);

        /*------------------------------------------------ Optical Flow Data Filtering -------------------------------------*/
        std::cout<<"/********** Optical Flow **********/"<<std::endl;
        filter_dataV(rob_unfiltData.ufilt_opt_flow,h_frate_of,m_frate_of,rob_filtData.filt_opt_flow);

        //std::cout<<"Left force gradient: "<<std::endl;
        //std::cout<<lft_force_grad<<std::endl;
        temp_d = rob_filtData.filt_opt_flow.maxCoeff();

        Set_fallindD(temp_d,max_thres.OpF_vel,"geq");

        VectorXd opt_flow_grad;
        opt_flow_grad.resize(rob_filtData.filt_opt_flow.size());
        opt_flow_grad.setZero(rob_filtData.filt_opt_flow.size());

        opt_flow_grad = gradient(rob_filtData.filt_opt_flow);
        temp_d = sDeviation(opt_flow_grad);
        Set_fallindD(temp_d,max_thres.OpF_grad,"geq");
        std::cout<<"Standard deviation of optical flow gradient: "<<temp_d<<std::endl;

        VectorXd tempV1, tempV2, tempV;
        tempV1.resize(Max_fall_indicator.size());
        tempV2.resize(Max_fall_indicator.size());
        tempV1.setZero(Max_fall_indicator.size());
        tempV2.setZero(Max_fall_indicator.size());
        tempV.resize(Max_fall_indicator.size());
        tempV.setZero(Max_fall_indicator.size());

        fallData.MaxInd.clear();
        fallData.MinInd.clear();
        fallData.MaxInd.reserve(Max_fall_indicator.size());
        fallData.MinInd.reserve(Min_fall_indicator.size());
        if(threshold_set==1)
        {
            for(unsigned int j=0;j<Min_fall_indicator.size();j++)
            {
                tempV2(j) = Min_fall_indicator[j];
            }

            for(unsigned int j=0;j<Max_fall_indicator.size();j++)
            {
                tempV1(j) = Max_fall_indicator[j];
            }

            fallData.MaxInd.assign(Max_fall_indicator.begin(),Max_fall_indicator.end());
            fallData.MinInd.assign(Min_fall_indicator.begin(),Min_fall_indicator.end());
        }
        fallData.MaxInd.push_back(0);
        fallData.MinInd.push_back(0);
        tempV = tempV1 + tempV2;
        //std::cout<<"Indicator size: "<<tempV.size()<<std::endl;
        std::cout<<"/************* Max-Min Indicator **************/"<<std::endl;
        std::cout<<"tempV1: "<<tempV1.transpose()<<std::endl;
        std::cout<<"tempV2: "<<tempV2.transpose()<<std::endl;
        std::cout<<"tempV: "<<tempV.sum()<<std::endl;


        fallData.FallIndicator = normIndiv_ind(tempV1, tempV2);
        //fallData.FallIndicator = trigger;
        if((fallData.FallIndicator>=0.8)||(F_ind.size()>1))
            F_ind.push_back(fallData.FallIndicator);
        Max_fall_indicator.clear();
        Min_fall_indicator.clear();
    }
    std::cout<<"/-------------------------------------------- end (Filter_data) ----------------------------/"<<std::endl;
}

// Publishes the unfiltered data and monitors the normalized fall indicator value
void fall_detection_mod::Publish_data()
{
    std::cout<<"/*********************************************** Publish_data ***************************************/"<<std::endl;
    double secs;
    double ind_mean;
    secs = ros::Time::now().toSec();
    std::cout<<"Time in secs: "<<secs<<std::endl;
    fallData.Time = secs;
    if(fallData.MaxInd.size()==0)
    {
        fallData.MaxInd.assign(14,0);
    }
    if(fallData.MinInd.size()==0)
    {
        fallData.MinInd.assign(14,0);
    }
    if((fallData.MaxInd.size()==0)&&(fallData.MinInd.size()==0))
    {
        fallData.FallIndicator = 0;
    }
    pub1.publish(fallData);

    std::cout<<"Fall Indicator: "<<fallData.FallIndicator<<std::endl;
    unsigned int _Lfoot_Ocon = 0, _Rfoot_Ocon = 0;
    //int mon_size = 5;
    if(F_ind.size()>=Mcon)
    {
        VectorXd temp = VectorXd::Zero(F_ind.size());
        for(unsigned int i=0; i<F_ind.size(); i++)
        {
            temp(i) = F_ind[i];
        }
        ind_mean = temp.tail(Mcon).sum()/Mcon;
        F_ind.erase(F_ind.begin());
        std::cout<<"Stored values: "<<std::endl;
        std::cout<<temp.transpose()<<std::endl;
        /*if(con_wt > 0.0)
        {
            Foot_conMonitor(_Lfoot_Ocon,_Rfoot_Ocon);
        }
        else
        {*/
            _Lfoot_Ocon = 1;
            _Rfoot_Ocon = 1;
            ext_Rft_con=1;
            ext_Lft_con=1;
        //}
    }
    std::cout<<"ind mean: "<<ind_mean<<std::endl;

    MatrixXd J, J_temp;
    Eigen::HouseholderQR<MatrixXd> qr(J.rows(),J.cols());
    qr.compute(J_temp);
    MatrixXd R = qr.matrixQR().template  triangularView<Upper>();

    if((fallData.FallIndicator >=0.85)&&(ind_mean>=0.85)&&(_Lfoot_Ocon==1)&&(_Rfoot_Ocon==1)
            &&(threshold_set==1))//&&(Rft_force_mon==1)&&(Lft_force_mon==1)) //For scenario 2 set it to >10, For scenario 1 & 3 set it to >=9 or >10, For scenario 4 >12
    {
        ind_mean = 0.0;
        std_srvs::Empty srv;
        if(fall_predict == 0)
        {
            pause_Sim.call(srv);
            fall_predict = 1;
            std::cout<<"Simulation paused (fall prediction) !!!"<<std::endl;
            std::cout<<"Disturbance direction: "<<dist_dir<<std::endl;
            //std::cout<<"Extreme contact instances: "<<ext_ft_con<<std::endl;
            Pforce_mag.push_back(Pf_mag);
            Rob_Orient(0) = Q_sense(3);
            Rob_Orient(1) = Q_sense(4);
            fpred_time = secs;
        }
    }
    if(((std::abs(Q_sense(3))>=1.5)||((std::abs(Q_sense(4)))>=1.5))&&(fall_detect == 0)&&(fall_predict == 1))
    {
        std_srvs::Empty srv;
        pause_Sim.call(srv);
        fall_detect = 1;
        std::cout<<"Simulation paused (fall detection) !!!"<<std::endl;
        fdetect_time = secs;
        std::cout<<"Fall prediction time: "<<fpred_time<<std::endl;
        std::cout<<"Fall detection time: "<<fdetect_time<<std::endl;
        double impulse = 0.0;
        std::cout<<"Impulse force size: "<<Pforce_mag.size()<<std::endl;
        std::cout<<"Force: ";
        for(unsigned int i=0;i<Pforce_mag.size();i++)
        {
            std::cout<<"Set Pushing force: "<<Pf_set[i]<<std::endl;
            for(unsigned int j=0;j<3;j++)
            {
                std::cout<<Pforce_mag[i](j)<<" ";
                impulse = impulse + Pforce_mag[i](j)*dt;
            }
            std::cout<<"Total impulse applied: "<<impulse<<std::endl;
            impulse = 0.0;
        }
        print_falldata("/home/rajesh/catkin_ws/devel/lib/fall_detection/Fall_PredDet_Contr_IMU.txt");
        std::cout<<"Enters the fall detection module"<<std::endl;
    }

    //print_MatVec("Pushing_Force_Mag.txt",Pforce_mag);
    //print_Vec3("/home/rajesh/catkin_ws/devel/lib/fall_detection/Contact_Position.txt",con_statePos);
    std::cout<<"/-------------------------------------------- end (Publish_data) ----------------------------/"<<std::endl;
}

// Exerts pushing force on the robot, given the position and force of the ram as input
bool fall_detection_mod::Push(fall_detection::PushStructCmd::Request &req, fall_detection::PushStructCmd::Response &resp)
{
    std_msgs::Float64 msg_J1cmd;
    std_msgs::Float64 msg_J2cmd;

    msg_J1cmd.data = req.xTorque;
    msg_J2cmd.data = req.zPos;
    pub2.publish(msg_J1cmd);
    pub3.publish(msg_J2cmd);
    Pforce = req.xTorque;
    fcount = fcount + 1;
    Zpos = req.zPos;

    return(true);
}


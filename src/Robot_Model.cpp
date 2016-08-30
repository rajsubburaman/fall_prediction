#include<Robot_Model.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include<math.h>
#include<Eigen/SVD>
#include <string>

# define PI 3.14159265358979323846

template<typename _Matrix_Type_>
_Matrix_Type_ pseudoInverse(const _Matrix_Type_ &a, double epsilon =
        std::numeric_limits<double>::epsilon())
{
    Eigen::JacobiSVD< _Matrix_Type_ > svd(a ,Eigen::ComputeThinU |
                                          Eigen::ComputeThinV);
    double tolerance = epsilon * std::max(a.cols(), a.rows())
            *svd.singularValues().array().abs()(0);
    return svd.matrixV() *  (svd.singularValues().array().abs() >
                             tolerance).select(svd.singularValues().array().inverse(),
                                               0).matrix().asDiagonal() * svd.matrixU().adjoint();
}

Robot_Model::Robot_Model(Model model0,const VectorXd &q0, const VectorXd &qd0)
{
    Robot1=model0;
    qdd_ref = VectorXd::Zero(q0.size());
    q_ref = q0;
    qd_ref = qd0;
    std::cout<<"My model dof:"<<Robot1.dof_count<<std::endl;
    UpdateKinematicsCustom(Robot1,&q_ref,&qd_ref,&qdd_ref);

}

Robot_Model::~Robot_Model()
{

}

void Robot_Model::BodySpatialJacobian_Base(Model &model,const Math::VectorNd &Q, unsigned int body_id,
                                           Math::MatrixNd &G, bool update_kinematics)
{
    // update the Kinematics if necessary
    if (update_kinematics) {
        UpdateKinematicsCustom (model, &Q, NULL, NULL);
    }

    assert (G.rows() == 6 && G.cols() == model.qdot_size );

    unsigned int reference_body_id = body_id;
    RigidBodyDynamics::Math::SpatialTransform base_to_body;

    if (model.IsFixedBodyId(body_id)) {
        unsigned int fbody_id = body_id - model.fixed_body_discriminator;
        reference_body_id = model.mFixedBodies[fbody_id].mMovableParent;
        base_to_body = model.mFixedBodies[fbody_id].mParentTransform * model.X_base[reference_body_id];
    } else {
        base_to_body = model.X_base[reference_body_id];
    }

    unsigned int j = reference_body_id;

    while (j != 0) {
        unsigned int q_index = model.mJoints[j].q_index;

        if (model.mJoints[j].mDoFCount == 3) {
            G.block(0,q_index,6,3) = (model.X_base[j].inverse()).toMatrix() * model.multdof3_S[j];
        } else {
            G.block(0,q_index,6,1) = model.X_base[j].inverse().apply(model.S[j]);
        }

        j = model.lambda[j];
    }
}

void Robot_Model::GetTau(const VectorXd &q0, const VectorXd &qd0, const VectorXd &qdd0,
                         const std::vector<unsigned int>&_bodyID, VectorXd &tau0)
{
    VectorXd tempTau = VectorXd::Zero(Robot1.dof_count);
    //std::cout<<"Enters the model:"<<std::endl;
    Vector3d relPos(0.0,0.0,0.0);
    //unsigned int bodyID = Robot1.GetBodyId("base_link");
    //std::cout<<"BodyID:"<<" "<<bodyID<<std::endl;
    MatrixXd G = MatrixXd::Zero(6,Robot1.dof_count);
    MatrixXd Gf = MatrixXd::Zero(_bodyID.size()*6,Robot1.dof_count);
    InverseDynamics(Robot1,q0,qd0,qdd0,tempTau,NULL);
    //std::cout<<"Enters the model:"<<" "<<tempTau.size()<<std::endl;
    for(unsigned int ii=0;ii<_bodyID.size();ii++)
    {
        //std::cout<<"Projection point: "<<ii<<std::endl;
        //std::cout<<Robot1.GetBodyName(_bodyID[ii])<<std::endl;
        //std::cout<<(CalcBodyToBaseCoordinates(Robot1,q0,_bodyID[ii],relPos,true)).transpose()<<std::endl;
        G.setZero(6,Robot1.dof_count);
        CalcBodySpatialJacobian(Robot1,q0,_bodyID[ii],G,true);
        //BodySpatialJacobian_Base(Robot1,q0,_bodyID[ii],G,true);
        Gf.block(ii*6,0,6,Robot1.dof_count)=G;
    }
    std::cout<<"Gf size:"<<" "<<Gf.rows()<<"x"<<Gf.cols()<<std::endl;
    MatrixXd Iden = MatrixXd::Identity(Robot1.dof_count,Robot1.dof_count);
    MatrixXd Nc = MatrixXd::Zero(Robot1.dof_count,Robot1.dof_count);
    MatrixXd pinvGf = MatrixXd::Zero(Gf.cols(),Gf.rows());
    pinvGf = pseudoInverse(Gf);
    Nc = Iden-(pinvGf*Gf);
    MatrixXd temp = Nc.block(6,6,Robot1.dof_count-6,Robot1.dof_count-6);
    MatrixXd temp1 = Nc.block(6,0,Robot1.dof_count-6,Robot1.dof_count);
    MatrixXd temp2 = MatrixXd::Zero(temp.cols(),temp.rows());
    temp2 = pseudoInverse(temp);
    MatrixXd projector = temp2*temp1;
    //MatrixXd projector = pseudoInverse(Nc.block(6,6,2,2))*Nc.block(6,0,2,8);
    tau0 = projector*tempTau;
    //std::cout<<"tau0 size:"<<" "<<tau0.rows()<<"x"<<tau0.cols()<<std::endl;
    //std::cout<<"tau0 values:"<<" "<<tau0.transpose()<<std::endl;
}

void Robot_Model::Get_COG(const VectorXd &q0, const VectorXd &qd0, double &_tot_mass, Vector3d &_CoM)
{
    /* UpdateKinematicsCustom(Robot1,&q0,&qd0,NULL);
 unsigned int nBody = Robot1.mBodies.size();
 unsigned int floatingDOF = 6;
 Vector3d temp_CoG(0.0,0.0,0.0);
 VectorXd link_mass = VectorXd::Zero(nBody-6);
 MatrixXd link_mCoG = MatrixXd::Zero(nBody-6,3);
 MatrixXd link_CoG = MatrixXd::Zero(nBody-6,3);

 for(unsigned int i=0;i<link_mass.size();i++)
 {
     link_mass(i) = Robot1.mBodies[i+floatingDOF].mMass;
     temp_CoG = ((Robot1.mBodies[i+floatingDOF]).mCenterOfMass);
     std::cout<<"Link name: "<<Robot1.GetBodyName(i+floatingDOF)<<std::endl;
     std::cout<<"link_mass: "<<link_mass(i)<<std::endl;

     link_CoG.row(i) = CalcBodyToBaseCoordinates(Robot1,q0,(i+floatingDOF),temp_CoG,false);
     std::cout<<"link_CoG:"<<" "<<link_CoG.row(i)<<std::endl;
     std::cout<<"---------------------------------------------------------------------------------"<<std::endl;
     link_mCoG.row(i) = link_mass(i)*link_CoG.row(i);
 }
 _tot_mass = link_mass.sum();
 for(unsigned int j=0;j<_CoM.size();j++)
 {
 _CoM(j) = link_mCoG.col(j).sum()/_tot_mass;
 }*/
    //std::cout<<"link_CoG:"<<" "<<link_CoG<<std::endl;
    //std::cout<<"base_link CoG:"<<" "<<Robot1.mBodies[6].mCenterOfMass.transpose()<<std::endl;
    //std::cout<<"link_mCoG:"<<" "<<link_mCoG<<std::endl;

    double mass;
    Math::Vector3d CoM(0.0,0.0,0.0);
    RigidBodyDynamics::Utils::CalcCenterOfMass(Robot1,q0,qd0,mass,CoM,NULL,NULL,true);

    _CoM = CoM;
    _tot_mass = mass;
}

void Robot_Model::Quat_Eul(const Vector4d &Quat, Vector3d &Eul)
{
    double x = Quat[0];
    double y = Quat[1];
    double z = Quat[2];
    double w = Quat[3];

    Eul[2] = atan2(2.0 * (y * z + w * x), w * w - x * x - y * y + z * z);
    Eul[1] = asin(-2.0 * (x * z - w * y));
    Eul[0] = atan2(2.0 * (x * y + w * z), w * w + x * x - y * y - z * z);

    Eul[0] = (Eul[0] * (180 / M_PI));
    Eul[1] = (Eul[1] * (180 / M_PI))*-1;
    Eul[2] = Eul[2] * (180 / M_PI);
}

void Robot_Model::Get_COG_Velocity(const VectorXd &q0, const VectorXd &qd0, const std::vector<Vector3d> &linkVel,
                                   Vector3d &_cogVel)
{
    unsigned int nBody = Robot1.mBodies.size();
    _cogVel.setZero(3);
    Vector3d gazVel(0.0,0.0,0.0);
    Math::Vector3d tempVel(0.0,0.0,0.0);
    Math::Vector3d tempCoG_Vel(0.0,0.0,0.0);
    Vector3d tempVel1(0.0,0.0,0.0);
    double mass = 0.0;
    double tot_mass = 0.0;
    Vector3d relPos(0.0,0.0,0.0);
    RigidBodyDynamics::Utils::CalcCenterOfMass(Robot1,q0,qd0,tot_mass,tempVel,&tempCoG_Vel,NULL,true);
    tot_mass = 0.0;
    for(unsigned int i=0;i<nBody-6;i++)
    {
        //std::cout<<"Body name: "<<Robot1.GetBodyName(i+6)<<std::endl;
        //std::cout<<"Position: "<<(CalcBodyToBaseCoordinates(Robot1,zerovec,i,relPos,true)).transpose()<<std::endl;
        mass = Robot1.mBodies[i+6].mMass;
        tempVel.setZero(3);
        tempVel = CalcPointVelocity(Robot1,q0,qd0,i+6,relPos,true);
        //std::cout<<"Link velocity: "<<tempVel.transpose()<<std::endl;
        // tempVel1 = linkVel[i];
        _cogVel = _cogVel + (mass*tempVel);
        //gazVel = gazVel + (mass*tempVel1);
        tot_mass = mass + tot_mass;
        //std::cout<<"Link velocity: "<<tempVel.transpose()<<std::endl;
        //std::cout<<"Link velocity (gazebo): "<<tempVel1.transpose()<<std::endl;
    }
    _cogVel = _cogVel/tot_mass;
    gazVel = gazVel/tot_mass;

    std::cout<<"Cog velocity: "<<_cogVel.transpose()<<std::endl;
    std::cout<<"Cog velocity (summation): "<<_cogVel.transpose()<<std::endl;
    // std::cout<<"Cog velocity (gazebo): "<<gazVel.transpose()<<std::endl;
    std::cout<<"total mass: "<<tot_mass<<std::endl;
    _cogVel = tempCoG_Vel;
}


void Robot_Model::Get_ZMP(const Vector3d &rob_COM, const Vector3d &acc_COM, Vector3d &rob_ZMP)
{
    rob_ZMP.setZero(3);
    double g = -Robot1.gravity[2];
    //std::cout<<"Gravity: "<<g<<std::endl;
    rob_ZMP[0] = rob_COM[0]-((rob_COM[2]*acc_COM[0])/(g+acc_COM[2]));
    rob_ZMP[1] = rob_COM[1]-((rob_COM[2]*acc_COM[1])/(g+acc_COM[2]));
}

void Robot_Model::Get_footPrSen(const VectorXd &q0, std::vector<MatrixXd> &lft_senBlks,
                                std::vector<MatrixXd> &rft_senBlks)
{
    std::vector<unsigned int> lfoot_ID;
    lfoot_ID.push_back(Robot1.GetBodyId("l_foot_lower_left_link"));
    lfoot_ID.push_back(Robot1.GetBodyId("l_foot_lower_right_link"));
    lfoot_ID.push_back(Robot1.GetBodyId("l_foot_upper_left_link"));
    lfoot_ID.push_back(Robot1.GetBodyId("l_foot_upper_right_link"));

    std::vector<unsigned int> rfoot_ID;
    rfoot_ID.push_back(Robot1.GetBodyId("r_foot_lower_left_link"));
    rfoot_ID.push_back(Robot1.GetBodyId("r_foot_lower_right_link"));
    rfoot_ID.push_back(Robot1.GetBodyId("r_foot_upper_left_link"));
    rfoot_ID.push_back(Robot1.GetBodyId("r_foot_upper_right_link"));

    MatrixXd lft_points = MatrixXd::Zero(4,3);
    Vector3d tempPos(0.0,0.0,0.0);
    double ymax, ymin, xmax, xmin, dx, dy;
    for(unsigned int i=0;i<lfoot_ID.size();i++)
    {
        lft_points.row(i) = CalcBodyToBaseCoordinates(Robot1,q0,lfoot_ID[i],tempPos,true);
    }
    ymax = lft_points.col(1).maxCoeff(); ymin = lft_points.col(1).minCoeff();
    xmax = lft_points.col(0).maxCoeff(); xmin = lft_points.col(0).minCoeff();
    dx = (xmax - xmin)/16;
    dy = (ymax - ymin)/8;

    MatrixXd tempMat = MatrixXd::Zero(4,3);
    Vector3d startPt(0.0,0.0,0.0);
    Vector3d tempPt(0.0,0.0,0.0);
    Vector3d tempDX(dx,0.0,0.0);
    Vector3d tempDY(0.0,dy,0.0);
    startPt = lft_points.row(1);
    for(unsigned int i=0; i<16; i++)
    {
        // std::cout<<"Sensor blocks row: "<<i<<std::endl;
        if(i>0)
        {
            startPt = startPt + tempDX;
        }
        for(unsigned int j=0; j<8; j++)
        {
            if(j>0)
            {
                startPt = startPt + (tempDY);
            }
            tempMat.row(0) = startPt;
            tempMat.row(1) = startPt + tempDX;
            tempPt = tempMat.row(1);
            tempMat.row(2) = tempPt + tempDY;
            tempMat.row(3) = startPt + tempDY;

            lft_senBlks.push_back(tempMat);
            if(j==7)
            {
                startPt = startPt - tempDY*7;
            }
        }

    }

    MatrixXd rft_points = MatrixXd::Zero(4,3);
    for(unsigned int i=0;i<rfoot_ID.size();i++)
    {
        rft_points.row(i) = CalcBodyToBaseCoordinates(Robot1,q0,rfoot_ID[i],tempPos,true);
    }
    ymax = rft_points.col(1).maxCoeff(); ymin = rft_points.col(1).minCoeff();
    xmax = rft_points.col(0).maxCoeff(); xmin = rft_points.col(0).minCoeff();
    dx = (xmax - xmin)/16;
    dy = (ymax - ymin)/8;

    startPt = rft_points.row(1);
    for(unsigned int i=0; i<16; i++)
    {
        // std::cout<<"Sensor blocks row: "<<i<<std::endl;
        if(i>0)
        {
            startPt = startPt + tempDX;
        }
        for(unsigned int j=0; j<8; j++)
        {
            if(j>0)
            {
                startPt = startPt + tempDY;
            }
            tempMat.row(0) = startPt;
            tempMat.row(1) = startPt + tempDX;
            tempPt = tempMat.row(1);
            tempMat.row(2) = tempPt + tempDY;
            tempMat.row(3) = startPt + tempDY;

            rft_senBlks.push_back(tempMat);
            if(j==7)
            {
                startPt = startPt - tempDY*7;
            }
        }
    }
}

double Robot_Model::polyArea(MatrixXd &Sup_polygon)
{
    VectorXd x = VectorXd::Zero(Sup_polygon.rows());
    VectorXd y = VectorXd::Zero(Sup_polygon.rows());

    x = Sup_polygon.col(0);
    y = Sup_polygon.col(1);

    double area1 = 0.0, area2 = 0.0, area;
    double n = Sup_polygon.rows();
    for(unsigned int i=0; i<n; i++)
    {
        if(i<n-1)
            area1 = area1 + x(i)*y(i+1);
        else
            area1 = area1 + x(i)*y(i-(Sup_polygon.rows()-1));
    }
    //std::cout<<"Area 1: "<<area1<<std::endl;

    for(unsigned int i=0; i<n; i++)
    {
        if(i<n-1)
            area2 = area2 + x(i+1)*y(i);
        else
            area2 = area2 + x(i-(Sup_polygon.rows()-1))*y(i);
    }
    //std::cout<<"Area 1: "<<area2<<std::endl;
    area = 0.5*(std::abs(area1 - area2));
    return(area);
}

void Robot_Model::Planar_angleWN(const Vector3d &v1, const Vector3d &v2, const unsigned int &plane, double &Angle)
{
    Vector3d V1,V2;
    V1 = v1; V2 = v2;
    if(!(plane==0))
    {
        V1(plane)=0;
        V2(plane)=0;
    }

    Angle = atan2((V1.cross(V2)).norm(),V1.dot(V2));
    Angle = (180/PI)*Angle;
}

void Robot_Model::Plane_dist(const MatrixXd &_p1, const MatrixXd &_p2, const Vector3d &pt, double &pdist, Vector3d &Proj_pt)
{
    //std::cout<<"Point 1: "<<_p1<<std::endl;
    //std::cout<<"Point 2: "<<_p2<<std::endl;
    Vector3d p1(0.0,0.0,0.0),p2(0.0,0.0,0.0);
    Vector3d p3(0.0,0.0,0.0);
    p1 = _p1.row(0); p2 = _p2.row(0);
    p3 = (p1+p2)/2;
    p3(2) = 1.0;
    Vector3d nvec(0.0,0.0,0.0);
    Vector3d p2p1,p3p1;
    p2p1 = p1-p2;
    p3p1 = p1-p3;
    nvec = p2p1.cross(p3p1);
    nvec = nvec/nvec.norm();
    double pl_cnst = nvec.dot(p1);
    pdist = (nvec.dot(pt))-pl_cnst;
    Proj_pt = pt-(pdist*nvec);
    // std::cout<<"Exits Plane_dist function!"<<std::endl;
}

void Robot_Model::ht_filter(const VectorXi &_sInd, const MatrixXd &_projPts, const VectorXd &_planePt,
                            const VectorXd &_distPt, VectorXi &_filtPts)
{
    double ht;
    unsigned int cInd;
    ht = _distPt.maxCoeff(&cInd);
    Vector2d base(0.0,0.0);
    Vector2d b(0.0,0.0);
    //std::cout<<"Max ind: "<<cInd<<std::endl;
    std::cout<<_projPts.row(cInd)<<std::endl;
    //std::cout<<"Max height: "<<std::endl;
    std::cout<<ht<<std::endl;
    std::cout<<_planePt.head(3).transpose()<<std::endl;
    VectorXd temp = _projPts.row(cInd).transpose()-_planePt.head(3);

    base(0) = (_projPts.row(cInd).transpose()-_planePt.head(3)).norm();
    base(1) = (_projPts.row(cInd).transpose()-_planePt.tail(3)).norm();
    b=base;

    _filtPts = VectorXi::Ones(_sInd.size());
    for(unsigned int ii=0;ii<_sInd.size();ii++)
    {
        if(_sInd(ii)!=cInd)
        {
            b(0) = (_projPts.row(_sInd(ii)).transpose()-_planePt.head(3)).norm();
            b(1) = (_projPts.row(_sInd(ii)).transpose()-_planePt.tail(3)).norm();
            if(b(0)<=base(0))
            {
                double p_ht = (ht*b(0))/base(0);
                //std::cout<<"height (b0): "<<p_ht<<std::endl;
                //std::cout<<"distPt: "<<_distPt(_sInd(ii))<<std::endl;
                if(_distPt(_sInd(ii))<=p_ht)
                {
                    _filtPts(ii)=0;
                }
            }
            else if(b(1)<=base(1))
            {
                double p_ht = (ht*b(1))/base(1);
                //std::cout<<"height (b1): "<<p_ht<<std::endl;
                //std::cout<<"distPt: "<<_distPt(_sInd(ii))<<std::endl;
                if(_distPt(_sInd(ii))<=p_ht)
                {
                    _filtPts(ii)=0;
                }
            }
        }
    }
    std::cout<<"ht_filter exits !"<<std::endl;
}

std::vector<unsigned int> Robot_Model::Extract_indices(const VectorXd &Ang_vec, const double &cutoff, const char *RelOp)
{
    Matrix<bool,Dynamic,1> result;
    std::ptrdiff_t k=0;
    //std::cout<<"Extract_indices input vector size:"<<" "<<Ang_vec.size()<<std::endl;
    if(RelOp=="geq")
    {
        result = ((Ang_vec.array())>=cutoff);
    }
    else if(RelOp=="leq")
    {
        result = ((Ang_vec.array())<=cutoff);
    }
    else
    {
        result = ((Ang_vec.array())==cutoff);
    }

    double res2=1;
    std::vector<unsigned int>indices;
    while(res2==1)
    {
        res2 = (result.array()).maxCoeff(&k);
        result(k)=0;
        if(res2==1)
        {
            indices.push_back(k);
        }

    }
    /*std::cout<<"indices vector:"<<" "<<indices.transpose()<<std::endl;
    unsigned int indSize = indices.size();
    //std::cout<<"indSize:"<<" "<<indSize<<std::endl;
    //std::cout<<"indices 0 check:"<<" "<<indices(0)<<std::endl;
    if((indices(0)==0)&&((indices(indSize-1))!=indSize-1)){
        //std::cout<<"Enters 0 conandrum loop!!!"<<std::endl;
        res2 = ((indices.tail(indSize-1)).array()).minCoeff(&k);
        k=k+1;
    }
    else if((indices(indSize-1))!=indSize-1){
        res2 = (indices.array()).minCoeff(&k);
    }
    else{
        //std::cout<<"Enters 1 conandrum loop!!!"<<std::endl;
        k = indices.size();
    }
    //std::cout<<"indices: "<<" "<<indices.transpose()<<std::endl;
    //std::cout<<"k value from extract indices func: "<<" "<<k<<std::endl;*/

    return(indices);
}

std::vector<unsigned int> Robot_Model::Extract_indices2(const VectorXi &Ind_vec, const int &cutoff, const char *RelOp)
{
    Matrix<bool,Dynamic,1> result;
    std::ptrdiff_t k=0;
    //std::cout<<"Extract_indices input vector size:"<<" "<<Ind_vec.size()<<std::endl;
    if(RelOp=="geq")
    {
        result = ((Ind_vec.array())>=cutoff);
    }
    else if(RelOp=="leq")
    {
        result = ((Ind_vec.array())<=cutoff);
    }
    else
    {
        //std::cout<<"Checks for equality !"<<std::endl;
        result = ((Ind_vec.array())==cutoff);
        //std::cout<<"Result vector: "<<result.transpose()<<std::endl;
    }

    double res2=1;

    std::vector<unsigned int> indices;
    while(res2==1)
    {
        res2 = (result.array()).maxCoeff(&k);
        result(k)=0;
        if(res2==1){
            indices.push_back(k);
        }

    }
    /* //std::cout<<"indices vector:"<<" "<<indices.transpose()<<std::endl;
    unsigned int indSize = indices.size();
    //std::cout<<"indSize:"<<" "<<indSize<<std::endl;
    //std::cout<<"indices 0 check:"<<" "<<indices(0)<<std::endl;
    if((indices(0)==0)&&((indices(indSize-1))!=indSize-1)){
        //std::cout<<"Enters 0 conandrum loop!!!"<<std::endl;
        res2 = ((indices.tail(indSize-1)).array()).minCoeff(&k);
        k=k+1;
    }
    else if((indices(indSize-1))!=indSize-1){
        res2 = (indices.array()).minCoeff(&k);
    }
    else{
        //std::cout<<"Enters 1 conandrum loop!!!"<<std::endl;
        k = indices.size();
    }
    //std::cout<<"indices: "<<" "<<indices.transpose()<<std::endl;
    std::cout<<"k value from extract indices func: "<<" "<<k<<std::endl;*/

    return(indices);
}

/*bool Robot_Model::pts_filter(const MatrixXd &Eff_pos, const MatrixXd &vert)
{
    unsigned int row = Eff_pos.rows(); unsigned int colm = Eff_pos.cols();
    double xmax, ymax, xmin, ymin;
    xmax = vert.col(0).maxCoeff(); xmin = vert.col(0).minCoeff();
    ymax = vert.col(1).maxCoeff(); ymin = vert.col(1).minCoeff();

    //std::cout<<"Effective position data:"<<" "<<Eff_pos<<std::endl;
    MatrixXd temp1 = MatrixXd::Ones(row,colm);
    temp1 = temp1*(-1000);

    VectorXi Lf_y1 = Extract_indices(Eff_pos.col(1),ymax,"leq");
    //std::cout<<"Eff_pos col values for ymin:"<<" "<<Eff_pos.col(1).transpose()<<std::endl;
    //std::cout<<"ymax:"<<" "<<ymax<<std::endl;
    //std::cout<<"Lf_y1 indices:"<<" "<<Lf_y1.size()<<std::endl;
    for(unsigned int i=0;i<Lf_y1.size();i++)
    {
        temp1.row(Lf_y1(i))=Eff_pos.row(Lf_y1(i));
    }
    //std::cout<<"temp1 check for ymax:"<<" "<<temp1.row(Lf_y1(0)).transpose()<<std::endl;
    VectorXi Lf_y2 = Extract_indices(temp1.col(1),ymin,"geq");
    //std::cout<<"temp1.col values for ymin:"<<" "<<temp1.col(1).transpose()<<std::endl;
    //std::cout<<"ymin:"<<" "<<ymin<<std::endl;
    //std::cout<<"Lf_y2 indices:"<<" "<<Lf_y2.size()<<std::endl;
    temp1 = MatrixXd::Ones(row,colm);
    temp1 = temp1*1000;
    for(unsigned int i=0;i<Lf_y2.size();i++){
        temp1.row(Lf_y2(i))=Eff_pos.row(Lf_y2(i));
    }
    //std::cout<<"temp1 check for ymin:"<<" "<<temp1.row(Lf_y2(0)).transpose()<<std::endl;
    VectorXi Lf_x1 = Extract_indices(temp1.col(0),xmax,"leq");
    //std::cout<<"temp vector for xmax check:"<<" "<<temp1.col(0).transpose()<<std::endl;
    //std::cout<<"xmax:"<<" "<<xmax<<std::endl;
    //std::cout<<"Lf_x1 indices:"<<" "<<Lf_x1.size()<<std::endl;
    temp1 = MatrixXd::Ones(row,colm);
    temp1 = temp1*(-1000);
    for(unsigned int i=0;i<Lf_x1.size();i++){
        temp1.row(Lf_x1(i))=Eff_pos.row(Lf_x1(i));
    }
    //std::cout<<"temp1 check for xmax:"<<" "<<temp1.row(Lf_x1(0)).transpose()<<std::endl;
    VectorXi Lf_x2 = Extract_indices(temp1.col(0),xmin,"geq");
    //std::cout<<"temp vector for xmin check:"<<" "<<temp1.col(0).transpose()<<std::endl;
    //std::cout<<"xmin:"<<" "<<xmin<<std::endl;
    //std::cout<<"Lf_x2 indices:"<<" "<<Lf_x2.size()<<std::endl;
    //std::cout<<"temp1 check for xmin:"<<" "<<temp1.row(Lf_x2(0)).transpose()<<std::endl;

    //std::vector<Vector3d> temp3;
    MatrixXd temp2;Vector3d Point(0.0,0.0,0.0); double distance;

    temp2.resize(Lf_x2.size(),3);
    for(unsigned int j=0; j<Lf_x2.size(); j++)
    {
        temp2.row(j) = Eff_pos.row(Lf_x2(j));
    }

    std::vector<Vector3d> temp3;
    Vector3d A = vert.row(0); Vector3d B = vert.row(1); Vector3d C = vert.row(2);

    Vector3d Pdist(0.0,0.0,0.0); Vector3d P(0.0,0.0,0.0);
    MatrixXd Eff_pts; Vector3d tempA1; Vector3d tempA2; Vector3d tempA3;
    double tempAng1; double tempAng2; double tempAng3;
    int kk; unsigned int tempPl = 0; unsigned int count2 = 0;
    row = temp2.rows(); colm = temp2.cols();
    for(unsigned int k=0;k<row;k++)
    {   //std::cout<<"k row angle check:"<<k<<std::endl;
        P = temp2.row(k);
        Pdist(0)= (P-A).norm(); Pdist(1)=(P-B).norm(); Pdist(2)= (P-C).norm();

        Pdist.minCoeff(&kk);
        //std::cout<<"kk index:"<<" "<<kk<<std::endl;
        if(kk==0)
        {
            tempA1 = B-A; tempA2 = C-A; tempA3 = P-A;
            Planar_angleWN(tempA1,tempA2,tempPl,tempAng1);
            Planar_angleWN(tempA1,tempA3,tempPl,tempAng2);
            Planar_angleWN(tempA2,tempA3,tempPl,tempAng3);

            //std::cout<<"Angles:(kk=0)"<<" "<<tempAng1<<" "<<tempAng2<<" "<<tempAng3<<std::endl;
            if((tempAng2<=tempAng1)&&(tempAng3<=tempAng1))
            {
                temp3.push_back(P);
            }
        }
        else if(kk==1)
        {
            tempA1 = A-B; tempA2 = C-B; tempA3 = P-B;
            Planar_angleWN(tempA1,tempA2,tempPl,tempAng1);
            Planar_angleWN(tempA1,tempA3,tempPl,tempAng2);
            Planar_angleWN(tempA2,tempA3,tempPl,tempAng3);

            //std::cout<<"Angles:(kk=1)"<<" "<<tempAng1<<" "<<tempAng2<<" "<<tempAng3<<std::endl;
            if((tempAng2<=tempAng1)&&(tempAng3<=tempAng1))
            {
                temp3.push_back(P);
            }

        }
        else
        {
            tempA1 = A-C; tempA2 = B-C; tempA3 = P-C;
            Planar_angleWN(tempA1,tempA2,tempPl,tempAng1);
            Planar_angleWN(tempA1,tempA3,tempPl,tempAng2);
            Planar_angleWN(tempA2,tempA3,tempPl,tempAng3);
            //std::cout<<"Angles:(kk=2)"<<" "<<tempAng1<<" "<<tempAng2<<" "<<tempAng3<<std::endl;
            if((tempAng2<=tempAng1)&&(tempAng3<=tempAng1))
            {
                temp3.push_back(P);
            }
        }
    }
    //std::cout<<"Effective points:"<<" "<<Eff_pts<<std::endl;
    //std::cout<<"Effective points:"<<" "<<temp3.size()<<std::endl;

    if(temp3.size()>0)
        return(1);
    else
        return(0);
}*/

bool Robot_Model::supPolyg_filter(const MatrixXd &rob_supPolyg, const Vector3d &query_pt)
{
    double pl_dist = 0.0;
    Vector3d proj_pt(0.0,0.0,0.0);
    std::cout<<"Support polygon: "<<std::endl;
    std::cout<<rob_supPolyg<<std::endl;
    for (unsigned int i=0;i<rob_supPolyg.rows()-1;i++)
    {
        Plane_dist(rob_supPolyg.row(i),rob_supPolyg.row(i+1),query_pt,pl_dist,proj_pt);
        std::cout<<"Plane distance: "<<pl_dist<<std::endl;
        if(pl_dist>0.0)
        {
            std::cout<<"Queried point is outside the support polygon: "<<pl_dist<<std::endl;
            break;
        }
    }
    if(pl_dist>0.0)
        return(1);
    else
        return(0);
}

void Robot_Model::LPR_Analyses(std::vector<Vector3d> &CPos,std::vector<MatrixXd> &lft_senBlks, std::vector<unsigned int> &act_SenBlks,
                               double &lft_area, MatrixXd &Sup_polygon)
{
    //std::cout<<"Contact size: "<<CPos.size()<<std::endl;
    MatrixXd tempMat = MatrixXd::Zero(CPos.size(),3);
    std::vector<Vector3d> MatX_neg;
    std::vector<Vector3d> MatX_pos;
    double xmax, xmin, ymax, ymin;
    for(unsigned int i=0; i<CPos.size(); i++)
    {
        tempMat.row(i) = CPos[i];
        if(tempMat(i,0)<0.0)
            MatX_neg.push_back(tempMat.row(i));
        else
            MatX_pos.push_back(tempMat.row(i));
    }

    if(CPos.size()>1)
    {
        Sup_polygon.resize(tempMat.rows(),tempMat.cols());
        xmax = tempMat.col(0).maxCoeff(); xmin = tempMat.col(0).minCoeff();
        ymax = tempMat.col(1).maxCoeff(); ymin = tempMat.col(1).minCoeff();

        double dy = 0.0;
        VectorXd dist_y = VectorXd::Zero(MatX_neg.size());
        for(unsigned int j=0; j<MatX_neg.size(); j++)
        {
            dist_y(j) = sqrt(pow((ymin-MatX_neg[j](1)),2.0));
        }
        unsigned int minID;
        for(unsigned int k=0; k<dist_y.size();k++)
        {
            dist_y.minCoeff(&minID);
            Sup_polygon.row(k) = MatX_neg[minID];
            dist_y(minID) = 1000;
        }

        dist_y.resize(MatX_pos.size());
        for(unsigned int j=0; j<MatX_pos.size(); j++)
        {
            dist_y(j) = sqrt(pow((ymax-MatX_pos[j](1)),2.0));
        }

        for(unsigned int k=0; k<dist_y.size();k++)
        {
            dist_y.minCoeff(&minID);
            Sup_polygon.row(k+MatX_neg.size()) = MatX_pos[minID];
            dist_y(minID) = 1000;
        }
    }
    else
    {
        Sup_polygon.resize(tempMat.rows(),tempMat.cols());
        Sup_polygon = tempMat;
    }

    lft_area = polyArea(Sup_polygon);
    /*if(lft_area==0.0)
        lft_area = 0.001;*/
    std::cout<<"Support Polygon (Left):"<<std::endl;
    std::cout<<Sup_polygon<<std::endl;
    //std::cout<<"Left foot support polygon area: "<<lft_area<<std::endl;
    /*MatrixXd tri_vert = MatrixXd::Zero(3,3);
    tri_vert.row(0) = Sup_polygon.row(0);

    bool addSensor = 0;
    std::vector<unsigned int> senBlk_ID;
    std::vector<unsigned int> non_senBlk_ID;
    std::vector<unsigned int> tempID;
    for(unsigned int i=0; i<Sup_polygon.rows()-2; i++)
    {
        tri_vert.row(1) = Sup_polygon.row(i+1);
        tri_vert.row(2) = Sup_polygon.row(i+2);

        if(i==0)
        {

            for(unsigned int j=0; j<lft_senBlks.size(); j++)
            {
                addSensor = pts_filter(lft_senBlks[j],tri_vert);
                if (addSensor==1)
                    senBlk_ID.push_back(j);
                else
                    tempID.push_back(j);
            }
            non_senBlk_ID.reserve(tempID.size());
            copy(tempID.begin(),tempID.end(),back_inserter(non_senBlk_ID));
            tempID.clear();
        }
        else
        {
            for(unsigned int j=0; j<non_senBlk_ID.size(); j++)
            {
                addSensor = pts_filter(lft_senBlks[non_senBlk_ID[j]],tri_vert);
                if (addSensor==1)
                    senBlk_ID.push_back(j);
                else
                    tempID.push_back(j);
            }
            non_senBlk_ID.clear();
            non_senBlk_ID.reserve(tempID.size());
            copy(tempID.begin(),tempID.end(),back_inserter(non_senBlk_ID));
            tempID.clear();
        }
    }
    std::cout<<"NO of selected sensor blocks: "<<senBlk_ID.size()<<std::endl;*/

}

void Robot_Model::RPR_Analyses(std::vector<Vector3d> &CPos,std::vector<MatrixXd> &rft_senBlks, std::vector<unsigned int> &act_SenBlks,
                               double &rft_area, MatrixXd &Sup_polygon)
{
    //std::cout<<"Contact size: "<<CPos.size()<<std::endl;
    MatrixXd tempMat = MatrixXd::Zero(CPos.size(),3);
    std::vector<Vector3d> MatX_neg;
    std::vector<Vector3d> MatX_pos;
    double xmax, xmin, ymax, ymin;
    for(unsigned int i=0; i<CPos.size(); i++)
    {
        tempMat.row(i) = CPos[i];
        if(tempMat(i,0)<0.0)
            MatX_neg.push_back(tempMat.row(i));
        else
            MatX_pos.push_back(tempMat.row(i));
    }
    if(CPos.size()>1)
    {
        Sup_polygon.resize(tempMat.rows(),tempMat.cols());
        xmax = tempMat.col(0).maxCoeff(); xmin = tempMat.col(0).minCoeff();
        ymax = tempMat.col(1).maxCoeff(); ymin = tempMat.col(1).minCoeff();

        double dy = 0.0;
        VectorXd dist_y = VectorXd::Zero(MatX_neg.size());
        for(unsigned int j=0; j<MatX_neg.size(); j++)
        {
            dist_y(j) = sqrt(pow((ymin-MatX_neg[j](1)),2.0));
        }
        unsigned int minID;
        for(unsigned int k=0; k<dist_y.size();k++)
        {
            dist_y.minCoeff(&minID);
            Sup_polygon.row(k) = MatX_neg[minID];
            dist_y(minID) = 1000;
        }

        dist_y.resize(MatX_pos.size());
        for(unsigned int j=0; j<MatX_pos.size(); j++)
        {
            dist_y(j) = sqrt(pow((ymax-MatX_pos[j](1)),2.0));
        }

        for(unsigned int k=0; k<dist_y.size();k++)
        {
            dist_y.minCoeff(&minID);
            Sup_polygon.row(k+MatX_neg.size()) = MatX_pos[minID];
            dist_y(minID) = 1000;
        }
    }
    else
    {
        Sup_polygon.resize(tempMat.rows(),tempMat.cols());
        Sup_polygon = tempMat;
    }
    std::cout<<"Support Polygon (Right):"<<std::endl;
    std::cout<<Sup_polygon<<std::endl;
    rft_area = polyArea(Sup_polygon);
    /*if(rft_area==0.0)
        rft_area = 0.001;*/
    /*std::cout<<"right foot support polygon:"<<std::endl;
    std::cout<<Sup_polygon<<std::endl;
    std::cout<<"Right foot support polygon area: "<<rft_area<<std::endl;*/

    /*MatrixXd tri_vert = MatrixXd::Zero(3,3);
    tri_vert.row(0) = Sup_polygon.row(0);

    bool addSensor = 0;
    std::vector<unsigned int> senBlk_ID;
    std::vector<unsigned int> non_senBlk_ID;
    std::vector<unsigned int> tempID;
    for(unsigned int i=0; i<Sup_polygon.rows()-2; i++)
    {
        tri_vert.row(1) = Sup_polygon.row(i+1);
        tri_vert.row(2) = Sup_polygon.row(i+2);

        if(i==0)
        {

            for(unsigned int j=0; j<rft_senBlks.size(); j++)
            {
                addSensor = pts_filter(rft_senBlks[j],tri_vert);
                if (addSensor==1)
                    senBlk_ID.push_back(j);
                else
                    tempID.push_back(j);
            }
            non_senBlk_ID.reserve(tempID.size());
            copy(tempID.begin(),tempID.end(),back_inserter(non_senBlk_ID));
            tempID.clear();
        }
        else
        {
            for(unsigned int j=0; j<non_senBlk_ID.size(); j++)
            {
                addSensor = pts_filter(rft_senBlks[non_senBlk_ID[j]],tri_vert);
                if (addSensor==1)
                    senBlk_ID.push_back(j);
                else
                    tempID.push_back(j);
            }
            non_senBlk_ID.clear();
            non_senBlk_ID.reserve(tempID.size());
            copy(tempID.begin(),tempID.end(),back_inserter(non_senBlk_ID));
            tempID.clear();
        }
    }
    std::cout<<"NO of selected sensor blocks: "<<senBlk_ID.size()<<std::endl;*/

}

void Robot_Model::Get_SupPolygon(const MatrixXd &lft_supPolyg, const MatrixXd &rft_supPolyg, MatrixXd &rob_supPolyg)
{
    unsigned int matInd;
    double xmax, xmin, ymax, ymin;
    double tol = 0.01;
    std::vector<VectorXd> tempMat_V;
    std::vector<VectorXd> supPolyg_V;
    MatrixXd tempMat;

    // Support polygon points for left leg
    xmax = lft_supPolyg.col(0).maxCoeff(&matInd);

    for(unsigned int i=0;i<lft_supPolyg.rows();i++)
    {
        if(std::abs(lft_supPolyg(i,0)-xmax)<=tol)
            tempMat_V.push_back(lft_supPolyg.row(i));

    }
    tempMat = MatrixXd::Zero(tempMat_V.size(),3);
    for(unsigned int j=0; j<tempMat_V.size(); j++)
    {
        tempMat.row(j) = tempMat_V[j];
    }
    ymax = tempMat.col(1).maxCoeff(&matInd);
    supPolyg_V.push_back(tempMat.row(matInd));

    ymin = tempMat.col(1).minCoeff(&matInd);
    if((tempMat.rows()>1)&&((ymax-ymin)>=tol))
        supPolyg_V.push_back(tempMat.row(matInd));

    //std::cout<<"left foot support polygon:"<<std::endl;
    //std::cout<<lft_supPolyg<<std::endl;

    // Support polygon points for right leg
    xmax = rft_supPolyg.col(0).maxCoeff(&matInd);

    tempMat_V.clear();

    for(unsigned int i=0; i<rft_supPolyg.rows(); i++)
    {
        if(std::abs(rft_supPolyg(i,0)-xmax)<=tol)
            tempMat_V.push_back(rft_supPolyg.row(i));
    }
    tempMat.resize(tempMat_V.size(),3);
    tempMat.setZero(tempMat_V.size(),3);

    for(unsigned int j=0; j<tempMat_V.size(); j++)
    {
        tempMat.row(j) = tempMat_V[j];
    }
    tempMat.col(1).minCoeff(&matInd);
    supPolyg_V.push_back(tempMat.row(matInd));


    xmin = rft_supPolyg.col(0).minCoeff(&matInd);
    if((tempMat.rows()>1)&&((xmax-xmin)>=tol))
    {
        tempMat_V.clear();

        for(unsigned int i=0; i<rft_supPolyg.rows(); i++)
        {
            if(std::abs(rft_supPolyg(i,0)-xmin)<=tol)
                tempMat_V.push_back(rft_supPolyg.row(i));
        }
        tempMat.resize(tempMat_V.size(),3);
        tempMat.setZero(tempMat_V.size(),3);

        for(unsigned int j=0; j<tempMat_V.size(); j++)
        {
            tempMat.row(j) = tempMat_V[j];
        }
        tempMat.col(1).minCoeff(&matInd);
        supPolyg_V.push_back(tempMat.row(matInd));
    }
    tempMat.col(1).maxCoeff(&matInd);
    supPolyg_V.push_back(tempMat.row(matInd));

    std::cout<<"right foot support polygon:"<<std::endl;
    std::cout<<rft_supPolyg<<std::endl;


    xmax = lft_supPolyg.col(0).maxCoeff(&matInd);
    xmin = lft_supPolyg.col(0).minCoeff(&matInd);
    if((tempMat.rows()>1)&&((xmax-xmin)>=tol))
    {
        tempMat_V.clear();

        for(unsigned int i=0; i<lft_supPolyg.rows(); i++)
        {
            if(std::abs(lft_supPolyg(i,0)-xmin)<=tol)
                tempMat_V.push_back(lft_supPolyg.row(i));
        }
        tempMat.resize(tempMat_V.size(),3);
        tempMat.setZero(tempMat_V.size(),3);

        for(unsigned int j=0; j<tempMat_V.size(); j++)
        {
            tempMat.row(j) = tempMat_V[j];
        }

        tempMat.col(1).maxCoeff(&matInd);
        supPolyg_V.push_back(tempMat.row(matInd));
    }

    rob_supPolyg = MatrixXd::Zero(supPolyg_V.size(),3);
    for(unsigned int i=0; i<supPolyg_V.size(); i++)
    {
        rob_supPolyg.row(i) = supPolyg_V[i];
    }
    std::cout<<"Robot support polygon:"<<std::endl;
    std::cout<<rob_supPolyg<<std::endl;

}

void Robot_Model::Proj_SupPolyg(const MatrixXd &rob_supPolyg, MatrixXd &proj_rob_supPolyg)
{

    proj_rob_supPolyg = MatrixXd::Zero(rob_supPolyg.rows(),3);
    proj_rob_supPolyg = rob_supPolyg;
    unsigned int minInd,instInd;
    double tol = 0.005;
    double z_base = rob_supPolyg.col(2).minCoeff(&minInd);
    double z_pts = 0.0;
    VectorXd zVec_base = VectorXd::Constant(rob_supPolyg.rows(),z_base);
    VectorXd zVec_diff = rob_supPolyg.col(2)-zVec_base;
    std::vector<unsigned int> high_pts = Extract_indices(zVec_diff,tol,"geq");

    for(unsigned int i=0;i<high_pts.size();i++)
    {
        double hyp = (rob_supPolyg.row(minInd)-rob_supPolyg.row(high_pts[i])).norm();
        proj_rob_supPolyg(high_pts[i],2) = (pow(hyp,2)-pow(zVec_diff(high_pts[i]),2));
    }

}

void Robot_Model::Get_SupPolygon2(const MatrixXd &lft_conPts, const MatrixXd &rft_conPts, MatrixXd &rob_supPolyg)
{
    std::cout<<"left contact size: "<<lft_conPts.rows()<<std::endl;
    std::cout<<"right contact size: "<<rft_conPts.rows()<<std::endl;
    MatrixXd tot_conPts = MatrixXd::Zero(lft_conPts.rows()+rft_conPts.rows(),3);
    if(lft_conPts.rows()>0)
        tot_conPts.topRows(lft_conPts.rows()) = lft_conPts;
    if(rft_conPts.rows()>0)
        tot_conPts.bottomRows(rft_conPts.rows()) = rft_conPts;
    std::cout<<"Initialization issue: "<<std::endl;
    double xmax,xmin,ymax,ymin;
    unsigned int xM_ind,xm_ind,yM_ind,ym_ind;
    double npts = tot_conPts.rows();

    if(tot_conPts.rows()>1)
    {
        xmax = tot_conPts.col(0).maxCoeff(&xM_ind);
        xmin = tot_conPts.col(0).minCoeff(&xm_ind);

        ymax = tot_conPts.col(1).maxCoeff(&yM_ind);
        ymin = tot_conPts.col(1).minCoeff(&ym_ind);

        VectorXi bInd(4);
        bInd << xM_ind,yM_ind,xm_ind,ym_ind;
        Vector3d P_orig = tot_conPts.row(xM_ind);
        Vector3d temp(0.0,0.0,0.0);
        std::vector<Vector3d> B_pts;
        std::vector<Vector3d> pts;
        std::vector<unsigned int> bInd_f,temp1;
        VectorXi temp2;

        std::cout<<bInd.transpose()<<std::endl;
        for(unsigned int i=0;i<bInd.size();i++)
        {
            temp1 = Extract_indices2(bInd.head(i+1),bInd(i),"");
            if(temp1.size()==1)
                bInd_f.push_back(bInd(i));
        }
        std::cout<<"Border pts index: "<<std::endl;
        std::cout<<bInd_f.size()<<std::endl;
        for(unsigned int j=0;j<bInd_f.size();j++)
        {
            B_pts.push_back(tot_conPts.row(bInd_f[j]));
        }
        B_pts.push_back(P_orig);

        MatrixXd NoPlanes = MatrixXd::Zero(bInd_f.size(),6);
        std::cout<<"NoPlanes size: "<<NoPlanes.rows()<<"x"<<NoPlanes.cols()<<std::endl;
        for(unsigned int k=0;k<bInd_f.size();k++)
        {
            MatrixXd tempMat = MatrixXd::Zero(1,3);
            tempMat.row(0) = B_pts[k];
            NoPlanes.block(k,0,1,3) = tempMat;
            tempMat.row(0) = B_pts[k+1];
            NoPlanes.block(k,3,1,3) = tempMat;
        }

        temp2 = VectorXi::Zero(bInd_f.size());
        for(unsigned int ii=0;ii<bInd_f.size();ii++)
        {
            temp2(ii) = bInd_f[ii];
        }
        std::cout<<"Border pts index: "<<std::endl;
        std::cout<<temp2.transpose()<<std::endl;
        for(unsigned int l=0;l<npts;l++)
        {
            temp1 = Extract_indices2(temp2,l," ");
            if(temp1.size()==0)
                pts.push_back(tot_conPts.row(l));
        }

        MatrixXd dist_pts = MatrixXd::Zero(pts.size(),NoPlanes.rows());
        MatrixXd Proj_pt = MatrixXd::Zero(pts.size(),NoPlanes.rows()*3);
        MatrixXd temp_p1,temp_p2 = MatrixXd::Zero(1,3);
        Vector3d temp_projPt;
        unsigned int p_cnt = 0;
        std::cout<<"Working fine !!!"<<std::endl;
        std::cout<<"pts size: "<<pts.size()<<std::endl;

        if(pts.size()>0)
        {
            for(unsigned int jj=0;jj<pts.size();jj++)
            {
                for(unsigned int ii=0;ii<NoPlanes.rows();ii++)
                {
                    // std::cout<<"Problems here !!"<<std::endl;
                    temp_p1 = NoPlanes.block(ii,0,1,3);
                    temp_p2 = NoPlanes.block(ii,3,1,3);
                    Plane_dist(temp_p1,temp_p2,pts[jj],dist_pts(jj,ii),temp_projPt);
                    temp_p1.row(0) = temp_projPt;
                    Proj_pt.block(jj,ii*3,1,3) = temp_p1;
                }
            }

            std::vector<unsigned int> pt_row,pt_col,p_row1,p_col1;

            VectorXi sInd;
            double cval,cInd;
            double tol = 0.005;
            for (unsigned int ii=0;ii<NoPlanes.rows();ii++)
            {
                std::cout<<"------------------------------------------- Plane"<<ii+1<<"----------------------------------"<<std::endl;
                std::cout<<"Distance points: "<<std::endl;
                std::cout<<dist_pts.col(ii).transpose()<<std::endl;
                temp1 = Extract_indices(dist_pts.col(ii),tol,"geq");
                sInd = VectorXi::Zero(temp1.size());
                p_row1.clear();
                p_col1.clear();
                for (unsigned int jj=0;jj<temp1.size();jj++)
                {
                    sInd(jj) = temp1[jj];
                }
                std::cout<<"sInd size: "<<sInd.size()<<std::endl;
                if(sInd.size()>0)
                {
                    cval = dist_pts.col(ii).maxCoeff(&cInd);

                    if(sInd.size()==1)
                    {
                        pt_row.push_back(cInd);
                        pt_col.push_back(ii);
                    }
                    else
                    {
                        VectorXi filt_pts;

                        ht_filter(sInd,Proj_pt.block(0,ii*3,Proj_pt.rows(),3),NoPlanes.row(ii),dist_pts.col(ii),filt_pts);
                        std::cout<<"filt_pts: "<<filt_pts.transpose()<<std::endl;
                        std::vector<unsigned int>cInd1 = Extract_indices2(filt_pts,1," ");
                        double d_pt2 = 0.0;
                        VectorXd d_pt = VectorXd::Zero(cInd1.size(),1);

                        for (unsigned int kk=0;kk<cInd1.size();kk++)
                        {
                            d_pt(kk) = (NoPlanes.block(ii,0,1,3).transpose()-pts[sInd(cInd1[kk])]).norm();
                        }
                        std::cout<<"cInd1 size: "<<cInd1.size()<<std::endl;
                        //p_col1 = VectorXi::Zero(cInd1.size());
                        //p_row1 = VectorXi::Zero(cInd1.size());
                        for(unsigned int ll=0;ll<cInd1.size();ll++)
                        {
                            unsigned int mpInd;
                            d_pt2 = d_pt.minCoeff(&mpInd);
                            //std::cout<<sInd(cInd1[mpInd])<<std::endl;
                            p_row1.push_back(sInd(cInd1[mpInd]));
                            std::cout<<p_row1[ll]<<std::endl;
                            p_col1.push_back(ii);
                            d_pt(mpInd) = 1000;
                        }
                    }
                }

                for(unsigned int ij=0;ij<p_row1.size();ij++)
                {
                    pt_row.push_back(p_row1[ij]);
                    pt_col.push_back(p_col1[ij]);
                }
            }
            std::vector<Vector3d>::iterator it;
            std::cout<<"pt_row: "<<std::endl;
            for(unsigned int kk=0;kk<pt_row.size();kk++)
            {
                std::cout<<pt_row[kk]<<" ";
            }
            std::cout<<""<<std::endl;
            std::cout<<"pt_col: "<<std::endl;
            for(unsigned int kk=0;kk<pt_col.size();kk++)
            {
                std::cout<<pt_col[kk]<<" ";
            }
            std::cout<<""<<std::endl;
            unsigned int cSize = 1;
            for(unsigned int i=0;i<pt_row.size();i++)
            {
                it = B_pts.begin();
                B_pts.insert((it+pt_col[i]+cSize),pts[pt_row[i]]);
                cSize = cSize + 1;
                std::cout<<"Point added at "<<i<<": "<<pts[pt_row[i]]<<std::endl;
            }
        }
        MatrixXd temp_supPolyg = MatrixXd::Zero(B_pts.size(),3);
        for(unsigned int j=0;j<B_pts.size();j++)
        {
            temp_supPolyg.row(j) = B_pts[j];
        }
        /*std::cout<<"Support polygon before projection: "<<std::endl;
    std::cout<<temp_supPolyg<<std::endl;
    MatrixXd temp_proj_supPolyg;
    Proj_SupPolyg(temp_supPolyg,temp_proj_supPolyg);*/
        rob_supPolyg = MatrixXd::Zero(temp_supPolyg.rows(),3);
        rob_supPolyg = temp_supPolyg;
        std::cout<<"Support polygon after projection: "<<std::endl;
        std::cout<<rob_supPolyg<<std::endl;
    }
}

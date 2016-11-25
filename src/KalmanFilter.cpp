#include <KalmanFilter.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include <math.h>
#include <Eigen/SVD>
#include <string>

kalmanFilter::kalmanFilter()
{

}
kalmanFilter::~kalmanFilter()
{

}
void kalmanFilter::construct_sysDynMat()
{
    //std::cout<<"fthres: "<<std::endl;
    //std::cout<<fThres<<std::endl;
    A = MatrixXd::Identity(6,6);
    Bu = VectorXd::Zero(6);

   /* for(unsigned int i=0;i<fThres.rows();i++)
    {
        if((i<2)||((i>3)&&(i<=5)))
        {
            A(i,i)=A(i,i)/((fThres(i,0)-fThres(i,1))/2);
            Bu(i) = -((fThres(i,0)+fThres(i,1))/2)/((fThres(i,0)-fThres(i,1))/2);
        }

    }*/
    std::cout<<"A: "<<std::endl;
    std::cout<<A<<std::endl;
    std::cout<<"Bu: "<<std::endl;
    std::cout<<Bu.transpose()<<std::endl;
}

void kalmanFilter::initialize_covMat(double &init_val) {
    Pk_1 = MatrixXd::Identity(6,6);
    Pk_1 = Pk_1*init_val;
}

void kalmanFilter::construct_procNoiseMat(const char *filename) {
    //Q = MatrixXd::Identity(A.rows(),A.rows());
    Q = MatrixXd::Identity(A.rows(),A.cols());

    std::string line;
    const char *line1;
    std::vector<double> q_vec;

    std::ifstream myfile (filename);

    if (myfile.is_open()) {
        while (getline(myfile, line)) {
            line1 = line.c_str();
            std::istringstream iss(line);
            double a;
            if (!(iss >> a)) { break; } // error
            q_vec.push_back(a);
        }
        myfile.close();
    }

    for (unsigned int i=0;i<q_vec.size();i++)
    {
        Q(i,i) = Q(i,i)*q_vec[i];
    }


}

void kalmanFilter::construct_measNoiseMat(const char *filename) {
    //R = MatrixXd::Identity(A.rows(),A.rows());
    R = MatrixXd::Identity(4,4);


    std::string line;
    const char *line1;
    std::vector<double> r_vec;

    std::ifstream myfile (filename);

    if (myfile.is_open()) {
        while (getline(myfile, line)) {
            line1 = line.c_str();
            std::istringstream iss(line);
            double a;
            if (!(iss >> a)) { break; } // error
            r_vec.push_back(a);
        }
        myfile.close();
    }

    for (unsigned int i=0;i<r_vec.size();i++)
    {
        R(i,i) = R(i,i)*r_vec[i];
    }

}

void kalmanFilter::construct_predMeasMat(const VectorXd &zk_vec) {

    std::cout<<"zk: "<<std::endl;
    std::cout<<zk.transpose()<<std::endl;
    zk = zk_vec;

    double H_val = 1.0/A.rows();
    std::cout<<"H_val: "<<H_val<<std::endl;
    H = MatrixXd::Constant(zk.size(),A.rows(),H_val);

    /*std::cout<<"H (size): "<<H.rows()<<" x "<<H.cols()<<std::endl;
    std::cout<<H<<std::endl;*/
}

void kalmanFilter::predict(const VectorXd &xk_vec) {
    xk_1 = xk_vec;
    xk_ = (A*xk_1)+Bu;
    MatrixXd temp_xk;
    temp_xk = MatrixXd::Zero(1,xk_.size());
    temp_xk.row(0) = xk_;
    xk_ = temp_xk.cwiseAbs();
    double val = 0.0;
    val = xk_.maxCoeff();
    unsigned int val_ind;
    while(val>1.0)
    {
        val = xk_.maxCoeff(&val_ind);
        if(val>1.0)
            xk_(val_ind)=1.0;
    }
    Pk_ = A*Pk_1*A.transpose() + Q;
    /*std::cout<<"Pk_: "<<std::endl;
    std::cout<<Pk_<<std::endl;
    std::cout<<"Q: "<<std::endl;
    std::cout<<Q<<std::endl;*/
}

double kalmanFilter::measurement_update()
{
    MatrixXd temp;
    temp = (H*Pk_*H.transpose()) + R;
    /*std::cout<<"(H*Pk_*H^T) + R: "<<temp.rows()<<" x "<<temp.cols()<<std::endl;
    std::cout<<temp<<std::endl;
    std::cout<<"temp inverse: "<<std::endl;
    std::cout<<temp.inverse()<<std::endl;
    MatrixXd Pk_H_temp;
    Pk_H_temp = (Pk_*H.transpose());*/
    temp = temp.inverse();
    /*std::cout<<"Pk_H^T: "<<Pk_H_temp.rows()<<" x "<<Pk_H_temp.cols()<<std::endl;
    std::cout<<Pk_H_temp<<std::endl;
    std::cout<<"temp inverse: "<<std::endl;
    std::cout<<temp<<std::endl;*/
    Kk = (Pk_*H.transpose())*temp;

    /*std::cout<<"Kalman gain: "<<Kk.rows()<<" x "<<Kk.cols()<<std::endl;
    std::cout<<Kk<<std::endl;
    std::cout<<"H*xk_: "<<std::endl;
    std::cout<<(H*xk_).transpose()<<std::endl;*/

    xk = xk_ + Kk*(zk - H*xk_);
    MatrixXd temp_xk;
    temp_xk = MatrixXd::Zero(1,xk.size());
    temp_xk.row(0) = xk;
    xk = temp_xk.cwiseAbs();
    for (unsigned int j=0;j<xk.size();j++)
    {
        if(xk(j)>1)
            xk(j) = 1.0;
    }

    MatrixXd Iden;
    Iden = MatrixXd::Identity(A.rows(),A.rows());
    Pk = (Iden-(Kk*H))*Pk_;
    std::cout<<"xk_1: "<<xk_1.transpose()<<std::endl;
    std::cout<<"xk_: "<<xk_.transpose()<<std::endl;
    std::cout<<"xk: "<<xk.transpose()<<std::endl;
    std::cout<<"xk (sum): "<<xk.sum()<<std::endl;
    std::cout<<"Foot fall indicator: "<<xk.sum()/(xk.size())<<std::endl;
    Pk_1 = Pk;
    return(xk.sum()/(xk.size()));
}


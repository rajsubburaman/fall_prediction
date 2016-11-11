//
// Created by rajesh on 07/11/16.
//

#ifndef FALL_DETECTION_KALMANFILTER_H
#define FALL_DETECTION_KALMANFILTER_H

#include <math.h>
#include <string>
#include <iostream>
#include <Eigen/Dense>

using namespace Eigen;

class kalmanFilter
{
private:
    MatrixXd A,Pk_1,Pk_,Pk,H,Q,R,Kk;
    VectorXd xk_1,xk_,xk,zk,Bu;
    unsigned int z_size;
public:
    kalmanFilter();
    ~kalmanFilter();
    void construct_sysDynMat();
    void initialize_covMat(double &init_val);
    void construct_procNoiseMat(const char *filename);
    void construct_measNoiseMat(const char *filename);
    void construct_predMeasMat(const VectorXd &zk_vec);
    void predict(const VectorXd &xk_vec);
    double measurement_update();
};

#endif //FALL_DETECTION_KALMANFILTER_H

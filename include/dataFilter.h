#ifndef _DATAFILTER_H
#define _DATAFILTER_H


#include <iostream>
#include <vector>
#include <math.h>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/src/Core/DenseBase.h>

using namespace Eigen;

class dataFilter
{
public:
    dataFilter();
    ~dataFilter();
    double median(const VectorXd &y);
    void medfilt1(const VectorXd &y, const double &w, VectorXd &x);
    void medfilt1_sw(const VectorXd &y, const double &w, VectorXd &x);
    void hampel(const VectorXd &y, const double &k, const double &t0, std::vector<unsigned int> &index,
                VectorXd &x);
    void hampel_sw(const VectorXd &y, const double &k, const double &t0,std::vector<unsigned int> &index,
                   VectorXd &x);
    void FiltCheck();
};




#endif

#ifndef _ROBOT_MODEL_H
#define _ROBOT_MODEL_H

#include <iostream>
#include <string>
#include <rbdl/rbdl.h>
#include <rbdl/Model.h>
#include <Eigen/Dense>
#include <Eigen/Core>

#include <Eigen/src/Core/DenseBase.h>

using namespace RigidBodyDynamics;
using namespace Eigen;

class Robot_Model{
private:
        Model Robot1;
        VectorXd q_ref,qd_ref,qdd_ref,tau_ref;

public:
       Robot_Model(Model model0,
                   const VectorXd &q0,
                   const VectorXd &qd0);

       ~Robot_Model();

       void BodySpatialJacobian_Base(Model &model,
                                     const Math::VectorNd &Q,
                                     unsigned int body_id,
                                     Math::MatrixNd &G,
                                     bool update_kinematics);

       void GetTau(const VectorXd &q0,
                   const VectorXd &qd0,
                   const VectorXd &qdd0,
                   const std::vector<unsigned int> &_bodyID,
                   VectorXd &tau0);

       void Get_COG(const VectorXd &q0,
                    const VectorXd &qd0,
                    double &_tot_mass,
                    Vector3d &_CoM);

       void Quat_Eul(const Vector4d &Quat,
                     Vector3d &Eul);

       void Get_COG_Velocity(const VectorXd &q0,
                             const VectorXd &qd0,
                             const std::vector<Vector3d> &linkVel,
                             Vector3d &_cogVel);

       void Get_ZMP(const Vector3d &rob_COM,
                    const Vector3d &acc_COM,
                    Vector3d &rob_ZMP);

       void Get_footPrSen(const VectorXd &q0,
                          std::vector<MatrixXd> &lft_senBlks,
                          std::vector<MatrixXd> &rft_senBlks);

       double polyArea(MatrixXd &Sup_polygon);

       void Planar_angleWN(const Vector3d &v1,
                           const Vector3d &v2,
                           const unsigned int &plane,
                           double &Angle);

       void Plane_dist(const MatrixXd &_p1,
                       const MatrixXd &_p2,
                       const Vector3d &pt,
                       double &pdist,
                       Vector3d &Proj_pt);

       void ht_filter(const VectorXi &_sInd,
                      const MatrixXd &_projPts,
                      const VectorXd &_planePt,
                      const VectorXd &_distPt,
                      VectorXi &_filtPts);

       std::vector<unsigned int> Extract_indices(const VectorXd &Ang_vec,
                                                 const double &cutoff,
                                                 const char *RelOp);

       std::vector<unsigned int> Extract_indices2(const VectorXi &Ind_vec,
                                                  const int &cutoff,
                                                  const char *RelOp);

       bool pts_filter(const MatrixXd &Eff_pos,
                       const MatrixXd &vert);

       bool supPolyg_filter(const MatrixXd &rob_supPolyg,
                            const Vector3d &query_pt);

       void LPR_Analyses(std::vector<Vector3d> &CPos,
                         std::vector<MatrixXd> &lft_senBlks,
                         std::vector<unsigned int> &act_SenBlks,
                         double &lft_area,
                         MatrixXd &Sup_polygon);

       void RPR_Analyses(std::vector<Vector3d> &CPos,
                         std::vector<MatrixXd> &rft_senBlks,
                         std::vector<unsigned int> &act_SenBlks,
                         double &rft_area,
                         MatrixXd &Sup_polygon);

       void Proj_SupPolyg(const MatrixXd &rob_supPolyg,
                          MatrixXd &proj_rob_supPolyg);

       void Get_SupPolygon2(const MatrixXd &lft_conPts,
                            const MatrixXd &rft_conPts,
                            MatrixXd &rob_supPolyg);

       void Get_SupPolygon(const MatrixXd &lft_supPolyg,
                           const MatrixXd &rft_supPolyg,
                           MatrixXd &rob_supPolyg);
};
#endif

#pragma once
#include "local_planner/planar_mpc.hpp"
#include <Eigen/Geometry>
#include <Eigen/SparseCore>
#include <cstdint>
#include <stdexcept>

namespace local_planner {
struct PoseMpcResult {
  bool success=false;
  std::string error;
  Point velocity=Point::Zero();
  double yaw_rate=0., solve_ms=0.;
  std::vector<Eigen::Vector3d> poses, controls;
};

// Convex XY corridor in the request chassis frame: normal.dot(position) <= limit.
struct PositionBound {
  Point normal;
  double limit;
};

struct GoalTolerance {
  double position, yaw;
  GoalTolerance(double position_m=.03, double yaw_rad=M_PI/90.) : position(position_m), yaw(yaw_rad) {
    if (!std::isfinite(position) || position <= 0. ||
        !std::isfinite(yaw) || yaw <= 0. || yaw > M_PI)
      throw std::invalid_argument("invalid goal position or yaw tolerance");
  }
};

// Body-velocity tracking MPC. One sequential-QP linearization per request;
// return the nonlinear rollout, not the affine approximation, for validation.
class PoseMpc {
 public:
  static constexpr double held_command_seconds = 2.;
  static int checked_steps(std::int64_t steps) {
    if (steps < 1 || steps > 100)
      throw std::invalid_argument("mpc_prediction_steps must be an integer from 1 to 100");
    return static_cast<int>(steps);
  }
  explicit PoseMpc(double deadline=.04, std::int64_t steps=20, GoalTolerance tolerance={})
      : deadline_(deadline), horizon(checked_steps(steps)), tolerance_(tolerance) {}
  static Eigen::Vector3d step(const Eigen::Vector3d& p,const Eigen::Vector3d& u) {
    Eigen::Vector3d next=p;
    next.head<2>()+=.1*(Eigen::Rotation2Dd(p.z())*u.head<2>());
    next.z()+=.1*u.z();
    return next;
  }
  static double xy_cap(double distance, double tolerance=GoalTolerance{}.position) {
    return distance<=tolerance ? 0. : speed_limit(distance);
  }
  static double yaw_cap(double distance,double error,double tolerance=GoalTolerance{}.yaw) {
    return std::abs(error)<=tolerance ? 0. : speed_limit(distance);
  }
  PoseMpcResult solve(const Point& goal,double goal_yaw,const Point& previous,double previous_yaw,
                      const Points& reference={}, const std::vector<PositionBound>& corridor={}) {
    using Clock=std::chrono::steady_clock;
    const auto start=Clock::now();
    auto elapsed=[&]() {return std::chrono::duration<double>(Clock::now()-start).count();};
    auto fail=[&](const std::string& error) {PoseMpcResult r;r.error=error;r.solve_ms=1000.*elapsed();return r;};
    if(!goal.allFinite() || goal.norm()>10. || !previous.allFinite() || previous.lpNorm<1>()>kNormalSpeed+1e-6
       || !std::isfinite(goal_yaw) || !std::isfinite(previous_yaw) || std::abs(previous_yaw)>kNormalSpeed+1e-6
       || !std::isfinite(deadline_) || deadline_<=0.)return fail("invalid pose MPC input");
    if(!reference.empty() && reference.size()!=static_cast<size_t>(horizon))return fail("invalid pose reference horizon");
    for(const auto& p:reference)
      if(!p.allFinite() || p.norm()>10.)return fail("invalid pose reference point");
    for(const auto& bound:corridor)
      if(!bound.normal.allFinite() || bound.normal.squaredNorm()<1e-10 || !std::isfinite(bound.limit))
        return fail("invalid obstacle constraint");
    goal_yaw=std::atan2(std::sin(goal_yaw),std::cos(goal_yaw));
    Eigen::Vector3d prev(previous.x(),previous.y(),previous_yaw), nominal=Eigen::Vector3d::Zero();
    const int variables=3*horizon;
    const int accel_start=6*horizon, corridor_start=accel_start+2*variables;
    Eigen::MatrixXd prediction=Eigen::MatrixXd::Zero(variables,variables);
    Eigen::MatrixXd sensitivity=Eigen::MatrixXd::Zero(3,variables);
    Eigen::VectorXd offset=Eigen::VectorXd::Zero(variables),weights(variables),target(variables);
    Eigen::Vector3d affine=Eigen::Vector3d::Zero();
    Eigen::MatrixXd D=Eigen::MatrixXd::Identity(variables,variables);
    const int rows=corridor_start+(horizon+1)*static_cast<int>(corridor.size());
    Eigen::MatrixXd A=Eigen::MatrixXd::Zero(rows,variables);
    Eigen::VectorXd bounds(rows),d0=Eigen::VectorXd::Zero(variables);
    d0.head<3>()=prev;
    Eigen::Matrix<double,4,2> signs;signs<<1.,1.,1.,-1.,-1.,1.,-1.,-1.;
    const double distance=goal.norm();
    for(int i=0;i<horizon;++i) {
      // Linearize p+=R(theta)*v*dt around constant previous body velocity.
      const double c=std::cos(nominal.z()),s=std::sin(nominal.z());
      Eigen::Matrix3d F=Eigen::Matrix3d::Identity(),G=Eigen::Matrix3d::Zero();
      F(0,2)=.1*(-s*prev.x()-c*prev.y());F(1,2)=.1*(c*prev.x()-s*prev.y());
      G(0,0)=.1*c;G(0,1)=-.1*s;G(1,0)=.1*s;G(1,1)=.1*c;G(2,2)=.1;
      Eigen::Vector3d bias=Eigen::Vector3d::Zero();
      bias.head<2>()=-F.block<2,1>(0,2)*nominal.z();
      sensitivity=F*sensitivity; sensitivity.block<3,3>(0,3*i)+=G;
      affine=F*affine+bias;
      prediction.middleRows(3*i,3)=sensitivity;offset.segment<3>(3*i)=affine;
      // Constrain predicted positions in the same linearized dynamics as the objective.
      for(size_t j=0;j<corridor.size();++j) {
        const auto& face=corridor[j];
        const int row=corridor_start+i*corridor.size()+j;
        A.row(row)=face.normal.transpose()*sensitivity.topRows<2>();
        bounds(row)=face.limit-face.normal.dot(affine.head<2>());
      }
      const Point& xy=reference.empty()?goal:reference[i];
      target.segment<3>(3*i)=Eigen::Vector3d(xy.x(),xy.y(),goal_yaw);
      weights.segment<3>(3*i)=Eigen::Vector3d(5.,5.,2.)*(i==horizon-1?3.:1.);
      if(i)D.block<3,3>(3*i,3*i-3)=-Eigen::Matrix3d::Identity();
      A.block<4,2>(6*i,3*i)=signs;
      A(6*i+4,3*i+2)=1.; A(6*i+5,3*i+2)=-1.;
      // A tightening envelope must still admit acceleration-bounded braking.
      const double time=.1*(i+1);
      const double braking_xy=std::max(0.,std::abs(prev.x())-.14*time)+std::max(0.,std::abs(prev.y())-.14*time);
      const double braking_yaw=std::max(0.,std::abs(prev.z())-.2*time);
      bounds.segment<4>(6*i).setConstant(std::max(xy_cap(distance,tolerance_.position),braking_xy));
      bounds.segment<2>(6*i+4).setConstant(std::max(yaw_cap(distance,goal_yaw,tolerance_.yaw),braking_yaw));
      nominal=step(nominal,prev);
    }
    // Dispatch also checks a held command over 2 s. Constrain its straight
    // projection so the first control can slow down before a nearby boundary.
    // The coordinator still checks the actual curved sweep after limiting.
    for(size_t j=0;j<corridor.size();++j) {
      const int row=corridor_start+horizon*corridor.size()+j;
      A.block<1,2>(row,0)=held_command_seconds*corridor[j].normal.transpose();
      bounds(row)=corridor[j].limit;
    }
    A.middleRows(accel_start,variables)=D;
    A.middleRows(accel_start+variables,variables)=-D;
    for(int i=0;i<variables;++i) {
      const double delta=i%3==2?.02:PlanarMpc::acceleration*PlanarMpc::dt;
      bounds(accel_start+i)=delta+d0(i);
      bounds(accel_start+variables+i)=delta-d0(i);
    }
    const Eigen::MatrixXd weighted=weights.asDiagonal()*prediction;
    // Penalize XY and angular acceleration in the same optimization.
    const Eigen::MatrixXd H=2.*(prediction.transpose()*weighted+.2*D.transpose()*D
                                +.001*Eigen::MatrixXd::Identity(variables,variables));
    const Eigen::VectorXd q=2.*(weighted.transpose()*(offset-target)-.2*D.transpose()*d0);
    for(int i=0;i<A.rows();++i) {const double n=A.row(i).norm();A.row(i)/=n;bounds(i)/=n;}
    // Mehrotra predictor-corrector for A*u + slack = bounds, slack and dual positive.
    const Eigen::SparseMatrix<double> constraints=A.sparseView();
    const Eigen::SparseMatrix<double> transpose=constraints.transpose();
    Eigen::VectorXd u=Eigen::VectorXd::Zero(variables);
    Eigen::VectorXd slack=bounds.cwiseMax(1.), dual=Eigen::VectorXd::Ones(rows);
    // Largest step up to one that keeps every component nonnegative.
    auto step_length=[](const Eigen::VectorXd& value,const Eigen::VectorXd& change) {
      double alpha=1.;
      for(int i=0;i<value.size();++i)
        if(change(i)<0.) alpha=std::min(alpha,-value(i)/change(i));
      return alpha;
    };
    bool converged=false;
    for(int iteration=0;iteration<80;++iteration) {
      if(elapsed()>deadline_)return fail("pose MPC deadline exceeded");
      const Eigen::VectorXd primal_error=constraints*u+slack-bounds;
      const Eigen::VectorXd dual_error=H*u+q+transpose*dual;
      const double gap=slack.dot(dual)/rows;
      if(primal_error.lpNorm<Eigen::Infinity>()<1e-8 && dual_error.lpNorm<Eigen::Infinity>()<1e-6 && gap<1e-11) {
        converged=true;break;
      }
      const Eigen::VectorXd ratio=dual.cwiseQuotient(slack);
      const Eigen::SparseMatrix<double> weighted_constraints=ratio.asDiagonal()*constraints;
      Eigen::MatrixXd normal=H;
      normal+=transpose*weighted_constraints;
      Eigen::LDLT<Eigen::MatrixXd> factor(normal);
      if(factor.info()!=Eigen::Success || !factor.isPositive())return fail("pose MPC numerical failure");
      Eigen::VectorXd du,ds,dy;
      auto direction=[&](const Eigen::VectorXd& centering) {
        const Eigen::VectorXd rhs=(centering-dual.cwiseProduct(primal_error)).cwiseQuotient(slack);
        du=factor.solve(transpose*rhs-dual_error);
        ds=-primal_error-constraints*du;
        dy=-(centering+dual.cwiseProduct(ds)).cwiseQuotient(slack);
      };
      // Reuse one factorization for the affine and centering directions.
      const Eigen::VectorXd complement=slack.cwiseProduct(dual);
      direction(complement);
      const double affine_gap=(slack+step_length(slack,ds)*ds).dot(dual+step_length(dual,dy)*dy)/rows;
      const double centering=std::pow(affine_gap/gap,3)*gap;
      const Eigen::VectorXd corrected=(complement+ds.cwiseProduct(dy)).array()-centering;
      direction(corrected);
      const double primal_step=.995*step_length(slack,ds), dual_step=.995*step_length(dual,dy);
      u+=primal_step*du;slack+=primal_step*ds;dual+=dual_step*dy;
      if(!u.allFinite() || !slack.allFinite() || !dual.allFinite() || slack.minCoeff()<=0. || dual.minCoeff()<=0.)return fail("pose MPC numerical failure");
    }
    if(!converged || (A*u-bounds).maxCoeff()>1e-6)return fail("pose MPC did not converge");
    PoseMpcResult result;Eigen::Vector3d p=Eigen::Vector3d::Zero();result.poses.push_back(p);
    for(int i=0;i<horizon;++i) {
      Eigen::Vector3d control=u.segment<3>(3*i);
      // Remove numerical overshoot at hard speed boundaries.
      const double l1=control.head<2>().lpNorm<1>();
      if(l1>kNormalSpeed)control.head<2>()*=kNormalSpeed/l1;
      control.z()=std::max(-kNormalSpeed,std::min(kNormalSpeed,control.z()));
      result.controls.push_back(control);p=step(p,control);result.poses.push_back(p);
    }
    if(elapsed()>deadline_)return fail("pose MPC deadline exceeded");
    result.velocity=result.controls.front().head<2>();result.yaw_rate=result.controls.front().z();
    result.success=true;result.solve_ms=1000.*elapsed();return result;
  }
 private:
  double deadline_;
  const int horizon;
  const GoalTolerance tolerance_;
};
} // namespace local_planner

// Native equivalent of cone_planner_comparison/arc_filter.py.
#include "core.hpp"
#include <Eigen/SVD>
#include <limits>
namespace rubber {
static bool solve(const Eigen::MatrixXd &a,const Eigen::VectorXd &b,Eigen::Vector3d &x){
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(a,Eigen::ComputeThinU|Eigen::ComputeThinV);
  svd.setThreshold(std::numeric_limits<double>::epsilon()*std::max(a.rows(),a.cols()));
  if(svd.rank()<3)return false;
  x=svd.solve(b);return x.allFinite();
}
static std::array<double,2> corner_fit(const Path &q){
  const size_t n=q.size();
  std::vector<V> sums(n);std::vector<Eigen::Matrix2d> moments(n);
  V sum=V::Zero();Eigen::Matrix2d moment=Eigen::Matrix2d::Zero();
  for(size_t i=0;i<n;++i){sum+=q[i];moment+=q[i]*q[i].transpose();sums[i]=sum;moments[i]=moment;}
  auto measure=[](const Eigen::Matrix2d &s){
    double xx=s(0,0),yy=s(1,1),xy=s(0,1);
    return std::array<double,2>{std::max(0.,(xx+yy-std::hypot(xx-yy,2*xy))*.5),.5*std::atan2(2*xy,xx-yy)};
  };
  double best=INFINITY,turn=0;
  for(size_t split=3;split+3<=n;++split){
    V a=sums[split-1],b=sums.back()-a;
    Eigen::Matrix2d first=moments[split-1]-a*a.transpose()/double(split);
    Eigen::Matrix2d second=moments.back()-moments[split-1]-b*b.transpose()/double(n-split);
    auto m1=measure(first),m2=measure(second);
    if(m1[0]+m2[0]<best){best=m1[0]+m2[0];turn=std::acos(std::clamp(std::abs(std::cos(m1[1]-m2[1])),0.,1.));}
  }
  return {std::sqrt(best/n),turn};
}
static void fit(const Path &q,const YAML::Node &c,ArcEvidence &out){
  const size_t n=q.size();
  auto fail=[&](const char *reason){out.reason=reason;};
  if(n<c["min_points"].as<size_t>()){fail("arc_insufficient_points");return;}
  V mean=V::Zero();for(const auto &p:q)mean+=p;mean/=n;
  Path local;double squared=0;
  Eigen::MatrixXd matrix(n,2);
  for(size_t i=0;i<n;++i){local.push_back(q[i]-mean);squared+=local.back().squaredNorm();matrix.row(i)=local.back().transpose();}
  double scale=std::sqrt(squared/n);
  if(!std::isfinite(scale)||scale<1e-8){fail("arc_degenerate");return;}
  Eigen::JacobiSVD<Eigen::MatrixXd> line_svd(matrix);
  double line_rmse=line_svd.singularValues()[1]/std::sqrt(double(n));
  Eigen::MatrixXd a(n,3);Eigen::VectorXd b(n);
  for(size_t i=0;i<n;++i){V p=local[i]/scale;a(i,0)=2*p.x();a(i,1)=2*p.y();a(i,2)=1;b[i]=p.squaredNorm();}
  Eigen::Vector3d abc;
  if(!solve(a,b,abc)){fail("arc_degenerate");return;}
  V center=abc.head<2>()*scale;
  double radius=std::sqrt(std::max(0.,abc[2]+abc.head<2>().squaredNorm()))*scale;
  double max_radius=number(c,"max_radius_m");
  if(!(radius>0&&radius<=4*max_radius)){fail("arc_radius");return;}
  for(int iteration=0;iteration<c["max_iterations"].as<int>();++iteration){
    Eigen::MatrixXd jac(n,3);Eigen::VectorXd residual(n);double error=0;
    for(size_t i=0;i<n;++i){
      V delta=center-local[i];double distance=delta.norm();
      if(distance<1e-9){fail("arc_degenerate");return;}
      residual[i]=distance-radius;error+=residual[i]*residual[i];
      jac(i,0)=delta.x()/distance;jac(i,1)=delta.y()/distance;jac(i,2)=-1;
    }
    Eigen::Vector3d update;
    if(!solve(jac,-residual,update)){fail("arc_degenerate");return;}
    if(update.norm()<1e-7)break;
    bool improved=false;
    for(double fraction:{1.,.5,.25,.125}){
      V next_center=center+fraction*update.head<2>();double next_radius=radius+fraction*update[2];
      if(!(next_radius>0&&next_radius<=4*max_radius))continue;
      double next_error=0;
      for(const auto &p:local){double e=(p-next_center).norm()-next_radius;next_error+=e*e;}
      if(next_error<error){center=next_center;radius=next_radius;improved=true;break;}
    }
    if(!improved)break;
  }
  center+=mean;
  double error=0,min_theta=INFINITY,max_theta=-INFINITY,previous=0;size_t front=0;
  for(size_t i=0;i<n;++i){
    double e=(q[i]-center).norm()-radius;error+=e*e;
    double theta=std::atan2(q[i].y()-center.y(),q[i].x()-center.x());
    if(i){while(theta-previous>M_PI)theta-=2*M_PI;while(theta-previous< -M_PI)theta+=2*M_PI;}
    previous=theta;min_theta=std::min(min_theta,theta);max_theta=std::max(max_theta,theta);
    if((q[i]-center).dot(q[i])/std::max(q[i].norm(),1e-9)<=number(c,"facing_tolerance_m"))++front;
  }
  out.radius=radius;out.rmse=std::sqrt(error/n);out.span=max_theta-min_theta;
  if(radius<number(c,"min_radius_m")||radius>max_radius){fail("arc_radius");return;}
  if(out.span<number(c,"min_arc_span_rad")||out.span>number(c,"max_arc_span_rad")){fail("arc_span");return;}
  if(out.rmse>number(c,"max_rmse_m")||out.rmse/radius>number(c,"max_relative_rmse")){fail("arc_residual");return;}
  if(out.rmse/std::max(line_rmse,1e-12)>number(c,"max_line_rmse_ratio")){fail("arc_line_like");return;}
  if(double(front)/n<number(c,"min_facing_fraction")){fail("arc_wrong_facing");return;}
  if(n>=6){
    auto corner=corner_fit(local);
    if(out.rmse>number(c,"corner_min_circle_rmse_m")&&corner[1]>number(c,"corner_min_angle_rad")&&corner[0]<out.rmse*number(c,"corner_rmse_ratio")){
      fail("arc_corner_like");return;
    }
  }
  out.passed=true;
  out.center=center;out.min_angle=min_theta;out.max_angle=max_theta;
}

void validate_arc_gate(const YAML::Node &c) {
  for (const auto *key : {"min_radius_m", "max_radius_m", "max_rmse_m", "max_relative_rmse",
       "max_line_rmse_ratio", "min_arc_span_rad", "max_arc_span_rad", "min_facing_fraction",
       "facing_tolerance_m", "corner_rmse_ratio", "corner_min_angle_rad", "corner_min_circle_rmse_m"}) {
    const double value = number(c, key);
    if (!std::isfinite(value) || value <= 0)
      throw std::invalid_argument(std::string("Invalid arc gate parameter: ") + key);
  }
  if (number(c, "min_radius_m") >= number(c, "max_radius_m") ||
      number(c, "min_arc_span_rad") >= number(c, "max_arc_span_rad") ||
      number(c, "max_arc_span_rad") > 2 * M_PI ||
      number(c, "min_facing_fraction") > 1 || number(c, "max_line_rmse_ratio") > 1 ||
      number(c, "corner_rmse_ratio") > 1 || c["min_points"].as<int>() < 5 ||
      c["min_cones"].as<int>() < 1 || c["max_iterations"].as<int>() < 1 ||
      c["max_iterations"].as<int>() > 12)
    throw std::invalid_argument("Invalid arc gate bounds");
}
ArcEvidence check_arc(const Path &points, const YAML::Node &config) {
  ArcEvidence out;
  out.points = points.size();
  for (const auto &p : points)
    if (!p.allFinite()) {
      out.reason = "arc_degenerate";
      return out;
    }
  fit(points, config, out);
  return out;
}
} // namespace rubber

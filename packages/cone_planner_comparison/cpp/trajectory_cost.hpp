// GPL-3.0-only. Whole-path score with a motion-compensated short-lived reference.
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include "structures/Trace.hpp"

struct TrajectoryWeights {
  double progress,heuristic,start,lateral,heading,curvature;
  double horizon,reference_distance;
};
class TrajectoryCost {
  TrajectoryWeights weights;
  std::vector<Point> reference;
  static double norm(const Point &v) {return std::hypot(v.x,v.y);}
  static double curvature(const std::vector<Point> &p,size_t i) {
    if (!i || i+1>=p.size()) return 0.;
    const Vector a(p[i-1],p[i]), b(p[i],p[i+1]);
    return a.angleWith(b)/std::max(.1,(norm(a)+norm(b))/2.);
  }
 public:
  TrajectoryCost(TrajectoryWeights w,std::vector<Point> previous):weights(w),reference(std::move(previous)) {}
  double operator()(const Trace &trace) const {
    const auto points=trace.getPath();
    if (points.empty()) return 1e6;
    const double length=trace.length();
    // Length saturates; denser sampling alone does not improve the score.
    double cost=-weights.progress*std::min(length,weights.horizon)
      +weights.heuristic*trace.sumHeur()/trace.size()
      +weights.start*norm(points.front());
    if (points.size()<2) return cost+3.;
    double lateral=0.,angle=0.,bend=0.,count=0.,progress=0.;
    for (size_t i=0;i<points.size();++i) {
      if (i) progress+=Point::dist(points[i-1],points[i]);
      if (progress>weights.reference_distance) break;
      double nearest=std::numeric_limits<double>::infinity(),fraction=0.;size_t segment=0;
      for (size_t j=1;j<reference.size();++j) {
        const Vector delta(reference[j-1],reference[j]);
        const double den=delta.x*delta.x+delta.y*delta.y;
        if (den<1e-10) continue;
        const Vector offset(reference[j-1],points[i]);
        const double t=(offset.x*delta.x+offset.y*delta.y)/den;
        // Only compare the common observed part; no extrapolated old path.
        if (i && ((j==1 && t<-.15) || (j+1==reference.size() && t>1.15))) continue;
        const Point q=reference[j-1]+delta*std::clamp(t,0.,1.);
        const double distance=Point::dist(q,points[i]);
        if (distance<nearest) {nearest=distance;segment=j;fraction=t;}
      }
      if (!segment) continue;
      const Vector current= i+1<points.size() ? Vector(points[i],points[i+1]) : Vector(points[i-1],points[i]);
      const Vector old(reference[segment-1],reference[segment]);
      const double weight=1./(1.+progress);
      lateral+=weight*std::min(nearest,.8);
      angle+=weight*std::abs(current.angleWith(old));
      const size_t k=fraction<.5 ? segment-1 : segment;
      bend+=weight*std::min(std::abs(curvature(points,i)-curvature(reference,k)),4.);
      count+=weight;
    }
    if (count) cost+=(weights.lateral*lateral+weights.heading*angle+weights.curvature*bend)/count;
    return cost;
  }
};

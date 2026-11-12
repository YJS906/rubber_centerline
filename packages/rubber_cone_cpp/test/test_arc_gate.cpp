#include "core.hpp"
#include <gtest/gtest.h>

namespace {
rubber::Scan scan_with_thinned_cones(int thin_count) {
  // Four real circular returns; thinning preserves valid legacy clusters with <5 rays.
  const std::vector<rubber::V> centers{{.6,-.4},{.6,.4},{1.05,-.4},{1.05,.4}};
  rubber::Scan s; s.angle_min=-M_PI;s.angle_increment=2*M_PI/720.;s.range_min=.15;s.range_max=10;
  s.ranges.assign(720,INFINITY);std::vector<int> owner(720,-1);
  for(size_t i=0;i<s.ranges.size();++i) {
    double a=s.angle_min+i*s.angle_increment;rubber::V u(std::cos(a),std::sin(a));
    for(size_t j=0;j<centers.size();++j) {
      double projection=centers[j].dot(u),disc=projection*projection-centers[j].squaredNorm()+.04*.04;
      if(disc<0||projection<=0)continue;
      double distance=projection-std::sqrt(disc);
      if(distance<s.ranges[i]){s.ranges[i]=distance;owner[i]=j;}
    }
  }
  for(int object=4-thin_count;object<4;++object) {
    std::vector<size_t> rays;
    for(size_t i=0;i<owner.size();++i)if(owner[i]==object)rays.push_back(i);
    for(size_t j=0;j<rays.size();++j)if(j%2)s.ranges[rays[j]]=INFINITY;
  }
  return s;
}
YAML::Node config(){return YAML::LoadFile(RUBBER_CONFIG);}
TEST(ArcGate, RequiresFivePointsForShapeEvidence) {
  auto c=config()["detector"]["arc_gate"];rubber::Path p;
  for(int i=0;i<5;++i) {
    double a=M_PI-.8+1.6*i/4.;p.push_back(rubber::V(1,0)+.04*rubber::V(std::cos(a),std::sin(a)));
  }
  EXPECT_TRUE(rubber::check_arc(p,c).passed);
  p.pop_back();EXPECT_FALSE(rubber::check_arc(p,c).passed);
  p.assign(8,rubber::V(1,0));EXPECT_FALSE(rubber::check_arc(p,c).passed);
}
TEST(ArcGate, BlocksImmediatelyAndReopensWithoutTimer) {
  auto c=config();rubber::Core gated(c);
  auto legacy=YAML::Clone(c);legacy["detector"]["arc_gate"]["enabled"]=false;
  rubber::Core original(legacy);
  auto allowed=scan_with_thinned_cones(1),blocked=scan_with_thinned_cones(2);
  auto baseline=original.process(blocked,1000000000,rubber::Pose::Zero());
  ASSERT_GE(baseline.path.size(),2u); // The gate, not an absence of legacy geometry, must block it.
  auto first=gated.process(allowed,1000000000,rubber::Pose::Zero());
  ASSERT_EQ(gated.arc_cone_count(),3u);ASSERT_GE(first.path.size(),2u);
  auto stop=gated.process(blocked,1050000000,rubber::Pose::Zero());
  EXPECT_EQ(gated.arc_cone_count(),2u);EXPECT_TRUE(stop.path.empty());
  EXPECT_TRUE(stop.left.empty());EXPECT_TRUE(stop.right.empty());
  EXPECT_EQ(stop.reason,"arc_gate_insufficient_cones");
  auto resumed=gated.process(allowed,1100000000,rubber::Pose::Zero());
  ASSERT_EQ(gated.arc_cone_count(),3u);ASSERT_GE(resumed.path.size(),2u);
  original.reset();auto expected=original.process(allowed,1100000000,rubber::Pose::Zero());
  ASSERT_EQ(resumed.path.size(),expected.path.size());
  for(size_t i=0;i<expected.path.size();++i)EXPECT_LT((resumed.path[i]-expected.path[i]).norm(),1e-9);
}
TEST(ArcGate, PlannerUsesLegacyCandidatesIncludingArcRejects) {
  rubber::Core core(config());auto result=core.process(scan_with_thinned_cones(1),1000000000,rubber::Pose::Zero());
  ASSERT_EQ(core.arc_cone_count(),3u);ASSERT_EQ(core.detections().size(),4u);
  ASSERT_GE(result.path.size(),2u);
  bool rejected_cone_used=false;
  for(auto id:result.left_ids)rejected_cone_used|=!core.arc_evidence().at(id).passed;
  for(auto id:result.right_ids)rejected_cone_used|=!core.arc_evidence().at(id).passed;
  EXPECT_TRUE(rejected_cone_used);
}
TEST(ArcGate, RejectsInvalidConfiguration) {
  auto c=config();c["detector"]["arc_gate"]["min_points"]=4;
  EXPECT_THROW({rubber::Core core(c);},std::invalid_argument);
  c=config();c["detector"]["arc_gate"]["max_iterations"]=13;
  EXPECT_THROW({rubber::Core core(c);},std::invalid_argument);
}
} // namespace

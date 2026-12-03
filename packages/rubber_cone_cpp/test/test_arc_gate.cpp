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
  auto c=rubber::load_arc_gate_config(config()["detector"]["arc_gate"]);rubber::Path p;
  for(int i=0;i<5;++i) {
    double a=M_PI-.8+1.6*i/4.;p.push_back(rubber::V(1,0)+.04*rubber::V(std::cos(a),std::sin(a)));
  }
  EXPECT_TRUE(rubber::check_arc(p,c).passed);
  p.pop_back();EXPECT_FALSE(rubber::check_arc(p,c).passed);
  p.assign(8,rubber::V(1,0));EXPECT_FALSE(rubber::check_arc(p,c).passed);
}
TEST(ArcGate, ConfigurableThreeConeGateBlocksImmediatelyAndReopensWithoutTimer) {
  auto c=config();c["detector"]["arc_gate"]["min_cones"]=3;rubber::Core gated(c);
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
TEST(ArcGate, DefaultGateRequiresTwoAndClearsCachedPathBelowThreshold) {
  auto c=config();
  ASSERT_EQ(c["detector"]["arc_gate"]["min_cones"].as<int>(),2);
  auto allowed=scan_with_thinned_cones(2),one=scan_with_thinned_cones(3);
  // The closer positive-angle cone still has enough rays after thinning.
  // Remove it to leave one full arc and two sparse legacy candidates.
  const double removed_angle=std::atan2(.4,.6);
  for(size_t i=0;i<one.ranges.size();++i)
    if(std::abs(one.angle_min+i*one.angle_increment-removed_angle)<.09)
      one.ranges[i]=INFINITY;
  auto empty=one;std::fill(empty.ranges.begin(),empty.ranges.end(),INFINITY);
  rubber::Core core(c);
  const auto first=core.process(allowed,1000000000,rubber::Pose::Zero());
  ASSERT_EQ(core.arc_cone_count(),2u);ASSERT_GE(first.path.size(),2u);
  const auto blocked=core.process(one,1050000000,rubber::Pose::Zero());
  ASSERT_EQ(core.arc_cone_count(),1u);EXPECT_TRUE(blocked.path.empty());
  EXPECT_TRUE(blocked.left.empty());EXPECT_TRUE(blocked.right.empty());
  EXPECT_EQ(blocked.reason,"arc_gate_insufficient_cones");
  const auto zero=core.process(empty,1100000000,rubber::Pose::Zero());
  EXPECT_EQ(core.arc_cone_count(),0u);EXPECT_TRUE(zero.path.empty());
  const auto resumed=core.process(allowed,1150000000,rubber::Pose::Zero());
  ASSERT_EQ(core.arc_cone_count(),2u);ASSERT_GE(resumed.path.size(),2u);
  rubber::Core fresh(c);const auto expected=fresh.process(allowed,1150000000,rubber::Pose::Zero());
  ASSERT_EQ(resumed.path.size(),expected.path.size());
  for(size_t i=0;i<expected.path.size();++i)EXPECT_LT((resumed.path[i]-expected.path[i]).norm(),1e-9);
}
TEST(ArcGate, DefaultGateAlsoBlocksASingleArc) {
  auto scan=scan_with_thinned_cones(0);
  const double angle=std::atan2(-.4,.6);
  for(size_t i=0;i<scan.ranges.size();++i)
    if(std::abs(scan.angle_min+i*scan.angle_increment-angle)>.08)
      scan.ranges[i]=INFINITY;
  rubber::Core core(config());
  const auto result=core.process(scan,1000000000,rubber::Pose::Zero());
  ASSERT_EQ(core.arc_cone_count(),1u);ASSERT_EQ(core.detections().size(),1u);
  EXPECT_TRUE(result.path.empty());EXPECT_EQ(result.reason,"arc_gate_insufficient_cones");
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
  c=config();c["detector"]["arc_gate"]["min_cones"]=0;
  EXPECT_THROW({rubber::Core core(c);},std::invalid_argument);
}
TEST(StartupConfig, ProcessingAndResetAreIndependentOfSourceYaml) {
  const auto scan = scan_with_thinned_cones(1);
  rubber::Core expected(config());
  const auto reference = expected.process(scan, 1000000000, rubber::Pose::Zero());
  ASSERT_GE(reference.path.size(), 2u);
  std::unique_ptr<rubber::Core> snapshot;
  {
    auto yaml = config();
    snapshot = std::make_unique<rubber::Core>(yaml);
    // Source nodes can change and then die without affecting the startup snapshot.
    yaml["detector"]["max_range"] = .2;
    yaml["urinay"]["trajectory"] = YAML::Node();
  }
  for (int i = 0; i < 2; ++i) {
    snapshot->reset();
    const auto actual = snapshot->process(scan, 1000000000, rubber::Pose::Zero());
    ASSERT_EQ(actual.path.size(), reference.path.size());
    EXPECT_EQ(actual.reason, reference.reason);
    EXPECT_EQ(snapshot->detections().size(), 4u);
    EXPECT_EQ(snapshot->arc_cone_count(), 3u);
    for (size_t j = 0; j < reference.path.size(); ++j)
      EXPECT_EQ(actual.path[j], reference.path[j]);
  }
  // A newly constructed core must still honor a different YAML setting.
  auto changed = config();
  changed["detector"]["max_range"] = .2;
  rubber::Core reloaded(changed);
  const auto result = reloaded.process(scan, 1000000000, rubber::Pose::Zero());
  EXPECT_TRUE(reloaded.detections().empty());
  EXPECT_TRUE(result.path.empty());
  EXPECT_EQ(result.reason, "arc_gate_insufficient_cones");
}
TEST(StartupConfig, MissingAndDisabledArcGateNeedNoShapeSettings) {
  auto missing = config();
  missing["detector"].remove("arc_gate");
  auto disabled = config();
  disabled["detector"]["arc_gate"] = YAML::Load("{enabled: false}");
  rubber::Core without_gate(missing), disabled_gate(disabled);
  const auto scan = scan_with_thinned_cones(2);
  const auto a = without_gate.process(scan, 1000000000, rubber::Pose::Zero());
  const auto b = disabled_gate.process(scan, 1000000000, rubber::Pose::Zero());
  ASSERT_GE(a.path.size(), 2u);
  ASSERT_EQ(a.path.size(), b.path.size());
  EXPECT_EQ(a.reason, b.reason);
  EXPECT_TRUE(without_gate.arc_evidence().empty());
  EXPECT_TRUE(disabled_gate.arc_evidence().empty());
  for (size_t i = 0; i < a.path.size(); ++i)
    EXPECT_EQ(a.path[i], b.path[i]);
}
TEST(StartupConfig, InvalidScalarFailsBeforeAnyScanIsProcessed) {
  auto yaml = config();
  yaml["detector"]["min_range"] = "invalid-distance";
  EXPECT_THROW({rubber::Core core(yaml);}, YAML::BadConversion);
}
} // namespace

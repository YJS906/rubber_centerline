#include "core.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "usage: core_replay CONFIG < frames.jsonl\n";
    return 2;
  }
  rubber::Core core(YAML::LoadFile(argv[1]));
  std::string line;
  std::cout << std::setprecision(17);
  while (std::getline(std::cin, line))
    try {
      auto n = YAML::Load(line);
      if (n["reset"] && n["reset"].as<bool>())
        core.reset();
      auto s = n["scan"];
      rubber::Scan scan;
      for (auto v : s["ranges"])
        scan.ranges.push_back(v.IsNull() ? INFINITY : v.as<double>());
      scan.angle_min = s["angle_min"].as<double>();
      scan.angle_increment = s["angle_increment"].as<double>();
      scan.range_min = s["range_min"].as<double>();
      scan.range_max = s["range_max"].as<double>();
      auto p = n["pose"];
      auto start = std::chrono::steady_clock::now();
      auto out =
          core.process(scan, n["stamp"].as<int64_t>(),
                       rubber::Pose(p[0].as<double>(), p[1].as<double>(), p[2].as<double>()));
      double us =
          std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start)
              .count();
      std::cout << "{\"path\":[";
      for (size_t i = 0; i < out.path.size(); ++i) {
        if (i)
          std::cout << ',';
        std::cout << '[' << out.path[i].x() << ',' << out.path[i].y() << ']';
      }
      std::cout << "],\"detections\":[";
      for (size_t i = 0; i < core.detections().size(); ++i) {
        if (i)
          std::cout << ',';
        std::cout << '[' << core.detections()[i].x() << ',' << core.detections()[i].y() << ']';
      }
      std::cout << "],\"arc_cones\":" << core.arc_cone_count() << ",\"arc_pass\":[";
      for (size_t i = 0; i < core.arc_evidence().size(); ++i) {
        if (i) std::cout << ',';
        std::cout << (core.arc_evidence()[i].passed ? "true" : "false");
      }
      std::cout << "],\"reason\":\"" << out.reason << "\",\"microseconds\":" << us << "}\n";
    } catch (const std::exception &e) {
      std::cerr << e.what() << '\n';
      return 1;
    }
}

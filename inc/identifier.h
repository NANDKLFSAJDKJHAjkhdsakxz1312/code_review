#pragma once

#include <array>
#include <deque>
#include <vector>
#include <fstream>
#include <string>

namespace controller {

constexpr int JOINT_COUNTS = 7;
// const std::vector<double> v_max_vector = {{0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50}};
const std::vector<double>    v_max_vector    = {{0.10}};
const std::vector<double>    rad_max_vector  = {{1, 1, 1, 1, 1, 1, 1}};
static constexpr const char *csv_saving_path = "/home/pi/identify_data.csv";

struct CycleInfo {
  double end_time   = 0.0;
  double cycle_time = 0.0;
  double v_max      = 0.0;
};

class Identifier {
 public:
  Identifier(const std::array<bool, JOINT_COUNTS> joint_control_status, const bool csv_saving);

  ~Identifier() = default;

  void run();

 private:
  double computeVelocity(const double &time);

  void dataLog();

  std::deque<CycleInfo>                cycle_info_;
  const std::array<bool, JOINT_COUNTS> joint_control_status_;
  int                                  joint_idx_;
  double                               total_time_;
  bool                                 csv_saving_;
  std::ofstream                        file_;
};

}  // namespace controller
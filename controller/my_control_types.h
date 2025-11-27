#pragma once

#include <array>
#include <cstdint>

namespace controller {

enum class Frame { kJoint1, kJoint2, kJoint3, kJoint4, kJoint5, kJoint6, kJoint7, kFlange, kEndEffector, kStiffness };

struct ControlPDOs {
  std::array<int32_t *, 7> current_tau = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  std::array<int32_t *, 7> current_q   = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  std::array<int32_t *, 7> current_dq  = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};

  std::array<int32_t *, 7> target_tau = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  std::array<int32_t *, 7> target_q   = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  std::array<int32_t *, 7> target_dq  = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};

  bool valid_elbow = false;
};

}  // namespace controller

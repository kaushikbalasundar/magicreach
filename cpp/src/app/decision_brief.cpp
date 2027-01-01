#include "magicreach/app/decision_brief.hpp"

#include <iomanip>
#include <sstream>

namespace magicreach {

DecisionBrief buildDecisionBrief(
    const RobotMetadata& robot,
    const WorkspaceAnalysisResult& analysis,
    std::span<const ConfigCandidate> candidates) {
  const auto& m = analysis.metrics;
  DecisionBrief b;

  if (m.verdict == "optimal") b.decision = "GO";
  else if (m.verdict == "viable") b.decision = "CONDITIONAL";
  else b.decision = "NO-GO";

  std::ostringstream hl;
  hl << std::fixed << std::setprecision(1);
  if (analysis.target_grid.empty()) {
    const double pct =
        m.total_reachable_volume_liters > 1e-6
            ? std::min(100.0, (m.useful_volume_liters / m.total_reachable_volume_liters) * 100.0)
            : 0.0;
    if (b.decision == "GO") {
      hl << "Ready to deploy: " << robot.name << " yields " << m.useful_volume_liters
         << " L feasible workspace (" << pct << "% of max reach).";
    } else if (b.decision == "CONDITIONAL") {
      hl << "Partially viable: " << robot.name << " yields " << m.useful_volume_liters
         << " L feasible workspace (" << pct << "% of max reach).";
    } else {
      hl << "Blocked: " << robot.name << " has " << m.useful_volume_liters
         << " L feasible workspace under current constraints.";
    }
  } else if (b.decision == "GO") {
    hl << "Ready to deploy: " << robot.name << " covers " << m.target_coverage_pct << "% of the task cleanly.";
  } else if (b.decision == "CONDITIONAL") {
    hl << "Partially viable: " << robot.name << " covers " << m.target_coverage_pct << "% — a mount adjustment can optimize it.";
  } else {
    hl << "Blocked: " << robot.name << " covers only " << m.target_coverage_pct << "% under current constraints.";
  }
  b.headline = hl.str();

  b.diagnosis = m.bottlenecks.empty() ? "Workspace evaluated." : m.bottlenecks.front();
  b.top_action = "Proceed with current mount configuration or run Optimize to compare mounts and arms.";

  if (!candidates.empty() && candidates.front().delta_coverage_pct >= 5.0) {
    const auto& best = candidates.front();
    b.potential_gain_pct = best.delta_coverage_pct;
    std::ostringstream act;
    act << std::fixed << std::setprecision(1)
        << "Switch to \"" << best.title << "\" to raise coverage from "
        << m.target_coverage_pct << "% to " << best.target_coverage_pct
        << "% (+" << best.delta_coverage_pct << "%).";
    b.top_action = act.str();
  }

  std::ostringstream txt;
  txt << "[" << b.decision << "] " << b.headline << "\n"
      << "Why:    " << b.diagnosis << "\n"
      << "Action: " << b.top_action << "\n"
      << "Stats:  Useful=" << std::fixed << std::setprecision(1) << m.useful_volume_liters
      << " L | v_max=" << std::setprecision(2) << m.mean_max_linear_speed_ms
      << " m/s | w_max=" << std::setprecision(0) << m.mean_max_angular_speed_deg_s
      << " deg/s | Torque=" << std::setprecision(1) << m.max_torque_utilization_pct << "%";
  b.plain_text = txt.str();
  return b;
}

}  // namespace magicreach

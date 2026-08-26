#!/bin/bash

set -e

guardian_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
risk_tasks="${guardian_root}/tasks/risk"
action_tasks="${guardian_root}/tasks/action"
guardian_entry="${guardian_root}/safety_guardian.cc"
risk_evidence="${guardian_root}/common/risk/risk_evidence.h"
guardian_output="${guardian_root}/common/guardian/guardian_output.h"

if grep -REn --include='*.h' --include='*.cc' \
  '#include "common/action/|ActionCandidate|ActionType' "${risk_tasks}"; then
  echo "Risk Owner boundary violation: tasks/risk depends on Action types."
  exit 1
fi

if grep -En '#include "common/action/|ActionCandidate|action_candidates' \
  "${risk_evidence}"; then
  echo "Risk Owner boundary violation: RiskEvidence contains Action data."
  exit 1
fi

if grep -REn --include='*.h' --include='*.cc' \
  'mutable_risk_ledger|mutable_evidences' "${action_tasks}"; then
  echo "Action Owner boundary violation: tasks/action mutates RiskLedger."
  exit 1
fi

if grep -En \
  'brake_feasibility_evaluated|brake_feasible|required_deceleration_mps2|available_deceleration_mps2|brake_margin_mps2|effective_brake_distance_m|closing_speed_mps' \
  "${risk_evidence}"; then
  echo "Risk Owner boundary violation: RiskEvidence contains Action evaluation data."
  exit 1
fi

if grep -En 'ActionCandidate|selected_actions|common/action/action_candidate' \
  "${guardian_output}"; then
  echo "Output contract violation: GuardianOutput contains ActionCandidate data."
  exit 1
fi

if grep -En 'mutable_action_workspace|mutable_candidates' \
  "${guardian_entry}"; then
  echo "Output boundary violation: SafetyGuardian mutates ActionWorkspace."
  exit 1
fi

if grep -REn --include='*.h' --include='*.cc' \
  'std::vector<ActionCandidate>[[:space:]]+selected_actions' \
  "${guardian_root}/tasks/action" \
  "${guardian_root}/common/guardian" \
  "${guardian_root}/common/safety_codriver"; then
  echo "Action data ownership violation: business model copies selected actions."
  exit 1
fi

echo "safety_guardian owner boundary tests passed."

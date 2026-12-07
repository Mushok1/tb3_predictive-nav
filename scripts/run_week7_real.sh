#!/usr/bin/env bash
# Week 7 Real-Robot Trial Logger (interactive safety pause between each run).
# Usage:
#   bash scripts/run_week7_real.sh <controller: mppi|mppi_pred|dwb> <scenario: fixed|moving|both> [num_runs=10] [goals_yaml]
#
# Example (10 runs of MPPI + prediction on moving box):
#   bash scripts/run_week7_real.sh mppi_pred moving 10
set -euo pipefail

CTRL="${1:?Usage: $0 <mppi|mppi_pred|dwb> <fixed|moving|both> [num_runs=10] [goals_yaml]}"
SCEN="${2:?Usage: $0 <mppi|mppi_pred|dwb> <fixed|moving|both> [num_runs=10] [goals_yaml]}"
RUNS="${3:-10}"
GOALS="${4:-$HOME/turtlebot3_ws/src/tb3_predictive_nav/config/week2_real_goals.yaml}"

OUT_DIR="$HOME/turtlebot3_ws/src/tb3_predictive_nav/results/week7_real"
mkdir -p "$OUT_DIR"
OUT_CSV="$OUT_DIR/${CTRL}__${SCEN}.csv"

if [ ! -f "$GOALS" ]; then
    echo "NOTE: $GOALS not found — falling back to config/week2_sim_goals.yaml."
    echo "Create config/week2_real_goals.yaml with safe real-arena (x, y) goals before real trials!"
    GOALS="$HOME/turtlebot3_ws/src/tb3_predictive_nav/config/week2_sim_goals.yaml"
fi

echo "=== Real Robot Week 7 Logger ==="
echo "Controller: $CTRL | Scenario: $SCEN | Runs: $RUNS"
echo "Goals file: $GOALS"
echo "Output CSV: $OUT_CSV"
echo "SAFETY: Keep a spotter beside the Burger ready to stop it! Film every run."
echo ""

ros2 run tb3_predictive_nav goal_evaluator \
  --goals "$GOALS" \
  --num-trials "$RUNS" \
  --out "$OUT_CSV" \
  --interactive

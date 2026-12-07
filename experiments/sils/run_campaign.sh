#!/usr/bin/env bash
# Full SILS campaign: every condition as a batch of N runs with a fresh PX4 SITL per run.
# Usage (project root, host):  experiments/sils/run_campaign.sh [N]      (default N=5; ~130 min for N=5)
# Output: logs/sils/<batch>/, results/<batch>_*; a one-line status per batch in results/campaign_<date>.log
#
# Fixed-wing with wind uses --no-airspeed-in-flight: in PX4 v1.15 Gazebo SITL the simulated airspeed sensor does
# not include wind (see docs/sils_methodology.md), so TECS would control a wrong airspeed; the switch keeps the
# airspeed sensor for takeoff and disables its use once the aircraft is climbing (FW_USE_AIRSPD=0).
set -u
cd "$(dirname "$0")/../.."
N=${1:-5}
LOG=results/campaign_$(date +%Y%m%d_%H%M).log
mkdir -p results
Q=experiments/sils/scenarios/quad_square.json
F=experiments/sils/scenarios/fw_rectangle.json

run() {  # name, then run_batch.py arguments
    local name=$1; shift
    echo "=== $(date +%T) $name: $*" | tee -a "$LOG"
    python3 experiments/sils/run_batch.py --name "$name" "$@" > "results/${name}_console.txt" 2>&1
    echo "    exit=$? $(python3 -c "import json;d=json.load(open('results/${name}_aggregate.json'));print('completed', d.get('completed_runs'), 'of', d['requested_runs'], 'failures', d['failures'])" 2>&1)" | tee -a "$LOG"
}

run smoke_fw_mavros      --vehicle fixedwing --scenario $F -n 1 --link mavros
run quad_wind0           --vehicle quadrotor --scenario $Q -n "$N"
run quad_wind5E          --vehicle quadrotor --scenario $Q -n "$N" --wind 5 0 0
run quad_noise10         --vehicle quadrotor --scenario $Q -n "$N" --noise-scale 10
run fw_wind0             --vehicle fixedwing --scenario $F -n "$N"
run fw_inflight_wind5E   --vehicle fixedwing --scenario $F -n "$N" --wind 5 0 0 --no-airspeed-in-flight
run fw_inflight_noise10  --vehicle fixedwing --scenario $F -n "$N" --noise-scale 10 --no-airspeed-in-flight
run fw_mavros            --vehicle fixedwing --scenario $F -n "$N" --link mavros
# added 2026-12-07 (run separately that night, same commands):
run quad_sih             --vehicle quadrotor --scenario $Q -n "$N" --sim sih   # SILS-SIH baseline for HILS-SIH
run fw_inflight_wind0    --vehicle fixedwing --scenario $F -n "$N" --no-airspeed-in-flight  # control for the two above
run fw_sih               --vehicle fixedwing --scenario $F -n "$N" --sim sih   # with SIH_FW_OUTPUT_FIX (run_batch.py)
run quad_wind5E_baro     --vehicle quadrotor --scenario $Q -n "$N" --wind 5 0 0 --param EKF2_HGT_REF=0  # landing follow-up
echo "=== $(date +%T) campaign done" | tee -a "$LOG"

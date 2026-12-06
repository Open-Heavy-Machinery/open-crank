#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# open-crank.dbc agrees with open-crank's encoders (tools/check_dbc.py), and
# the check can fail: each mutation of the DBC below must be caught.
#
# Usage: tools/check_dbc.sh <build-dir>   (needs oc-dbc-vectors built, and
#        cantools: pip install -r tools/requirements-dbc.txt)
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
BUILD=${1:?usage: tools/check_dbc.sh <build-dir>}
VECTORS="$BUILD/tests/oc-dbc-vectors"
DBC="$ROOT/open-crank.dbc"
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

"$VECTORS" > "$WORK/vectors.txt"
python3 "$ROOT/tools/check_dbc.py" "$DBC" < "$WORK/vectors.txt"

problems=0
# mutate <description> <sed expression>
mutate() {
    sed "$2" "$DBC" > "$WORK/mutant.dbc"
    if cmp -s "$WORK/mutant.dbc" "$DBC"; then
        echo "STALE     $1  (pattern not found in open-crank.dbc)"
        problems=$((problems + 1))
    elif python3 "$ROOT/tools/check_dbc.py" "$WORK/mutant.dbc" < "$WORK/vectors.txt" > "$WORK/out.txt"; then
        echo "SURVIVED  $1"
        problems=$((problems + 1))
    else
        echo "killed    $1  [$(grep -m1 MISMATCH "$WORK/out.txt" | cut -c11-90)]"
    fi
}

mutate "EEC1 engine speed with the wrong scale" 's/EngineSpeed : 24|16@1+ (0.125,0)/EngineSpeed : 24|16@1+ (0.25,0)/'
mutate "TSC1 checksum overlapping the counter" 's/MessageChecksum : 60|4/MessageChecksum : 56|4/'
mutate "EFL/P1 oil pressure in the wrong byte" 's/EngineOilPressure : 24|8/EngineOilPressure : 16|8/'
mutate "ET1 coolant with the wrong offset" 's/ (1,-40) / (1,-50) /'
mutate "EFL/P1 period not the bench's" 's/BA_ "GenMsgCycleTime" BO_ 2566844160 500;/BA_ "GenMsgCycleTime" BO_ 2566844160 100;/'
mutate "the controller's DM1 period not the controller's" 's/BA_ "GenMsgCycleTime" BO_ 2566834727 1000;/BA_ "GenMsgCycleTime" BO_ 2566834727 500;/'
mutate "the controller's DM1 missing" '/^BO_ 2566834727 DM1_MC/,/^$/d'
mutate "OC_OPERATOR loses the hoist lever" '/SG_ HoistLever/d'
mutate "EEC1 engine speed with the wrong SPN" 's/BA_ "SPN" SG_ 2364539904 EngineSpeed 190;/BA_ "SPN" SG_ 2364539904 EngineSpeed 191;/'
mutate "ET1 coolant without its SPN" '/BA_ "SPN" SG_ 2566843904 EngineCoolantTemperature/d'
mutate "not marked as J1939" 's/BA_ "ProtocolType" "J1939";//'
mutate "Address Claimed's manufacturer code one bit off" 's/SG_ ManufacturerCode : 21|11@1+/SG_ ManufacturerCode : 22|11@1+/'
mutate "Address Claimed's arbitrary-address bit in the reserved bit" 's/SG_ ArbitraryAddressCapable : 63|1@1+/SG_ ArbitraryAddressCapable : 48|1@1+/'
mutate "the Request's PGN one byte short" 's/SG_ RequestedPGN : 0|24@1+/SG_ RequestedPGN : 0|16@1+/'
mutate "OC_ME_TELEGRAPH's speed order without its offset" 's/SG_ SpeedOrder : 0|16@1+ (0.01,-320)/SG_ SpeedOrder : 0|16@1+ (0.01,0)/'
mutate "OC_ME_STATUS's shutdown flag in the slowdown's bits" 's/SG_ Shutdown : 40|2@1+/SG_ Shutdown : 42|2@1+/'
mutate "OC_ME_TELEGRAPH period not the controller's" 's/BA_ "GenMsgCycleTime" BO_ 2365534247 100;/BA_ "GenMsgCycleTime" BO_ 2365534247 50;/'
mutate "OC_ME_STATUS period not the engine's" 's/BA_ "GenMsgCycleTime" BO_ 2365534464 100;/BA_ "GenMsgCycleTime" BO_ 2365534464 50;/'
mutate "OC_ME_BRIDGE's lever with the wrong scale" 's/SG_ LeverOrder : 0|16@1+ (0.01,-320)/SG_ LeverOrder : 0|16@1+ (0.1,-320)/'
mutate "OC_EP_BREAKER's generator 2 order in the shed order's byte" 's/SG_ Gen2BreakerOrder : 2|2@1+/SG_ Gen2BreakerOrder : 10|2@1+/'
mutate "OC_EP_BREAKER's set 3 order in the unused byte 3" 's/SG_ Set3Order : 20|2@1+/SG_ Set3Order : 26|2@1+/'
mutate "OC_EP_STATUS's load without its offset" 's/SG_ Load : 32|16@1+ (0.5,-16000)/SG_ Load : 32|16@1+ (0.5,0)/'
mutate "OC_EP_STATUS's overload flag in the shed flag's bits" 's/SG_ Overload : 28|2@1+/SG_ Overload : 30|2@1+/'
mutate "OC_EP_GEN's slip with the wrong scale" 's/SG_ Slip : 24|16@1+ (0.001,-32)/SG_ Slip : 24|16@1+ (0.01,-32)/'
mutate "OC_EP_GEN's phase angle without its offset" 's/SG_ PhaseAngle : 40|16@1+ (0.01,-180)/SG_ PhaseAngle : 40|16@1+ (0.01,0)/'
mutate "OC_EP_STATUS period not the switchboard's" 's/BA_ "GenMsgCycleTime" BO_ 2365538640 100;/BA_ "GenMsgCycleTime" BO_ 2365538640 1000;/'
mutate "OC_EP_GEN period not the switchboard's" 's/BA_ "GenMsgCycleTime" BO_ 2365538896 100;/BA_ "GenMsgCycleTime" BO_ 2365538896 50;/'
mutate "OC_CRANE_LEVERS's slew lever in the telescope's bits" 's/SG_ SlewLever : 48|16@1+/SG_ SlewLever : 32|16@1+/'
mutate "OC_CRANE_VALVES's luff spool one bit off" 's/SG_ LuffSpool : 12|12@1+/SG_ LuffSpool : 13|12@1+/'
mutate "OC_CRANE_VALVES's spools without their offset" 's/SG_ HoistSpool : 0|12@1+ (0.05,-100)/SG_ HoistSpool : 0|12@1+ (0.05,0)/'
mutate "OC_CRANE_SENSORS's luff angle with the wrong scale" 's/SG_ LuffAngle : 16|12@1+ (0.025,-5)/SG_ LuffAngle : 16|12@1+ (0.25,-5)/'
mutate "OC_CRANE_SENSORS's cylinder pressure in 8 bits" 's/SG_ LuffCylinderPressure : 52|12@1+/SG_ LuffCylinderPressure : 52|8@1+/'
mutate "OC_CRANE_VALVES period not the controller's" 's/BA_ "GenMsgCycleTime" BO_ 2365542695 10;/BA_ "GenMsgCycleTime" BO_ 2365542695 20;/'

echo
[[ $problems -eq 0 ]] && echo "DBC mutations: all killed" || { echo "DBC mutations: $problems problems"; exit 1; }

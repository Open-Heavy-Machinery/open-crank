# open-crank's embedded control API

This reference covers the headers that [docs/api.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/main/docs/api.md) declares as open-crank's public API, kept under Semantic Versioning from 1.0.0. It is generated from the headers' own comments by Doxygen, and CI fails if a symbol there has none.

**The codec** (`portable/j1939/`):

| Header | What it holds |
|---|---|
| `j1939.h` | `J1939Frame`, identifiers, TSC1, EEC1, ET1, EFL/P1 |
| `j1939_81.h` | NAME, Address Claimed, Cannot Claim, Request (J1939-81) |
| `j1939_diag.h` | DM1, and receiving a DM1 that comes as a BAM (J1939-21) |
| `oc_msgs.h` | OC_OPERATOR, OC_PUMP_CMD and the bench's addresses |
| `oc_crane_msgs.h` | the crane's levers, valves and sensors (the controller's side) |
| `oc_ep_msgs.h` | the electrical plant's breakers, status and generators |
| `oc_me_msgs.h` | the two-stroke's telegraph, status and bridge lever |
| `version.h` | open-crank's version |

**The four reference units:**

| Header | Unit |
|---|---|
| `machine_ctrl.h` | the machine controller |
| `ecu.h` | the engine ECU (Level 2): its wheel and its governor |
| `pms_ctrl.h` | the power management system |
| `propulsion_ctrl.h` | the propulsion controller |

**Not in this reference, on purpose:** the contexts' fields (`McCtx`, `EcuCtx`, `EcuWheel`, `PmsCtx`, `PcCtx`, and `EcuArmPoint`, `PmsSet` inside them). They are declared only so that a context can be allocated statically, and may change in any version. Read a unit's state through what it sends and through its functions.

What each unit sends and reads on the bus is in [bus-interface.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/main/docs/bus-interface.md), what it guarantees in [safety.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/main/docs/safety.md), where each default parameter comes from in [parameters.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/main/docs/parameters.md), and how to put a unit on a board in [porting.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/main/docs/porting.md).

Generate this reference with `tools/api_docs.sh`.

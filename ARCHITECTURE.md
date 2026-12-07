# Architecture

This document explains how open-crank is structured and, for each decision, *why*. Where a decision departs from the earlier README or the first vertical-slice branch, it says so. The interfaces described here are what v0.1 implements; they are not frozen.

## 1. Goals the architecture must serve

1. **The same control source runs on a laptop, in an emulator and on a real board.** This is the reason the project exists. Everything below follows from it.
2. **The plant answers back honestly.** It is physics. It does not secretly help the controller under test.
3. **SIL/HIL parity.** The plant core never knows whether it runs in CI or on an FPGA rig.
4. **Determinism where it matters, and only there.** Tests must be repeatable bit for bit; only the HIL path needs hard real time.
5. **A solo maintainer can keep it in their head.** Small number of modules, narrow interfaces, nothing speculative.

## 2. System overview

Two kinds of device under test (DUT) can face the plant. Level 1 milestones: v0.1–v0.3, v0.5–v0.7, Track R. Level 2: v0.4. Both at once, one governing the other: v0.8–v1.0 *(planned)*.

```mermaid
flowchart LR
    subgraph DUT["Device under test"]
        MC["Level 1: machine controller"]
        EF["Level 2: engine ECU firmware (v0.4)"]
    end
    subgraph SIM["sim/ (host): the bench"]
        OP["operator panel"]
        ECU["engine_ecu (simulated)"]
        PLANT["plant core"]
        PUMP["hydraulic pump"]
    end
    MC <-->|"J1939: TSC1 in; EEC1, ET1, EFL/P1 out"| ECU
    OP -->|"OC_OPERATOR"| MC
    MC -->|"OC_PUMP_CMD"| PUMP
    ECU -->|"fuel, starter"| PLANT
    PUMP -->|"load torque"| PLANT
    PLANT -->|"speed"| ECU
    EF <-->|"crank / cam, sensors, actuators"| PLANT
```

**Why two levels.** In a real engine, the *engine's own ECU* speaks J1939 and the machine's controller talks to it. The first draft let the plant publish J1939 directly and let the "ECU under test" command throttle over CAN, which no real machine does. That blurred who is under test and made a Level 2 future impossible. Making the levels explicit fixes the meaning of every message and shows where the plant ends and the controller begins.

**Why Level 1 first.** EMS and PMS are supervisory controllers, so Level 1 matches the stated use case. It needs only a CAN bus, so it works with `vcan` and no special hardware, and it is where the learning value is cheapest.

**Why the controller drives the pump.** On a real crane the machine controller sits between the operator's lever and the hydraulic pump, and that is where energy-management work happens (power limiting, anti-stall). If the scenario drove the pump directly, the controller under test could never influence its own load. In v0.1 the reference controller passes the lever through and zeroes it outside RUN; the path exists so that better strategies can be developed against it.

## 3. The three zones and the dependency rule

```mermaid
flowchart LR
    P["portable/"]
    S["sim/"]
    F["platforms/"]
    T["external/open-tick<br/>(git submodule)"]
    S --> P
    F --> P
    F --> S
    S --> T
    F --> T
```

| Zone | Contains | May depend on | Must not contain |
|---|---|---|---|
| `portable/` | J1939 codec, bench messages, machine-controller logic, the Level 2 engine-ECU logic (v0.4) | nothing but `<stdint.h>`, `<stdbool.h>`, `<stddef.h>` | `printf`, `malloc`, files, sockets, OS calls, the plant, `double`, open-tick |
| `sim/` | plant physics, plants, loads, simulated engine ECU, bench, signals, trace columns, J1939 ↔ open-tick frames | `portable/`, open-tick's core, the C standard library | sockets, a specific OS, firmware HALs |
| `platforms/` | host runner, SIL programs, the STM32G4 reference board's firmware (and its `USER CODE` zones for CubeIDE); (later) Renode glue, FPGA glue | `portable/`, `sim/`, open-tick (core and host) | control logic, physics |

**The rule: dependencies point one way, and `portable/` depends on nothing else in the repo.**

**open-tick** ([`external/open-tick`](https://github.com/Open-Heavy-Machinery/open-tick), a git submodule) is the family's machine-independent core: simulated time, scenarios, the scenario player, CAN frames and queues, the trace writer, the pacer, the SocketCAN bridge and the acceptance oracle. open-crank brings the engine. `portable/` never uses open-tick, because firmware must not depend on a host library. `tools/check_portable.sh` already fails on any include from outside `portable/`.

**Why.** Without a hard rule, the reference controller drifts into a Linux program: it picks up `printf`, `atof`, sockets and `double` math, and then it cannot be compiled for the STM32 or run in Renode. That is exactly what happened in the first slice, where the "reference firmware" was a Linux process. A folder boundary plus an enforced rule costs almost no code and protects goal 1.

**Enforcement (CI, not promises): [`tools/check_portable.sh`](tools/check_portable.sh).**

1. `portable/` builds on its own (`portable/CMakeLists.txt`) for Cortex-M4F with [`cmake/arm-none-eabi.cmake`](cmake/arm-none-eabi.cmake): `-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -ffreestanding`, `-Wconversion -Wdouble-promotion` as errors, in Debug and MinSizeRel.
2. Its objects, linked together, may need only `memcpy`, `memmove`, `memset` and `memcmp` from outside. GCC requires those four from every freestanding environment (it emits calls to them for struct copies), so forbidding them would only produce false alarms. Anything else fails, in particular `__aeabi_d*` helpers, which mean a `double` operation emulated in software.
3. Every `#include` in `portable/` names one of the three allowed standard headers or a header inside `portable/`.

**Numeric choices.** `sim/` uses `double`: it is host code and precision is free. `portable/` uses `float`: the STM32G431 has a single-precision FPU, and `double` there is emulated in software and slow. The two are bridged at the boundary (the codec takes physical values as `float`). The whole tree is ISO C11 without GNU extensions, which among other things stops GCC from silently fusing multiply-adds, so host and target results differ only for real reasons.

## 3a. Core, reference and community

The project has three layers:

| Layer | What it is |
|---|---|
| **Shared core** | plants, bench, bus contract, scenarios, fault injection, SIL |
| **Optional reference** | a cheap board with its bill of materials, a guide and example firmware |
| **Community** | everyone's own firmware, on any board, RTOS or language |

Practising critical-firmware techniques is split between the core and the reference:

- What can be checked **over the bus** comes from open-crank, as an acceptance suite for any device under test (v0.2.1).
- What can only be checked **inside the firmware** is shown by the reference firmware (v0.1.x, v0.2): MISRA-oriented checks, stack usage, and the worst observed execution time (measured with the DWT cycle counter; not a proven bound).

## 4. Modules

### 4.1 Plant core (`sim/core`, `sim/plants`)

Physics only. Two dynamic states (crankshaft speed and air-path boost) plus placeholder coolant and oil states:

```
J * dω/dt     = T_ind - T_fric - T_load + T_starter
T_ind         = min(fuel, air) * (T_fl_brake(n) + T_fric(n))      (0 on a stationary shaft)
air           = boost_floor + (1 - boost_floor) * boost
dboost/dt     = (min(fuel, air) - boost) / boost_tau
T_fric        = c0 + c1 * n           (static, up to c0, at standstill)
T_starter     = T_stall * (1 - n / n_no_load)   while engaged, 0 above n_no_load
```

Contract:

```c
typedef struct {
    double fuel_pct;        /* 0..100 % of full-load fuelling, clamped by the plant */
    double load_torque_nm;  /* resistive torque; negative values drive the engine */
    bool   starter_engaged; /* decided outside the plant */
} PlantInputs;

void plant_step(PlantState *s, const PlantParams *p, const PlantInputs *in, double dt);
```

Rules: no I/O, no clock, no allocation, no global state, fixed step. Same inputs give the same outputs, bit for bit.

**Why physics only.** The first slice put an idle governor inside the plant's torque function, so the engine started itself from 0 rpm with no fuel and no starter (it reached about 700 rpm in 2 s). A real engine does not do that, and a hidden governor makes it impossible to tell whether the controller under test or the plant kept the engine alive. The plant must respond; an ECU must decide. For the same reason the starter is now engaged from outside: the first slice's plant dropped it at a hard-coded 400 rpm.

**Why the table is brake torque.** Datasheets give full-load **brake** torque. The first slice treated that table as combustion torque and subtracted friction again, so the engine delivered about 207 kW instead of the class's ~240 kW. Now indicated torque is built as brake plus friction, and a test checks that full fuel gives the table back. The governor break-off region (2200 rpm → 300 Nm) was removed from the physics: the governed ceiling belongs to the ECU.

**Why a second state.** One state already produces droop, recovery, overshoot and stall, but without the turbocharger an engine accepts a load step instantly. That makes the "load step" scenario too easy to pass and leaves nothing for anti-stall logic to work against. The air-path state costs a few lines. Because the turbo spools on burnt fuel, the effective load-acceptance time constant from zero boost is `boost_tau / boost_floor` (about 2.7 s for `d936la6`).

**Why mean-value.** Cycle-resolved combustion is out of scope (see the README's non-goals). Every number needs provenance: [`docs/parameters.md`](docs/parameters.md).

**Level 2 (`sim/l2`, v0.4).** The same plant, stepped every 1 ms, with a crank angle and fuel from the device under test's injector pulses instead of the simulated ECU (`plant_l2.h`):
- **The angle is the bridge's.** open-tick's bridge turns the crank and cam from a 48-bit phase accumulator, 2⁴⁸ = 720°, that gains the step's `crank_phase_inc` every tick of its 27 MHz clock ([bridge-protocol.md](https://github.com/Open-Heavy-Machinery/open-tick/blob/v0.4.0-beta.1/docs/bridge-protocol.md) §3.2). The plant keeps the same accumulator with the same quantised increment (`otk_bridge_phase_inc()`), so its angle equals the bridge's tick for tick, from a freshly loaded bitstream. A capture's start tick gives the exact angle of the injection.
- **Fuel by cylinder.** A linear injector model turns a pulse's width into fuel. An injection counts for a cylinder when it begins inside that cylinder's window around its compression TDC and arrives on that cylinder's channel; each cylinder keeps the fuel of its last counted injection, and a window that closes without one is a misfire, which drops it to zero. The mean of the six goes into `plant_step()` unchanged. A wrong phase (360° off) or a crossed channel therefore burns nothing, and the engine does not run.
- **Late captures.** On a hard run a capture reaches the plant H steps of look-ahead plus a round trip after it happened (the DUT-to-plant delay, [bridge-protocol.md](https://github.com/Open-Heavy-Machinery/open-tick/blob/v0.4.0-beta.1/docs/bridge-protocol.md#2-look-ahead) §2). The plant keeps the last 256 steps, places each capture by its own tick, and judges a window only after `capture_delay_steps`.
- **Why mean-value still.** With that dead time, per-cylinder torque would land in the next cylinder's interval: it would not be faithful. Mean speed control is (bridge-protocol.md §2).
- The wheel, the windows and the injector model are in [`docs/parameters.md`](docs/parameters.md).
- **The in-memory Level 2 loop** (`l2_loop.h`, `open-crank-l2-run`) runs the plant with the reference ECU's logic through a model of the bridge's edges and captures, with the HSI's bias and the DUT-to-plant delay; its scenarios and criteria are in [`docs/acceptance.md`](docs/acceptance.md#level-2-the-engine-ecu-v04). The engine-ECU firmware runs on the board (`platforms/stm32g4/ecu/`, §4.7). **The hard-run runner** (`open-crank-hil`, §4.7) is the same loop with an external ECU (`oc_l2_loop_init_external()`): the plant, the pump and the controller on the host, one step per 1 ms through open-tick's hard loop; the board's injections come back as the bridge's captures, its EEC1 over CAN, and the controller's TSC1 goes out on the bridge's clock. The machine side and the observables are the same code in both, so the criteria are the same. The DUT-to-plant delay a capture can have on the BL616 link is (H + 1) steps, two forwarding cycles and a round trip (open-tick `otk_hard_dut_to_plant_ns()`, 31.2 ms; 29–30 ms measured), and the in-memory loop models it as 30 steps.

### 4.2 Loads (`sim/loads`)

A load is a torque source: `torque = f(command, environment, rpm, dt)`. v0.1 ships a load-sensing variable-displacement hoist pump: the machine controller commands displacement (flow), the load on the hook sets pressure, and

```
T = ratio * Vg_max * displacement * p / (2 * pi * eta_hm)
```

With no function active the pump destrokes to a small standby displacement and holds standby pressure, so its idle torque is small (the first slice held full displacement at standby, about 50 Nm at idle).

**Why a separate module.** Nothing in the core may assume a particular load. Keeping loads outside the plant is how the 2-stroke marine engine will reuse the same core with a propeller instead of a pump.

### 4.2b Electrical plant (`sim/elec`, v0.7)

The main switchboard of the machine `power`: one bus fed by up to four generator sets, each through its breaker, and the loads on it (`opencrank/elec.h`). Mean-value and active power only: the voltage regulators are taken as ideal, so there is no voltage and no reactive power ([ROADMAP](ROADMAP.md) v0.7, not in scope).
- **Coupling.** Each closed generator is held to the bus by a linearised synchronising power and a damping power, `P_i = P_s·(θ_i − θ_b) + P_d·(ω_i − ω_b)/ω_n`. The bus speed is the mean of the closed sets' speeds, and the bus angle is the one at which their powers add up to the load. So a set alone carries the whole load, and several share it as their governors' droop decides. The power becomes a torque on each set's engine through the generator's efficiency.
- **Integration.** The angles move first, from the speeds before the step; the powers follow from the new angles; then the engines' physics moves their speeds. That is a symplectic Euler step: with the profile `msb`, two sets swing at 3.2 Hz, and at 10 ms the undamped swing neither grows nor decays (`tests/test_elec.c`).
- **Breakers.** An order to close is checked at once. Onto a live bus it needs the slip and the phase angle within the synchronism window; onto a dead bus it needs the set near rated frequency, with no other set already closing. A refused order is reported (`REFUSED`); an accepted one closes after the breaker's closing time.
- **Protections.** Reverse power opens a breaker after its delay. A set more than 90 electrical degrees from the bus has slipped a pole, which the linear model cannot represent, so its breaker opens at once (`POLE_SLIP`): a limit of the model, not a protection relay. Overload is reported as soon as the load passes the closed sets' rating; above its setting (`overload_pct`) for its delay (`overload_ms`), the most loaded set's breaker opens (`OVERLOAD`, v0.7 step 3). Shedding before that is the PMS's job.
- **Load.** Essential and non-essential, each at rated frequency, scaled by the frequency (`load_freq_factor`); `shed` drops the non-essential part.

### 4.2c Crane plant (`sim/crane`, v0.9)

The superstructure of the machine `crane`: a telescopic boom, its hook and four movements fed by one load-sensing pump (`opencrank/crane.h`). Kinematics and hydraulics only, mean-value: no hook sway, no boom deflection, no outriggers and no tipping model ([ROADMAP](ROADMAP.md) v0.9, not in scope).
- **Four joints from a fixed base.** Slew about the vertical axis with an inertia; luffing about the boom's pivot; the boom's length as one prismatic joint; the rope paid out from the boom's head on its reeving. The radius, the hook's height and the load moment's utilisation against the crane's load chart are derived. The hook is a point mass hanging straight down, and a hook on the ground loads nothing. The end stops are clamped and nothing judges them.
- **One pump for four movements.** Each movement asks for its spool command times its full-speed flow, and its displacement turns flow into speed and load into pressure (the hook's weight over the falls; the moment about the pivot; the weight along the boom plus friction; the slewing torque). The pump holds the highest load pressure plus its margin, capped by relief, and its torque goes to engine A. When it delivers less flow than asked for, every movement slows by the same factor: the plant's saturation, before the controller shares anything. A movement that would need more than relief to raise its load stalls. Lowering is an overrunning load on a brake valve, at a low pressure.
- **Sized from published figures.** The speeds and limits are the LTM 1130-5.1's; the displacements, masses and the load chart are Estimates, each checked in `tests/test_crane.c` against what the model can reach ([docs/parameters.md](docs/parameters.md), `boom60`).

**Why kinematics behind the load port, and not a picture.** Each movement at its published speed with a load asks for a large share of the engine (ROADMAP v0.9): the crane is a load that the engine, the controller's anti-stall and its flow sharing must handle, and the poses are what open-rig draws.

### 4.3 Simulated engine ECU (`sim/engine_ecu`)

The engine-side brain:

- starter control: cranks while START is held, releases above the running speed, gives up after a time limit
- no fuel below the speed at which it can synchronise
- low-idle governor, and a PI speed governor with anti-windup driven by external speed requests, clamped to the governed range
- optional droop (`droop_pct`, 0 = isochronous), needed for generator-set load sharing in v0.7
- stale requests ignored: after a timeout the engine returns on its own to its fallback speed (`fallback_rpm`, clamped to the governed range): low idle on every engine but the generator set `aux4s`, whose fallback is its rated speed (v0.7), so that a lost TSC1 does not drop the bus
- overspeed trip, latched until the engine has stopped
- stall detection
- it reports who controls its speed (J1939 SPN 1483)

States: `OFF` (key off) → `STOPPED` → `CRANKING` → `RUNNING`, and back to `STOPPED` on stall or after a trip.

It lives in `sim/` (host code, `double`), not in `portable/`, because in Level 1 it is part of the *simulated world*, not the device under test. It knows nothing about J1939 frames: the bench decodes TSC1 and hands it an `EngineEcuRequest`. It keeps its own millisecond time, advanced only by its step function.

**Why it exists as its own module.** It is what lets the plant stay pure and the controller under test talk standard J1939. In Level 2 this module is bypassed (the user's firmware replaces it) and the plant receives fuel commands directly through the I/O backend.

**Implemented override modes:** speed control. Torque control and speed/torque limits are treated as "override disabled" (low idle) until they are implemented, and this is documented rather than silently approximated.

### 4.4 J1939 codec and bench messages (`portable/j1939`)

Encode and decode of the v0.1 message set into small structs with `float` physical values. Identifiers are composed and parsed by PGN and destination, not compared as fixed numbers. Encoders saturate (out-of-range values clamp; they never wrap, and NaN maps low); decoders reject frames of the wrong PGN or length and report "not available" and error values as invalid.

| Message | PGN | Direction (seen from the engine) | Rate | Content |
|---|---|---|---|---|
| TSC1 | 0 | in | 10 ms while overriding | override mode (SPN 695), requested speed (SPN 898), requested torque (SPN 518) |
| EEC1 | 61444 | out | 10 ms | torque mode (SPN 899), demand and actual percent torque (SPN 512, 513), engine speed (SPN 190), controlling address (SPN 1483) |
| ET1 | 65262 | out | 1000 ms | coolant temperature (SPN 110) |
| EFL/P1 | 65263 | out | 500 ms | oil pressure (SPN 100) |

Two **bench messages**, which are *not* J1939, use J1939 framing in the Proprietary B range:

| Message | PGN | From | Rate | Content |
|---|---|---|---|---|
| OC_OPERATOR | 65312 (`0xFF20`) | bench, `0xFC` | 20 ms | hand-throttle target speed, hoist lever, fault-reset button |
| OC_PUMP_CMD | 65313 (`0xFF21`) | machine controller | 10 ms | pump displacement command |

Addresses: engine `0x00`, machine controller `0x27`, bench `0xFC`. The first slice used `0x03` for the controller, which is the preferred address of Transmission #1. Byte layouts, timing and engine behaviour are specified in [`docs/bus-interface.md`](docs/bus-interface.md). **These layouts are derived from public sources and must be verified against your copy of J1939-71.** The repo ships no spec text.

**Why four PGNs, not six.** The first README promised "six PGNs" without naming them. A number picked in advance is not a requirement; each message is added when a scenario or test needs it.

**Why TSC1 means what the standard says.** The first slice sent a throttle percentage in the byte that carries requested speed, while declaring "speed control" mode. A real engine would have read about 8000 rpm, which falls in the reserved range. That works only against its own simulator and teaches the wrong protocol.

**Why bench messages.** In Level 1 the device under test only sees the bus. If operator inputs came from a command line or a file, a controller on a real board (v0.2) would have no way to receive them. Over CAN, the same controller works unchanged on a laptop, in Renode and on hardware. They are named `OC_*` and documented as project-specific so nobody mistakes them for J1939.

**TSC1 message counter and checksum** (SPN 4206/4207, since v0.3.1): `j1939_tsc1_checksum()` implements J1939-71's formula. The encoder writes byte 7 from `J1939Tsc1.message_counter`, and the decoder fills `message_counter` and `checksum_valid`. The controller counts; the simulated engine checks.

**DM1 and BAM** (since v0.3.1). In `portable/`, `opencrank/j1939_diag.h` has `j1939_encode_dm1()` and `j1939_decode_dm1()` (lamps and DTCs, J1939-73) and the BAM receiver `J1939BamRx` (J1939-21: sequence checked, T1 750 ms, one message per sender at a time). The BAM sender, `j1939_bam_encode()`, is in `sim/engine_ecu` (`opencrank/j1939_diag_tx.h`), because only the simulated engine sends a DM1 longer than one frame. The controller reads DM1, also as a BAM, and sends its own, always in one frame ([bus-interface.md](docs/bus-interface.md)). Not implemented: the connection-mode transport (RTS/CTS).

**J1939-81 network management** (v0.5, codec only). `opencrank/j1939_81.h` has:
- the 64-bit NAME's fields, packed and unpacked (`j1939_name_pack()`, `j1939_name_unpack()`);
- Address Claimed (PGN 60928) and Cannot Claim (the same PGN from `0xFE`);
- the Request (PGN 59904) for Address Claimed;
- the arbitration rule: the lower NAME wins (`j1939_name_wins()`).

The codec decides nothing. When a node claims, and what it does after losing, belongs to the simulated engines (`sim/runtime/src/engine_four_stroke.c`) and the reference controller (§4.5). Layouts and values come from public sources (the Linux kernel's J1939 stack, AgIsoStack++), cited value by value in [bus-interface.md](docs/bus-interface.md) "Address claiming", with what is still unverified.

### 4.5 Machine-controller core (`portable/machine_ctrl`)

The reference Level 1 controller. It is plain C with no I/O: the platform feeds it every received frame and calls `mc_step()` every 10 ms; it returns the frames to send.

```
WAIT_ENGINE --(valid EEC1, speed >= running for run_confirm)--> RUN
RUN --(EEC1 timeout | overspeed | stall | override not honoured)--> FAULT
FAULT --(fault-reset button press, or mc_clear_fault())--> WAIT_ENGINE
```

In RUN it asks the engine for the operator's target speed through TSC1 (speed control, slew-limited) and passes the hoist lever to the pump. Outside RUN it releases the override (TSC1 mode "disabled"), so the engine returns to its own idle governor, and commands zero displacement. Time is a wrap-safe millisecond counter supplied by the caller.

**Why it checks SPN 1483.** Sending TSC1 is not the same as being in control: the frames can be lost, or the engine can refuse the override. Without the check, a controller would keep "running" a machine it no longer controls. The check also catches the loss of the speed command from the controller's side.

**Address claiming (v0.5, `McParams.address_claiming`).** Off in `MC_DEFAULT_PARAMS`: the controller commands `engine_address`, as the machine `single` expects. On, it claims `0x27` at its first step and waits 250 ms, and **its engine is whoever last claimed an address with its engine's NAME**. Without one, the engine is "unbound": nothing from any address counts as its engine's, and it sends no TSC1 at all, because there is nothing to address. In RUN that is a fault (`ENGINE_ADDRESS_LOST`). Losing `0x27` to a lower NAME silences it until it is restarted (`OWN_ADDRESS_LOST`). Why by NAME and not by address: on a machine with two engines, an address says only who holds it now. When engine B takes `0x00` (`twin_conflict_b_wins`), a controller that followed the address would command the wrong engine without knowing it. The platform chooses the configuration by machine: `oc_loop_mc_params()` in memory, `open-crank-mc --claim` on `vcan`, the firmware `oc-stm32g4-demo-claim` on the board.

**The crane (v0.9, `McParams.crane`).** On the machine `crane` the controller reads the operator's four lever axes (OC_CRANE_LEVERS) and the crane's sensors (OC_CRANE_SENSORS), and sends four spool commands with its load moment limiter's state (OC_CRANE_VALVES) after OC_PUMP_CMD. Each lever asks for its share of its movement's full flow; when the pump gives less, every spool gets the same fraction of its lever (flow sharing, SR-41). The speed request rises with the flow asked for, 5 % above the speed at which the pump gives it, up to 1900 rpm (speed with flow). The limiter computes the load from the luffing cylinder's pressure and the radius from the boom's angle and length, against its own copy of the load chart: a warning from 90 %, and from 100 %, or with stale sensors, it cuts hoisting up, luffing down and telescoping out, and lets every movement that lowers the moment run (SR-38, SR-39). v0.8's anti-stall, power cap and ramp act on the total flow (SR-40). Outside RUN every spool is 0.

**Why a reference controller at all.** It is both an example for newcomers and the test fixture that proves the interface works end to end. Users are expected to replace it with their own.

### 4.5b Engine-ECU logic (`portable/engine_ecu`, v0.4)

The reference Level 2 engine ECU's logic, the same code for the board's firmware (`oc-stm32g4-ecu`, §4.7) and the in-memory Level 2 loop (§4.1): plain C, `float`, no I/O (`opencrank/ecu.h`). It has two parts with two owners:
- **The wheel** runs in the crank and cam capture interrupt. It takes edge times in ticks of a free-running 32-bit timer, finds the 60−2 gap, counts the teeth, takes the cycle's phase from the cam, measures the speed over 120°, and says which injector to arm on the next tooth's edge, with its delay and width.

  ```
  NONE --(edges)--> SEEKING --(a gap, then another exactly 58 teeth later)--> CRANK --(the cam in its window)--> FULL
  CRANK, FULL --(a gap where none belongs | no gap where one belongs | cam wrong 2 cycles running)--> SEEKING
  any --(no tooth for 100 ms)--> NONE
  ```

  A cam seen in its window while the teeth are counted gives FULL at the second gap, so FULL comes within three revolutions of the first edge from any angle (2.5 at worst in `tests/test_ecu.c`).
- **The governor** runs in the main loop every 10 ms: Level 1's PI law and anti-windup (§4.3) in `float`, low idle or a TSC1 speed request (checksum and counter checked, 200 ms timeout), start fuel until running, an overspeed trip latched until the engine stops, and no fuel outside FULL. It sends EEC1.
- **The hand-over** between the two is the platform's: the wheel's status copied with the interrupt masked, and the commanded width as one 32-bit store ([docs/porting.md](docs/porting.md#the-engine-ecu-level-2)).

**Address claiming (v0.9, `EcuParams.address_claiming`, off by default).** As the simulated engines do (v0.5): power-on counts as key-on, so it sends Address Claimed at its first step and EEC1 only 250 ms later; it answers a Request for Address Claimed; in a conflict the lower NAME wins, and the loser sends Cannot Claim and goes silent until restarted. On in the firmware `oc-stm32g4-ecu-claim` and in the Level 2 loop with a second engine; `oc-stm32g4-ecu` and `single`'s Level 2 runs are unchanged.

**Why the wheel only arms.** The injector's edges are set by a timer in hardware, started by the reference tooth's own edge (`platforms/stm32g4/WIRING-L2.md`), so their jitter is the timer's, not the interrupt's latency. The logic only computes what to arm, one tooth ahead.

**Why the same geometry as the plant.** The wheel's angles (TDC 1 at tooth 10, the cam at 90°, the firing order) are parameters here and constants in `sim/l2`; a test checks that they agree, so the ECU and the plant cannot drift apart.

### 4.6 Runtime (`sim/runtime`)

**Bench.** The simulated machine as seen from the bus: its engines (each a plant, its control unit and its frames, behind the plant interface below), the loads they turn (the pump, a propeller), and the operator's or the bridge's panel. `oc_bench_rx()` takes frames from the device under test; `oc_bench_step()` advances one fixed step and returns the frames the machine transmits. The bench is the same code in the tests, in `open-crank-run` and in `open-crank-sil`.

**Machines and engines** (v0.5). A machine (`OcBenchConfig`, a profile in `profiles/machines/`, chosen with `--machine`) has one to four engines (`OcBenchEngine`; up to two before v0.7): each has its plant, ECU, address, NAME and optional Level 2 numbers.
- **Per engine, in the bench** (`OcEngine`, of kind `OC_ENGINE_FOUR_STROKE`; `sim/runtime/src/engine_four_stroke.c`): its plant, its ECU (with the machine's address for it), its link, its DM1 and BAM, its TSC1 counter, and its J1939-81 claim.
- **Signals:** engine A answers to the signals it always had, engine B to `engine2.*`, and engines C and D to `engine3.*` and `engine4.*` (v0.7). Each engine has its own link, with its own seed, and its own trace columns after engine B's.
- **The pump:** only the engine marked `drives_pump` turns it.
- **Claiming:** on a machine with `address_claiming`, each engine claims its address at key-on, waits 250 ms, and settles a conflict by NAME. The Address Claimed frames the engines put on the bus reach the other engines in the same step, as on a shared bus, and the device under test's reach them through the `mc` link.
- **`single`** has one engine and no claiming, so its frames, and every trace before v0.5, are unchanged byte for byte.
- **`power`** (v0.7) has four four-stroke engines (`aux4s`), each driving a generator of the switchboard `msb` (`OcBenchConfig.elec`, §4.2b), no pump and no operator panel. Its switchboard is on the bus (`OcBenchConfig.switchboard`, `switchboard.c`, step 3): it takes the PMS's `OC_EP_BREAKER`, refusing a wrong checksum or a repeated counter, and sends `OC_EP_STATUS` and each generator's `OC_EP_GEN` through its own link ([bus-interface.md](docs/bus-interface.md#the-power-management-interface-v07)). Each set's local panel (`OcSetPanel`, step 4) carries out the start and stop orders in `OC_EP_BREAKER`'s byte 2: a start order holds the set's start signal until the engine is running or its ECU's cranking limit passes, and a stop order takes its key off. The device under test is the reference PMS (`portable/pms_ctrl`, `OC_LOOP_DUT_PMS` in `loop.c`).
- **`vessel`** (v0.6) has one engine of the other kind: `OcBenchConfig.vessel` names a two-stroke engine with its control system (`OC_ENGINE_TWO_STROKE`, `sim/runtime/src/engine_two_stroke.c`) and the propeller on its shaft; the bench sends the bridge lever.

**The plant interface** (v0.6, `opencrank/runtime/engine.h`). What the bench needs from any engine, extracted from the code that ran `d936la6` and `s50me` side by side (v0.6 steps 1–4), with every trace, report, verdict file and frame log of every machine byte-identical before and after (D19):

| Call | What the engine does | Four-stroke (`d936la6`, `d9508a7`) | Two-stroke (`s50me`) |
|---|---|---|---|
| `oc_engine_rx()` | takes an order from the device under test | TSC1 to its address, counter and checksum checked | OC_ME_TELEGRAPH, checksum checked (SR-19) |
| `oc_engine_hear()` | hears network management from other nodes | J1939-81 claims | nothing |
| `oc_engine_control()` | its control unit reads its sensors and decides | engine ECU: fuel, starter | control system: fuel index, start air, blowers; its faults |
| `oc_engine_rpm()` | gives the speed the loads turn at | ≥ 0 | signed |
| `oc_engine_physics()` | moves one step under the load | `plant_step()` | `two_stroke_step()` |
| `oc_engine_transmit()` | puts the frames due into its link | EEC1, EFL/P1, ET1, DM1, claims | OC_ME_STATUS |
| `oc_engine_name()`, `oc_engine_address()` | names itself for reports, gives its source address | | |

The bench keeps the machine: the scenario's signals, the links and their faults, the loads (`machine_loads()` in `bench.c`: the pump on the engine that `drives_pump`, a propeller on a shaft, `fault.overrun_torque_nm` on engine A), the panels and time. A step is, for every engine: control, then the machine's loads at its speed, then physics, then its frames (the order both plants already used). The dispatch is a tag and a union (D20).

**The load port** (v0.7, `opencrank/runtime/load.h`). The contract every load of a machine meets, written down from the two loads v0.6 already had and the electrical plant v0.7 adds. With the pump and the propeller moved behind it, every trace of every earlier machine is byte-identical (D19: 40 scenarios compared against `main` at `4235c73`).
- **When.** Once a step, after the engines' control units and before their physics (the step order above).
- **What it reads.** The engines' signed speeds as they were before the step, and the scenario's signals (`OcLoadView`).
- **What it does.** It advances its own state by the bench's step and writes the torque it puts on each engine it turns. An engine is turned by at most one load, so a load *assigns* its engines' torques and leaves the others alone. Assigning keeps each torque exactly as the code before the port computed it, the sign of a zero included (`tests/test_elec.c` checks that no machine puts two loads on one engine).
- **What it never does.** No I/O, no clock, no allocation; the same inputs give the same torques.
- **Orders from the device under test** reach a load through its own calls, as TSC1 reaches an engine: `oc_load_pump_command()` (OC_PUMP_CMD) and `oc_load_elec_breaker()` and `oc_load_elec_shed()` (the PMS's OC_EP_BREAKER, through the switchboard on the bus, v0.7 step 3). The switchboard's own controls in a scenario (`elec.genN.close`, `elec.shed`) give an order on each change.
- **The loads.** Four kinds, a tag and a union as the plant interface's (D20), stepped in a fixed order: the pump, on the engine that `drives_pump`; a propeller, on each engine that has one; the electrical plant, on every engine of the machine, one generator each; the crane (v0.9), in the pump's place on the engine that `drives_pump`, with the pump inside it. A fifth, the external crane (v1.1), takes the crane's place on `crane_mj`.

| Kind | Engines | Reads | Its own state |
|---|---|---|---|
| `OC_LOAD_PUMP` | the one that `drives_pump` | its speed, `hoist_load_bar`, the controller's command | displacement, pressure |
| `OC_LOAD_PROPELLER` | its shaft's | its speed, `prop.heavy_factor`, `prop.emergence` | none |
| `OC_LOAD_ELEC` | all, one generator each | their speeds, `elec.*` | angles, breakers, timers |
| `OC_LOAD_CRANE` | the one that `drives_pump` | its speed, `crane.*`, the controller's pump command and spools | the four joints, the rope, the pump's pressure and flow |
| `OC_LOAD_EXTERNAL` (v1.1) | the one that `drives_pump` | its speed, `crane.*`, the controller's pump command and spools; each step, the peer's answer | the crane's hydraulics (the pump, the share, stalls) and the peer's last forces |

**What an external physics engine needed from the port, and what v1.1 gave it.** MuJoCo sits behind the port as a fifth kind, `OC_LOAD_EXTERNAL`, on the machine `crane_mj`: the crane's hydraulics stay here, in `sim/crane/src/crane_hyd.c` (the pump, the flow sharing, relief, the stalls, the torque on engine A), and the peer, open-crane's `ohm_cosim.py`, owns the joints. Each bench step the load sends it, per movement, a speed target and a force limit, and reads back the positions, speeds and forces and the hook's offset; the names and units are `load.h`'s `OC_EXTERNAL_TO_PEER` and `OC_EXTERNAL_TO_BENCH`. The five points this section listed before v1.1, one by one:
1. **A step that is not the bench's.** The peer declares the bench's step (10 ms) in open-tick v0.6's lockstep link (`otk_cosim`), and the link refuses a peer that declares another; the peer sub-steps inside it (MuJoCo: five steps of 2 ms). The bench owns time (D6): one exchange per step, and a peer that does not answer within 500 ms ends the run with a named error (`OC_EXIT_COSIM`, 6), never a guess.
2. **Signals of its own.** None were needed: `crane_mj` reads the scenario names `crane` does (`crane.hoist`, `crane.hook_t`, `crane.pose.*`, ...), so its scenarios are `crane`'s files. What the peer reads is derived from them and named in the link's handshake, not in the scenario.
3. **State in the trace.** Six columns, on `crane_mj` only: `crane.hook_dx_m` and `crane.hook_dy_m` (the sway, which the bus does not carry), and `crane.f_hoist_kn`, `crane.m_luff_knm`, `crane.f_tele_kn`, `crane.m_slew_knm` (the forces the peer answered). `crane.hook_m` is the peer's hook height there. Every other machine's columns are unchanged.
4. **Determinism to prove.** The peer reads no clock and answers exactly one step per exchange, so two runs on one machine are byte-identical (ctest `deterministic_crane_mj_*`, traces and frame logs). Across machines a reference in the repository (`scenarios/crane_mj/reference/`) must give the same verdicts and every column within a tolerance written before measuring (`reference_crane_mj_*`, CI's job `crane_mj`).
5. **Torque from the speeds alone.** Still enough: the peer gives forces, the load turns them into pressures and the hydraulics into the torque on engine A from its speed, as `OC_LOAD_CRANE` does. The pressure of a step comes from the forces of the step before; the pump's time constant is 25 steps. The view was not widened.

**What the second plant forced to change in the core, and why** (v0.6's exit criterion 2). Read from the diff of open-crank #64–#67 against `950290c` and of this extraction; open-tick did not change.
1. **The bench's engine became an interface** (`engine.h`): the four-stroke's frames, TSC1 checks and J1939-81 claim moved out of `bench.c` unchanged. *Why:* the two-stroke has another control unit and another protocol, so the bench had grown a second path for it (`OcBenchConfig.vessel` in every function).
2. **The step order is written down:** control, loads, physics, frames. *Why:* both control units read the plant before it moves and both loads read its speed; the four-stroke did it in three loops and the vessel inline, and the interface had to say which.
3. **Loads are the machine's, chosen per engine:** the pump on the engine that `drives_pump`, the propeller on the vessel's shaft. *Why:* the propeller takes the pump's place (§4.2 planned it). As a consequence `fault.overrun_torque_nm` now drives engine A of any machine, the vessel's included (no scenario of the vessel uses it).
4. **Speed is signed** at the interface. *Why:* the two-stroke reverses and the propeller's torque reverses with it. The four-stroke plant still clamps its speed at 0.
5. **The engine owns its protocol;** the bench only routes: an order frame to the engines (`oc_engine_rx()`), anything else to the pump or as network management (`oc_engine_hear()`). *Why:* the two-stroke is not controlled through J1939 ([ROADMAP](ROADMAP.md) v0.6; [bus-interface.md](docs/bus-interface.md), "The two-stroke engine's control interface"). This is the only protocol abstraction v0.6 needed (§9).
6. **A second reference device under test** in the in-memory loop and on `vcan`: the propulsion controller for a two-stroke machine, the machine controller otherwise (`oc_bench_machine_kind()`). *Why:* the device under test speaks its engine's protocol.
7. **A second panel:** the bridge lever (OC_ME_BRIDGE) beside the operator panel. *Why:* a ship is commanded from the bridge, not from a hand throttle and a hoist lever.
8. **Ten scenario signals** (the vessel's rows in the table below), **a second set of trace columns** chosen by the machine's kind, and **three observables** for the oracle (`me_order_rpm`, `me_intact`, `me_reset`). *Why:* the vessel's inputs, state and orders are not the four-stroke's. The trace writer, the scenario parser and the oracle are open-tick's and did not change.
9. **Three profile kinds** (`two_stroke_engine`, `propeller`, `vessel`) in `profiles/schema.yml`. *Why:* the existing kinds require four-stroke sections; open-tick's optional sections were enough, so open-tick did not change.
10. **Checks that assumed one machine directory** (`check_requirements.py`, CI's `traces`) now read every machine's (#67).

**Not changed by the second plant:** the four-stroke plant (`sim/core`), the engine ECU, the pump, Level 2, the J1939 codec of the existing messages, the machine controller and open-tick.

**What the electrical plant forced to change in the core, and why** (v0.7's exit criterion 2). Read from the diff of open-crank #73–#75 and of step 4 against `v0.6.0`; open-tick did not change.
1. **Up to four engines on a machine** (`OC_BENCH_MAX_ENGINES`, `engine3.*` and `engine4.*`, the signals as one struct per engine, the trace's columns per engine). *Why:* the SHUREI II has four generator sets; two were enough for every earlier machine.
2. **A fallback speed in the engine ECU** (`fallback_rpm`, clamped to the idle range). *Why:* when TSC1 stops, a generator set must hold its rated speed or the bus collapses; every earlier engine keeps low idle, so its traces did not change.
3. **The load port** (`load.h`, above): the pump and the propeller moved behind one contract, and the electrical plant is a third kind of load that turns every engine of the machine. *Why:* the plant is the first load on more than one engine, and the bench had grown one path per load.
4. **A plant of its own, outside the bench** (`sim/elec`): the bus, the breakers and their synchronism check, the protections, the loads. *Why:* it is physics with state of its own (angles, timers), as `sim/core` is for the engine; the bench only steps it as a load.
5. **The machine itself is on the bus:** the switchboard is a node with its own address, link and frames (`switchboard.c`), and the panels of the sets act on the engines' signals (`OcBench.engine_sig`, a copy of the scenario's signals that only a machine with a switchboard changes). *Why:* a PMS commands breakers and starts sets, which no earlier machine's device under test did; until v0.7 only engines sent frames.
6. **A third reference device under test,** chosen by the machine (`OcLoopDut`: machine controller, propulsion controller, PMS), every 10 ms as the others. *Why:* the PMS commands four engines and a switchboard, so neither earlier controller fits; the machine without a controller that `power` had until step 3 is gone.
7. **Open-crank's own messages for a load** (`OC_EP_*`, with a counter and checksum on the orders) in the J1939 codec. *Why:* J1939's generator PGNs are in a paid standard with their resolutions unprinted (ROADMAP v0.7, sources read), and a breaker order needs the same integrity as TSC1.
8. **More frames per step than a bench had sent:** up to 17 (`OC_BENCH_TX_MAX`, 32). *Why:* four engines and a switchboard; the runners on `vcan` had a buffer of eight, which dropped frames on `twin` at each whole second too (fixed here).
9. **A second observables table for the oracle** (`accept_power.c`, 15 observables) that reads the switchboard's frames besides the device under test's. *Why:* open-tick allows at most 16 observables per table, and the criteria of a PMS are about the plant (bus frequency, breakers, shedding) as much as about its orders. open-tick did not change.
10. **Profile kinds and references:** a `switchboard` kind, and the machine's `pump` reference optional, with `elec` and `switchboard` beside it; up to four engines; an operator period of 0 for a machine without a panel. *Why:* `power` has no pump and no operator panel.

**Not changed by the electrical plant:** the four-stroke plant (`sim/core`), the two-stroke engine and its control system, the plant interface's calls (`engine.h`), the pump and the propeller's physics, Level 2, the machine and propulsion controllers, and open-tick. Every trace of every earlier machine is byte-identical to `v0.6.0`'s.

**What the crane forced to change in the core, and why** (v0.9's exit criterion 4). Read from the diff of open-crank #86 against `f1587d5` (`v0.8.0` plus the v0.9 specification); open-tick did not change.
1. **A fourth kind of load that holds another** (`OC_LOAD_CRANE`, §4.2c): the crane takes the pump's place on engine A and steps the pump itself, and the port gained one call for its orders (`oc_load_crane_spools()`). *Why:* four movements share one pump, whose pressure is the most loaded movement's; a pump beside the crane on the same engine would break the port's rule of one load per engine.
2. **The machine sends its own sensors.** The bench sends the operator's four lever axes (OC_CRANE_LEVERS) with the operator panel and the crane's sensors (OC_CRANE_SENSORS) every 20 ms, and takes the controller's spool commands (OC_CRANE_VALVES) on the controller's link, stale after the pump command's timeout. *Why:* a load moment limiter computes the load and the radius from the crane's own sensors (BAL 4.02 §1.1), and v0.7's switchboard had shown that a machine can be a node on the bus.
3. **Three messages of open-crank's own** in the codec and the DBC (`oc_crane_msgs.h`, Proprietary B). The controller's half is in `portable/`, the bench's in `sim/` (`crane_bus.h`), and the oracle reuses the bench's decoder. *Why:* J1939 has no crane levers, spools or load moment limiter.
4. **The machine controller gained a crane mode** (`McParams.crane`): four levers in place of the hoist lever, flow sharing, speed with flow, the load moment limiter, and five frames a step (`MC_STEP_MAX_FRAMES`, VALVES after PUMP_CMD). v0.8's anti-stall, power cap and ramp run over the whole pump unchanged. *Why:* the sharing between consumers that v0.8 left out; one controller, so that every other machine's frames stay as they were.
5. **The reference engine ECU claims its address** (`EcuParams.address_claiming`, off by default; the firmware `oc-stm32g4-ecu-claim`). *Why:* on `crane` the board's engine shares the segment with a second engine that claims, and the controller follows its engine by NAME (v0.5).
6. **Level 2 runs a machine with a second engine** (`oc_l2_loop_config_machine()`, `--machine` in `open-crank-l2-run` and `open-crank-hil`): engine B runs as Level 1 on its own link and the crane as a load on engine A, beside the Level 2 plant. *Why:* until v0.9 Level 2 refused any machine but `single`, and `crane`'s engine at Level 2 is one of two.
7. **A third observables table for the oracle** (`accept_crane.c`, 16 observables, open-tick's limit). It computes the load moment's utilisation from the sensors' frames itself, with the plant's formulas, to grade the controller's. *Why:* the criteria of a crane are about its levers, spools and limiter, which neither earlier table reads. open-tick did not change. Three crane criteria (SR-38, SR-39 and SR-41) are graded at Level 1 only, because Level 2's table has three free slots.
8. **A profile kind `crane`** and an optional `crane` reference in the machine kind; every machine profile states `crane: none`. *Why:* the crane's geometry, speeds and chart are data, as the switchboard's are.
9. **Scenario signals and trace columns of the crane** (`crane.hoist`, `crane.luff`, `crane.tele`, `crane.slew`, `crane.hook_t`, `crane.reeving`, `crane.pose.*`; the table below; the joints, radius, hook height, pressure, flow and utilisation), chosen by the machine as the switchboard's are. *Why:* the crane's inputs and state are none of the earlier machines'.

**Not changed by the crane:** the four-stroke and two-stroke plants, their simulated ECUs, the plant interface (`engine.h`), the pump's model, the propeller, the electrical plant, the propulsion controller and the PMS, and open-tick. Every trace and frame log of every earlier machine is byte-identical to `main`'s before v0.9 (52 runs compared).

**What stays per kind, on purpose:** a machine's engines are all of one kind and are configured per kind (`OcBenchConfig.engines` or `OcBenchConfig.vessel`, so the profiles did not change); the trace's columns and the runners' status lines are chosen by kind; Level 2 exists for the four-stroke only.

Why one bench with N engines rather than two benches: the engines share the bus, the operator panel and the pump's machine, and the claims between them are bus traffic; two benches would need a bus between them that the in-memory loop does not have.

**Time.** The bench owns simulated time as an integer millisecond count and never reads a clock. A **driver** decides how fast that time passes:

| Driver | Used for | Where | Version |
|---|---|---|---|
| free-run | tests, CI, headless runs: as fast as possible, deterministic | `sim/runtime/loop.c`, `platforms/host` | v0.1 |
| paced | interactive SIL: one step per 10 ms of wall clock (soft real time) | `platforms/linux-socketcan`, with open-tick's pacer | v0.1 |
| virtual | emulator-driven: step when the emulator's time says so | open-tick's Track R; `platforms/renode` | Track R |
| hard | FPGA rigs: fixed step with a measured jitter budget | open-tick's bridges; `platforms/fpga` | v0.4 |

**Why the bench owns time instead of reading an abstract clock.** In the first slice the 10 ms step was glued to the wall clock inside `main`, which made CI slow and blocked Renode. The earlier plan was a clock interface (`now`, `wait_until`). That fits free-run and paced, but not an emulator: co-simulating with Renode means "advance by N, then exchange frames" in lockstep, not "wait until T". With a step function that never reads time, every driver is a short loop around the same code.

**What comes from open-tick.** The scenario parser, the player that applies scenario events, the CAN queues of the in-memory loop, the trace writer, the pacer and the SocketCAN bridge. open-crank keeps what is about this machine:

- the bench;
- its signals, registered with open-tick as `OC_SIGNAL_TABLE`;
- the trace columns;
- the conversion between `J1939Frame` and open-tick's frames.

The bench keeps its millisecond time and passes it to the player in nanoseconds (open-tick's timebase). Moving this code changed no behaviour: CI compares the trace of every scenario, byte for byte, against the base branch of each pull request (D19).

**In-memory loop** (`loop.c`). The bench and the reference controller in one process, joined by an in-memory bus: two of open-tick's CAN queues, holding 32 frames each. Every frame goes through the real encoders and decoders; only the socket is missing. Frames from the bench reach the controller in the same step; frames from the controller reach the bench at the start of the next one. On `power` (v0.7) the controller in the loop is the reference PMS (`portable/pms_ctrl`, `OC_LOOP_DUT_PMS`): it takes the switchboard's and the generators' frames and answers with `OC_EP_BREAKER`.

**J1939 ↔ open-tick frames** (`sim/can_otk`). `J1939Frame` lives in `portable/` and never sees open-tick, so the conversion to `OtkCanFrame` and back happens here. Frames J1939 does not use (11-bit identifiers, CAN FD) are dropped on the way in. It is a library of its own so that `open-crank-mc`, which plays the device under test, can use open-tick's CAN bridge without linking the simulator.

**Scenarios** are time-ordered signal changes in plain CSV:

```csv
time_s,signal,value
0.0,key_on,1
0.5,start,1
3.0,start,0
8.0,hoist_demand_pct,85
25.0,end,0
```

| Signal | Meaning |
|---|---|
| `key_on`, `start` | key switch; key held in START |
| `target_rpm` | operator hand throttle |
| `hoist_demand_pct` | operator hoist lever |
| `hoist_load_bar` | pressure the load on the hook requires |
| `fault_reset` | operator fault-reset button |
| `fault.mc_tx_lost` | frames from the device under test are lost |
| `fault.engine_tx_lost` | the engine stops transmitting |
| `fault.ecu_ignores_tsc1` | the engine ECU ignores speed requests |
| `fault.overrun_torque_nm` | external torque driving the crankshaft |
| `fault.engine_dtc_red`, `fault.engine_dtc_amber` | the engine's DM1 reports low oil pressure (SPN 100, FMI 1, red stop lamp) or high coolant temperature (SPN 110, FMI 16, amber lamp); both at once make a two-code DM1, sent as a BAM |
| `test.dut_hang` | test only: the bench sends the frame that hangs the board's hang-test build (watchdog test, `tools/board/watchdog_check.sh`) |
| `fault.link.mc.*`, `fault.link.engine.*` | transport faults of the two links (drop, drop one in N, delay, jitter, corrupt, bus-off): `mc` carries what the device under test sends to the machine, `engine` what the engine sends to it ([docs/acceptance.md](docs/acceptance.md#link-faults)) |
| `lever_rpm`, `bridge_reset` | the machine `vessel` (v0.6): the bridge lever's signed order and the bridge's fault-reset button |
| `local_control`, `local_order_rpm`, `local_reset` | `vessel`: the engine room takes control, its order, its reset button |
| `prop.heavy_factor`, `prop.emergence` | `vessel`: the propeller's heavy running (0 = its heavy curve) and the fraction out of the water |
| `fault.lube_oil_pumps`, `fault.coolant_c`, `fault.start_air_lost` | `vessel`: the lube-oil pumps stop; the jacket-water sensor reads this; the starting-air receiver is vented |
| `engine3.*`, `engine4.*` | engines C and D (v0.7): engine B's signals (`key_on`, `start`, `fault.engine_tx_lost`, `fault.engine_dtc_red`, `fault.engine_dtc_amber`) and links (`fault.link.engine3.*`, `fault.link.engine4.*`) |
| `elec.essential_kw`, `elec.nonessential_kw`, `elec.shed` | the machine `power` (v0.7): the switchboard's load at rated frequency, and the non-essential part shed |
| `elec.gen1.close` … `elec.gen4.close` | `power`: a hand on the switchboard; on each change, an order to close (1) or open (0) that generator's breaker |
| `fault.switchboard_tx_lost`, `fault.link.switchboard.*` | `power` (v0.7 step 3): the switchboard stops transmitting; its link's six faults |
| `crane.hoist`, `crane.luff`, `crane.tele`, `crane.slew` | the machine `crane` (v0.9): the operator's four lever axes, −100 … 100 % (OC_CRANE_LEVERS) |
| `crane.hook_t`, `crane.reeving` | `crane`: the mass on the hook and the number of falls |
| `crane.pose.rope_m`, `crane.pose.luff_deg`, `crane.pose.boom_m`, `crane.pose.slew_deg` | `crane`: on each change, the crane is put in this pose (the starting pose of a scenario) |
| `end` | end of the scenario |

The parser is open-tick's; times are rounded to the nearest nanosecond, and `end` is reserved by open-tick. Unknown signals, bad numbers, decreasing times and events after `end` are errors with a line number: a typo must fail loudly, not run a different test.

**Why data, not code.** The hoist profile used to be hard-coded in `main.c`. The same scenario must run in CI tests, in the SIL demo, in Renode and on hardware; if it is code, each of those gets its own copy and they diverge. The files in `scenarios/` are the ones the closed-loop tests load. CSV is trivial to read from C and from Python.

**Trace** (`trace.c`). One CSV row per step: inputs, plant, ECU, pump and, when the controller runs in the same process, its state. A machine with more engines adds each one's columns; `power` (v0.7) then adds the bus's (`bus_hz`, `load_kw`, `blackout`, `overload`, `shed`) and three per generator (`genN.kw`, `genN.breaker`, `genN.event`). The 26 columns of `single` are declared in a table and written through open-tick's trace writer, which reports a value of the wrong kind or a missing column instead of shifting the columns.

### 4.7 Platforms (`platforms/*`)

Thin glue per target; no control logic or physics.

- `host`: `open-crank-run`, the free-running closed loop. Plain C, builds anywhere.
- `linux-socketcan`: `open-crank-sil` (bench) and `open-crank-mc` (reference controller), each paced by open-tick's pacer on open-tick's SocketCAN bridge. J1939 uses 29-bit classic frames only; `sim/can_otk` drops anything else. `open-crank-ecu-check` (v0.4) drives open-tick's bridge through its hard loop at a constant crank speed, with no plant, and judges where the board's injections land, from the bridge's own accumulator (`tools/board/ecucheck.py`). `open-crank-hil` (v0.4) runs a Level 2 scenario in a closed loop against the board's ECU: the plant's speed to the bridge every 1 ms, the captures back into the plant, TSC1 and EEC1 on the CAN interface, the fidelity check (`sim/l2/fidelity.csv`) before the bridge is opened, and the scenario's criteria on the same observables as in memory (`tools/board/hilrun.py`).
- `stm32g4` (v0.2, built without CubeIDE since v0.2.2, with an IWDG watchdog since v0.3.1): the reference board. Its own CMake project (`platforms/stm32g4/CMakeLists.txt`, cross-compiled with `cmake/arm-none-eabi.cmake`) builds the reference controller, the round-trip echo, the Level 2 harness check and the reference engine ECU (`ecu/`, v0.4) as complete firmware: clock, FDCAN1, HAL configuration and linker script are written here, ST's CMSIS, start-up file and HAL are downloaded at pinned versions and never copied in. CI builds it (job `firmware`); `tools/board/` programs and resets the board with OpenOCD. The `USER CODE` zones for an STM32CubeIDE project stay as the beginners' entry point ([BRINGUP.md](platforms/stm32g4/BRINGUP.md)), not used for tests. See [platforms/stm32g4/README.md](platforms/stm32g4/README.md). Bus-off handling and the watchdog followed in v0.3. The engine ECU (v0.4) runs `portable/engine_ecu`: TIM2 captures the crank and cam and its interrupt is the wheel's context; each injection is a one-pulse timer (TIM1, TIM3, TIM4) started in hardware by the crank edge through `tim2_trgo` → `tim_itr1`, so no injector edge depends on interrupt latency.
- `fpga` *(reserved, v0.4)*: time and I/O backend for hard real time.
- `renode` *(Track R)*: the board's platform description and scripts. The virtual-time driver belongs to open-tick's Track R.

### 4.8 Acceptance (`sim/accept`, oracle in open-tick)

The acceptance suite grades a device under test by the frames it sends ([docs/acceptance.md](docs/acceptance.md)). open-crank brings what is about J1939 and this machine:

- the observables (`sim/accept`): TSC1 and OC_PUMP_CMD decoded into `tsc1_speed_control`, `tsc1_speed_rpm`, `pump_cmd_pct` and `tsc1_override`, and the filter that counts only the DUT's frames (its source address, and a TSC1 addressed to the engine);
- the criteria for each scenario (`scenarios/<name>.accept.csv`);
- the two runners: `open-crank-accept-loop` (`platforms/host`, in memory) and `open-crank-accept` (`platforms/linux-socketcan`, on SocketCAN).

The oracle and the criteria format are open-tick's (`opentick/oracle.h`, since v0.2.0): see its [docs/criteria-format.md](https://github.com/Open-Heavy-Machinery/open-tick/blob/v0.2.0/docs/criteria-format.md) and [ARCHITECTURE.md §3.9](https://github.com/Open-Heavy-Machinery/open-tick/blob/v0.2.0/ARCHITECTURE.md#39-oracle-oracleh).

### 4.9 Profiles (`profiles/`, v0.5)

The machine's numbers are not C. They are open-tick profiles: YAML files of parameters, wiring, provenance and fidelity requirements, never equations (open-tick `docs/profile-format.md`).
- **The schema** ([`profiles/schema.yml`](profiles/schema.yml)) has three kinds of profile:
  - `engine`: `plant`, `ecu`, and an optional `level2`;
  - `load`: `pump`;
  - `machine`: `bench`, plus an optional Level 2 `fidelity`.
- **The profiles** are `engines/d936la6.yml`, `loads/hoist.yml` and `machines/single.yml`.
- **At build time** (`sim/CMakeLists.txt`, open-tick's `OtkProfile.cmake`), the compiler generates:
  - `PLANT_D936LA6`, `ENGINE_ECU_D936LA6`, `L2_D936LA6`, `HYDRAULIC_PUMP_HOIST` and `OC_BENCH_SINGLE`, into `opencrank_sim`; their declarations stay in the headers they were in;
  - the Level 2 fidelity file, which a test compares with `sim/l2/fidelity.csv`;
  - the tables of [docs/parameters.md](docs/parameters.md), which a test compares with the document.

Every value carries a provenance from the schema's closed set, and a missing or unknown one fails the build. The equations stay in `sim/`, and doubles are printed so that they parse to the same bits, so the move to profiles left every trace byte-identical.

Not profiles, on purpose:
- the controller's `McParams` and the reference ECU's `EcuParams`: they are the device under test's configuration, not the machine's;
- the in-memory Level 2 loop's `OC_L2_LOOP_D936LA6`: it names the device under test's parameters and the board's measured clock.

The build needs the compiler's Python: `external/open-tick/tools/profile/install.sh` (a venv in `~/.cache`, PyYAML pinned by SHA-256, no sudo).

## 5. Timing model

| Item | v0.1 | Later |
|---|---|---|
| Plant step | 10 ms, explicit Euler | 1 ms (v0.4); revisit the integrator if stiffness appears |
| Simulated ECU | every plant step | same |
| Machine controller | 10 ms (TSC1 and OC_PUMP_CMD every period) | configurable |
| EEC1 / EFL/P1 / ET1 | 10 / 500 / 1000 ms | per J1939 |
| OC_OPERATOR | 20 ms | |
| Timeouts | TSC1 at the engine 200 ms; EEC1 and OC_OPERATOR at the controller 200 ms; pump command 200 ms | |

**A board in the loop (v0.2)** needs no new driver: it runs against `open-crank-sil`, paced by the wall clock, unchanged. Only the bus changes, from `vcan` to a USB-CAN adapter. The plant step drops to 1 ms in v0.4, for Level 2.

**Why 10 ms.** It matches the fastest message period and keeps the loop easy to reason about. The states are slow compared with the step (inertia of the order of 1–3 kg·m², air path of the order of a second), so explicit Euler is adequate. Moving to 1 ms is a configuration change, not a redesign. The controller runs at 10 ms rather than the 20 ms first planned because 10 ms is the TSC1 rate commonly given for engines (verify against J1939-71).

**What the signal generator is actually for.** The plant's equations (tens of states at about 1 kHz) fit easily on a CPU, so v0.4 does *not* put the plant on the signal generator (a second MCU or an FPGA). The signal generator exists for what a PC does poorly: crank and cam waveforms with microsecond jitter, deterministic analog and digital I/O, and timestamped CAN. Plant on a CPU or SoC core, timing on the signal generator: that is the usual HIL split.

## 6. Testing strategy

| Layer | What it checks | Where |
|---|---|---|
| Codec | identifiers, known vectors, round trips, saturation, "not available", short and foreign frames, bench messages | `tests/test_j1939.c` |
| Plant | no self-start, cranking speed, monotonic spin-down, fuel clamping, full fuel gives the brake table, air-path lag, static friction, determinism | `tests/test_plant.c` |
| Pump | torque formula, standby, relief, lag, standstill | `tests/test_hydraulic_pump.c` |
| Engine ECU | key off, fuel enable, start and idle, speed requests, clamping, timeout, override modes, overspeed latch, stall, droop, fallback speed | `tests/test_engine_ecu.c` |
| Controller | state machine, confirmations, slew limit, clamping, timeouts, override check, reset on press, time wrap-around | `tests/test_machine_ctrl.c` |
| Bench, scenarios | message periods, routing, fault switches, links; machines of up to four engines (signals, links, claims, trace columns); CSV parser and every shipped scenario file | `tests/test_bench.c`, `tests/test_four_engines.c`, `tests/test_scenario.c` |
| Closed loop | cold start; load step and release; speed-command loss; engine-status loss; overspeed; ignored override; determinism | `tests/test_closed_loop.c` |
| Portability | `portable/` on Cortex-M4F, symbols, includes | `tools/check_portable.sh` |
| Board firmware | the reference controller and the echo build for the STM32G431KB with the pinned toolchain, with ST's CMSIS and HAL fetched at pinned versions; no CubeMX-generated function in the ELF | `platforms/stm32g4/CMakeLists.txt`, CI `firmware` job |
| Bench check (on a board, run by hand) | bus round trip within limits, every scenario passes with 0 late steps after a software reset each, every reaction within one 10 ms step of the reference bench | `tools/board/bench.sh`, `tools/board/bench_report.py` |
| Undefined behaviour | ASan, UBSan, float-cast-overflow | CI `sanitizers` job |
| Tests can fail | 19 deliberate mutations, each must fail the suite | `tools/mutation_check.sh` |
| Behaviour unchanged by refactors | the trace of every scenario, byte for byte, against the pull request's base branch | `tools/compare_traces.sh`, CI `traces` job |
| SIL on a bus | the README's `vcan` demo as two processes: the controller reaches RUN, holds 1500 rpm within 1 % with and without the hoist load | `tools/vcan_demo_check.sh`, CI `vcan-demo` job |
| MISRA-oriented check | `portable/` against the rules the cppcheck MISRA addon covers; fails on a finding beyond the baseline (counts per rule and file), which goes down as findings are fixed or documented as deviations. Does not imply compliance | `tools/check_misra.sh`, `tools/misra-baseline.txt`, `docs/misra_deviations.md`, CI `misra` job |
| Stack usage | stack per function in the Cortex-M4F MinSizeRel build (`-fstack-usage`), printed largest first, and the worst-case stack of each public controller function along the call graph (`-fcallgraph-info=su`, `tools/stack_budget.py`); fails if a function's stack is not `static`, on recursion, on an indirect call, or above 1024 bytes | `tools/check_portable.sh`, `tools/stack_budget.py`, CI `portable-cortex-m4f` job |
| Board vs SIL | `hoist_step` with the board in the loop vs the wall-clock-paced SIL, within tolerances written down before comparing | v0.2 |
| Acceptance over the bus | any device under test graded by its CAN frames alone, pass/fail per scenario, fifteen scenarios: five of transport faults (one corrupts TSC1, refused by its checksum) and three of engine diagnostics (DM1, one as a BAM); deliberately broken controllers must fail it | `open-crank-accept`, `docs/acceptance.md`, `tools/accept_vcan.sh` (CI `vcan-demo` job), `tools/accept_mutants.sh` (CI `mutation` job) |
| Watchdog (on a board, run by hand) | after a hang the IWDG restarts the board and the controller starts in FAULT until the fault reset (SR-11); the hang exists only in a test build, which CI checks | `tools/board/watchdog_check.sh`, `scenarios/board/watchdog_reset.csv`, CI `firmware` job |
| Safety requirements traced | every `SR-n` of `docs/safety.md` cited by an acceptance criterion or a unit test, and every citation exists | `tools/check_requirements.py`, CI `mutation` job |
| Emulator vs board | the trace in Renode vs the board's, within the stated tolerance | Track R |

Conventions:

- **Tests never use `assert()`.** `CHECK` (`tests/check.h`) always runs, because `assert` disappears under `-DNDEBUG` (typical Release builds) and tests would silently stop testing. CI runs the suite in Release too.
- **Mutation sanity.** A test that cannot fail proves nothing. `tools/mutation_check.sh` breaks each safety-relevant behaviour in a scratch copy (disable the command timeout, unlatch the overspeed trip, keep the pump commanded in FAULT, ...) and requires the suite to fail. When code changes make a mutation pattern stale, the script says so.
- A control regression must fail the build. That is the product promise ("a control regression fails a build instead of a shift").

## 7. Decisions and rationale

| # | Decision | Alternatives considered | Why |
|---|---|---|---|
| D1 | Separate plant physics from engine ECU | Keep a governor inside the plant | A plant that helps hides bugs and blocks Level 2 |
| D2 | Explicit DUT levels (machine controller vs engine ECU) | One undifferentiated "ECU" | Fixes who speaks J1939 and who is under test |
| D3 | Three zones with a one-way dependency, enforced by CI | One flat `src/` | Protects "same code on laptop, emulator and board" |
| D4 | `float` in `portable/`, `double` in `sim/` | `double` everywhere | G431 FPU is single precision |
| D5 | TSC1 used per its standard meaning | Custom throttle frame | Teaches the real protocol |
| D6 | The bench owns simulated time; drivers advance it | Wall clock in `main`; an abstract `now`/`wait_until` clock | Fast deterministic CI; lockstep with an emulator |
| D7 | Scenarios as CSV data, shared by tests, SIL and runner | Hard-coded in `main`; YAML | One scenario everywhere; no parser dependency |
| D8 | Four J1939 PGNs in v0.1 | "Six PGNs" | Add messages when something needs them |
| D9 | `CHECK` macro instead of `assert` | `assert` | Survives Release builds |
| D10 | One repository, one org-level profile | Many repos from day one | Split only when a second consumer exists |
| D11 | Signal generator for timing and I/O, not for the plant: an FPGA (Tang Nano 20K, through open-tick) | Plant on FPGA; a second MCU | The plant is cheap on a CPU; jitter and the number of timed channels are the hard part |
| D12 | Full-load table is brake torque; indicated = brake + friction | Table as indicated torque | Matches datasheets; removes double-counted friction |
| D13 | Air-path state in the plant | One state | Load acceptance is otherwise unrealistically fast |
| D14 | Operator inputs and pump command on the bus (bench messages) | Command-line arguments; scenario drives the pump | A board in the loop only sees the bus; the controller must be able to act on its load |
| D15 | Controller confirms control through EEC1 SPN 1483 | Trust that TSC1 is honoured | Lost frames and refused overrides are real failures |
| D16 | Allow `mem*` in `portable/`, forbid everything else | "No undefined symbols at all" | GCC requires those four in freestanding code; soft-double helpers are what matter |
| D17 | Mutation checks in CI | Manual "break it once" | Keeps proving that tests can fail as code changes |
| D18 | Machine-independent runtime in open-tick, pinned as a git submodule | Keep it here; CMake `FetchContent`; a sibling checkout | A second application needs the same time, scenarios and bridges (the split D10 waited for). A submodule pins the exact commit, so a commit of open-crank always means the same build |
| D19 | Traces compared byte for byte against the base branch in CI | Trust that refactors are refactors | Moving code must not move behaviour; a pull request that changes behaviour on purpose says so with the `behaviour-change` label |
| D20 | The plant interface is a tag and a union (`OcEngine`), dispatched by one `switch` per call (`engine.c`) | A table of function pointers per kind (the first slice's hooks) with the state behind a `void *` | The bench holds its engines by value, without allocation, so it must know every kind's state to store it: a new kind changes `engine.h` whatever the dispatch. With a tag, `-Wswitch` names every call that misses the new kind, and tests and traces read each kind's state by name |
| D21 | The API is the units' headers and call pattern, versioned with SemVer from 1.0.0 and checked against a committed snapshot (`docs/api.md`, `tools/check_api.py`, `api/v1.0.0.txt`); the contexts stay plain structs whose fields are not contract | Opaque handles with accessor functions; no declared API | A unit is stored statically by the platform, so its context's size must be visible: opaque handles need a heap or a size constant per unit, and both are in the way on a microcontroller. Documenting the fields as storage, and checking only what is declared, keeps static allocation while a minor version can still change them. A snapshot diff catches a removal or a changed signature before a release does |

## 8. Migration map from the earlier trees

| Earlier location (README layout / first slice) | New location |
|---|---|
| `core/` | `sim/core/` |
| `plants/d936la6/` | `sim/plants/d936la6/` |
| `loads/hydraulic_pto` | `sim/loads/hydraulic_pump` |
| `j1939/` | `portable/j1939/` |
| `ecu/reference-fw/` | split: logic to `portable/machine_ctrl/`, glue to `platforms/linux-socketcan/mc_main.c` |
| `backends/sil-vcan/`, `io/vcan/` | `platforms/linux-socketcan/` |
| `time/` | `sim/runtime/` (bench time) and open-tick's pacer |
| `sim/runtime/src/scenario.c` (parser), the queues in `loop.c`, the writer in `trace.c` (v0.1) | open-tick `core/` |
| `platforms/linux-socketcan/pacer.c`, `socketcan.c` (v0.1) | open-tick `host/` |
| idle governor inside `d936la6.c` | `sim/engine_ecu/` |
| hoist profile inside `main.c` | `scenarios/*.csv` |

The migration itself is recorded in [ROADMAP.md](ROADMAP.md), section "v0.1".

## 9. Deliberately deferred

- **Generic plant plugin contract.** With one plant, any abstraction would have been a guess, and the first slice's function-pointer hooks were removed for that reason. v0.6 extracted the interface from two plants (§4.6, D20) as a closed set of kinds: a third kind is a change to `engine.h` and `engine.c`. A contract for engines added from outside the repository stays deferred until someone needs one.
- **Protocol abstraction.** v0.6 separated it only as far as the vessel needs: each kind of engine owns its frames, and the bench routes order frames and network management (§4.6, item 5). No general protocol layer.
- **Level 2 signal layer.** The crank angle, the captured fuel, the in-memory loop and the hard-run runner exist (`sim/l2`, §4.1, §4.7); the analog sensors are *(planned)*.
- **RTS/CTS transport.** After v0.3.1.
- **Smarter reference controller.** v0.8 added anti-stall and a power cap, v0.9 flow sharing and a load moment limiter, and v1.0 eases the pump down at a release (F-102). Both engine ECUs now report torque with J1939's meaning (F-99), but the controller's laws still use speed: a law on the reported torque, and a governor that knows the Level 2 loop's delay (F-101), stay deferred.
- **YAML profiles.** When added, they load in `sim/` only. `portable/` never reads files.
- **FMI/FMU export.** Attractive for interoperability; revisit once the plant interface has settled.
- **Aftertreatment, detailed thermal model.** Large modelling effort that does not exercise the skills the project exists for (control loops, protocol, timing). Backlog.

## 10. Known risks

1. **Renode has no STM32G4 platform (Track R).** It does have an `STM32_FDCAN` model, used by its STM32L552 platform, which is probably the same IP as the G4's FDCAN; that is not yet verified. Fallback: an STM32H7 with `MCAN`, which Renode supports officially. The board (v0.2) does not depend on any of this, and the `portable/` zone keeps a change of emulated target cheap, which is also why D3 matters.
2. **USB-CAN latency (v0.2).** The adapter adds its own latency and jitter to every frame, so a trace with the board in the loop cannot match the SIL bit for bit. Mitigation: measure the latency first, then write down the tolerances, then compare, against the SIL paced by the wall clock rather than the free-running tests.
3. **Parameter validity.** The plant is representative, not calibrated. Mitigation: provenance for every parameter, honest wording, hooks for calibration by someone with bench data.
4. **Message layouts from public sources.** Mitigation: every layout is in one place ([`docs/bus-interface.md`](docs/bus-interface.md)) with known test vectors, so a correction from someone with the standard is a small change.
5. **Time synchronisation with an emulator.** Mitigation: the bench never reads a clock (D6); trace comparison against the board in Track R.
6. **Scope.** The vision is large for a small team. Mitigation: milestones with explicit exit criteria and a standing list of non-goals.
7. **A second repository.** A change in open-tick could change open-crank's behaviour. Mitigation: the submodule is pinned, open-crank moves the pin only in a pull request of its own, and the trace comparison (D19) runs on that pull request.

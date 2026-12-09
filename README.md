# open-crank

> A heavy-duty diesel that answers back: connect your own firmware over J1939 and practise against an engine you could never keep at home.

Part of [Open Heavy Machinery](https://open-heavy-machinery.github.io) ([open-crank's page](https://open-heavy-machinery.github.io/open-crank/)): open tools to practise and develop embedded control for machines you cannot keep at home, starting with heavy machinery.

**Status: v1.3.0 is done and on `main`: the load moment limiter's cut is held until the lever returns to neutral (SR-43), so a held lever no longer chatters into and out of the cut with MuJoCo's crane, and the Level 1 board shows the limiter on two LEDs. v1.2.0 brought free operation. On `crane` and `crane_mj` a person drives the crane from a node of their own on the bus, a cab, with no script: `--cab <address>` leaves the levers and OC_OPERATOR to it, the oracle grades only what holds whatever the operator does, and Ctrl+C ends the run with its verdicts ([docs/acceptance.md](docs/acceptance.md), "Free operation"). The embedded control API does not change. v1.1.0 brought MuJoCo's crane behind the load port, and v1.1.1 fixed how its Z6 is graded on a real bus. The machine `crane_mj` keeps `crane`'s hydraulics, controller and calibration and hands the crane's joints to [open-crane](https://github.com/Open-Heavy-Machinery/open-crane)'s MuJoCo crane, in lockstep with the bench over open-tick v0.6's co-simulation link; its runs are byte-identical across the machines measured, and the embedded control API does not change ([docs/acceptance.md](docs/acceptance.md), "The crane with MuJoCo"). v1.0.0 brought the embedded control API. From 1.0.0 open-crank keeps a public API under Semantic Versioning ([docs/api.md](docs/api.md)): the J1939 codec headers and the call pattern of its four reference units (the machine controller, the engine ECU, the power management system and the propulsion controller), checked in CI against a snapshot and by an example built only against the installed headers. Both levels run on boards at once: the reference controller on a second NUCLEO-G431KB governs the reference engine ECU on the first ([docs/porting.md](docs/porting.md), "The two-board bench"). On the crane the pump eases down at a release, so engine A no longer overshoots towards the overspeed fault (SR-42), and the reference ECU reports torque as J1939 defines it. Outside the API (the simulator, the runners, the tools) the project is still pre-alpha and changes with each milestone. v0.9.0 brought the crane's kinematics. The machine `crane` has two engines, as a mobile crane does: the superstructure's engine turns one load-sensing pump for four movements (hoist, luffing, telescoping and slew), and the chassis engine idles beside it on the same J1939 segment. The crane's kinematics load the engine through the pump, behind the load port. The reference controller shares the pump's flow between the movements, raises the engine's speed with the flow, keeps the anti-stall and limits the load moment, and the reference engine ECU claims its address, so the crane runs on the board with its engine at Level 2 ([ARCHITECTURE.md](ARCHITECTURE.md) §4.2c; [docs/acceptance.md](docs/acceptance.md), "The crane"). [open-rig](https://github.com/Open-Heavy-Machinery/open-rig) draws it from its trace with [`viewer-crane.json`](viewer-crane.json). v0.8.0 brought Level 1 governing Level 2. A machine controller and an engine ECU are both devices under test in one loop: the controller sends TSC1 and the pump command to the engine ECU, which runs the engine from the crank and cam signals, and each set of criteria names the device it grades. The reference controller gains anti-stall: on a hoist lever step at 750 or 1000 rpm, `v0.7.0`'s controller let the engine fall below 400 rpm and stopped in FAULT; it now holds it at or above 747 and 887 rpm. On the board the controller runs as its own process on `can0`, governing the reference ECU on the NUCLEO-G431KB ([Level 1 governs Level 2](#level-1-governs-level-2-v08)). v0.7.0 brought a ship's electrical plant and power management. The machine `power` puts four generator sets on one main switchboard, after the SHUREI II's electrical plant: a mean-value bus with droop sharing, a synchronism check, reverse-power and overload protection and load shedding, behind the load port that the pump and the propeller now share ([ARCHITECTURE.md](ARCHITECTURE.md) §4.6). The device under test is a power management system, commanding the sets with TSC1 and the switchboard with open-crank's own `OC_EP_*` messages. The reference PMS recovers from a blackout, synchronises, shares the load and starts and stops a standby set. It passes its criteria on `vcan` and on the board, where the bus load measured 36.9 % ([docs/bus-interface.md](docs/bus-interface.md), "The power management interface"). v0.6.0 brought a marine two-stroke and the plant interface. The machine `vessel` runs `s50me`, modelled on the RO-RO ship SHUREI II's main engine: it reverses, starts on air and drives a fixed-pitch propeller, under an ME-style engine control system that takes open-crank's own `OC_ME_*` messages; the device under test is the bridge's remote control, and the reference propulsion controller passes its criteria on `vcan` and on the board. The bench runs both kinds of engine through one plant interface ([ARCHITECTURE.md](ARCHITECTURE.md) §4.6). v0.5.0 brought two engines on one machine. The machines are profiles (YAML with the provenance of every number), and the two-engine machines `twin` and `mixed` find their engines by J1939-81 address claiming: the reference controller follows its engine by NAME, on `vcan` and on the board ([docs/bus-interface.md](docs/bus-interface.md), "Address claiming"). v0.4.0 brought Level 2: your firmware can be the engine's own ECU: it reads a 60−2 crank wheel and a cam that open-tick's Tang Nano 20K generates from the simulated engine's angle, and drives six injectors whose pulses are captured and burnt, cylinder by cylinder. The reference engine ECU synchronises and holds a requested speed against the plant on a NUCLEO-G431KB in a closed loop, and every run measures where each injection landed ([Level 2](#level-2-your-firmware-as-the-engine-ecu)). Level 1 is as in v0.3.3: an acceptance suite of fifteen scenarios grades any machine controller by the CAN frames it sends, including transport faults and the engine's diagnostics, every safety requirement ([docs/safety.md](docs/safety.md)) is traced to its tests, and the reference controller passes it on `vcan` and on the board ([Run the demo on a real board](#run-the-demo-on-a-real-board)).** Anything marked *(planned)* does not exist yet. The honest list of what works, what is verified and what is not is in [ROADMAP.md](ROADMAP.md).

`open-crank` is a simulated heavy-duty diesel engine that behaves enough like the real one to develop, test and break control software against it, on a laptop, in CI, on a real microcontroller board, and later on an FPGA rig. It speaks SAE J1939 over CAN, the same way a real engine does.

**Have a NUCLEO-G431KB and a USB-CAN adapter?** [Run the demo on a real board](#run-the-demo-on-a-real-board): two commands program the board, run every scenario against it and tell you whether your bench matches the reference.

## Why it exists

The barrier to embedded control work on heavy machinery is not knowledge, it is access. A Liebherr D936L A6 or a Mitsui MAN B&W 9S50ME is not something an individual or a small team can keep in the garage, and bench time is expensive and scarce. Most people learning energy-management (EMS) and power-management (PMS) development never get past blinking an LED and sending a torque command to a bench-supply motor. `open-crank` is the missing half of the loop: a plant that answers back.

## Two ways to use it

The plant can sit in front of two different devices under test (DUT). This distinction drives the whole design, so it is stated up front.

| | **Level 1: machine controller** | **Level 2: engine ECU** |
|---|---|---|
| Your firmware is... | the supervisory controller of the machine (crane, vessel, generator set). It *asks* the engine for speed, *reads* its status and drives the machine's loads | the controller *inside* the engine. It reads sensors and commands fuel |
| It talks to the plant via | CAN: J1939 to the engine (TSC1 in, EEC1 / ET1 / EFL-P1 out) plus two documented bench messages (operator controls in, pump command out) | pins: a 60−2 crank and a cam in, six injector pulses out; J1939 to the machine controller (TSC1 in, EEC1 out). Analog sensors *(planned)* |
| Typical real-world analogue | crane controller, EMS, PMS | engine ECU |
| Needs | a CAN bus (`vcan` is enough), or nothing at all for headless runs | nothing, in memory; on the pins, open-tick's Tang Nano 20K bridge and a CAN adapter |
| Milestones | **v0.1–v0.3, v0.5–v0.7, Track R; v0.8–v1.0 with Level 2; v1.1–v1.3** | **v0.4; v0.8–v1.0 with Level 1** |

EMS and PMS are supervisory controllers, so Level 1 is directly useful for them and is much cheaper to build first.

## What this is

- A **plant model** of a heavy-duty diesel engine: mean-value torque production with turbocharger lag, crankshaft dynamics, a starter, and a load-sensing hydraulic pump load. Detailed thermal, air-path and aftertreatment models are later work.
- A **Level 2 plant** (v0.4): the same engine with a crank angle over the 720° cycle, stepped every 1 ms, fuelled cylinder by cylinder by the injector pulses your ECU sends; an injection outside its cylinder's window burns nothing. And a **reference engine ECU** in plain C (`portable/engine_ecu`) that synchronises on the 60−2 wheel and the cam and governs speed, running on a NUCLEO-G431KB with its injections in hardware timers.
- A **simulated engine ECU** (starter control, idle and speed governor, limits, overspeed protection, command timeouts), so the plant stays pure physics and your controller faces a realistic engine-side peer.
- A **J1939 peer**: the simulated engine publishes and consumes a small, documented set of PGNs. The full bus contract is in [docs/bus-interface.md](docs/bus-interface.md), and in machine-readable form in [open-crank.dbc](open-crank.dbc), which CI checks against the encoders. With `--frames`, the runners write every frame of a run with its logical and its bus time ([docs/acceptance.md](docs/acceptance.md#frame-logs---frames)).
- A **portable reference controller** in plain C, written so the same source can run on the PC, in an emulator and on a real board (board: done in v0.2, see [platforms/stm32g4](platforms/stm32g4/README.md); emulator: *planned*). CI builds it for a Cortex-M4F on every push.
- **Scenarios as data** and headless closed-loop tests, so a control regression fails a build instead of a shift.
- **Built on [open-tick](https://github.com/Open-Heavy-Machinery/open-tick)**, the family's machine-independent core (simulated time, scenarios, traces, CAN bridges), pinned as a git submodule. open-crank brings the engine.
- **Bring your own firmware.** Any board, RTOS or language that speaks CAN. The bus contract in [docs/bus-interface.md](docs/bus-interface.md) is all it needs.
- **Practise critical-firmware techniques**: MISRA-oriented checks, stack usage by call graph and the worst observed execution time on the board, in CI and in the docs since v0.1.x and v0.2; acceptance tests over the bus since v0.2.1 ([docs/acceptance.md](docs/acceptance.md)); requirement traceability since v0.3.1: every safety requirement in [docs/safety.md](docs/safety.md) is cited by its tests, and CI checks it with `tools/check_requirements.py`. This is practice, not certification: open-crank is not a certified tool (see below).

## What this is not

Honest non-goals. Revisit these, don't quietly break them.

- **Not a certified tool.** No ISO 26262 or IEC 61508 argument. Models are approximations and always will be. Do not use this to sign off a production calibration, and do not connect any of this to real machinery.
- **Not a digital twin.** The plant is a *representative engine of its class*. Parameters are estimates until a source says otherwise; see [docs/parameters.md](docs/parameters.md).
- **Not a replacement for a test bench.** It is a way to arrive at the bench with working code and a shorter list of things to try.
- **Not crank-angle resolved.** Mean-value models. A cycle-resolved combustion model costs about 100x more and only pays off for injection-timing and knock work.
- **Not a full-vehicle or full-vessel model.** No driveline, chassis, hull or propeller hydrodynamics beyond a load curve.
- **Not a J1939 stack.** We model the engine side and keep the PGN set small. The controller under test brings its own stack.
- **Not (yet) marine, not (yet) PMS.** Both are milestones, not features.

## Reference plants

| ID | Plant | Type | Role |
|---|---|---|---|
| `d936la6` | Liebherr D936L A6-class: 6 cyl. inline, 10.5 L, ~240 kW, hydraulic pump load | 4-stroke CI | **v0.1.** Primary plant |
| `s50me` | Mitsui-MAN B&W 9S50ME-C, the main engine of the RO-RO ship SHUREI II: 9 cyl., 500 × 2,000 mm, 13,470 kW at 127 rpm (ClassNK Register of Ships), propeller load | 2-stroke, single-acting, uniflow-scavenged crosshead, ME electronic control | **v0.6.** Proves the architecture generalises |
| `aux4s` | A generator set's diesel: `d936la6` scaled to drive one of the SHUREI II's four 1,155 kVA generators (the register; the engine is an Estimate) | 4-stroke CI | **v0.7.** The four sets of the machine `power`, on the electrical plant |

The jump between these two is the point of the project: a 4-stroke inline six driving a hydraulic pump and a large two-stroke crosshead engine driving a propeller share almost nothing except a crankshaft. Any abstraction that cannot carry both is the wrong abstraction, and we would rather find out with a second plant than pretend the first one is general.

**Architecture rule:** nothing in the plant core may assume four strokes, a camshaft, an even 720° firing order, or a particular load. Load is a pluggable torque source.

> **Heads-up on the 2-stroke:** a real ME engine's control system does not expose J1939 as its control interface. v0.6 defines its own Level 1 interface for that plant, open-crank's `OC_ME_*` messages ([docs/bus-interface.md](docs/bus-interface.md), "The two-stroke engine's control interface"), instead of forcing J1939 onto it.

## Architecture in one picture

Three zones with a one-way dependency rule, enforced in CI. Full details in [ARCHITECTURE.md](ARCHITECTURE.md).

```mermaid
flowchart LR
    P["portable/<br/>j1939, machine_ctrl<br/>(goes to firmware)"]
    S["sim/<br/>plant, loads, engine_ecu, runtime<br/>(PC only)"]
    F["platforms/<br/>host, linux-socketcan, renode, stm32g4, fpga"]
    T["external/open-tick<br/>time, scenarios, trace, CAN bridges"]
    S --> P
    F --> P
    F --> S
    S --> T
    F --> T
```

`portable/` never includes anything from `sim/`, `platforms/` or open-tick. That is what lets the same control source run on a laptop, in Renode and on a board.

## Repository layout

```text
open-crank/
├── README.md  ARCHITECTURE.md  ROADMAP.md  CHANGELOG.md  LICENSE
├── docs/          parameters.md (provenance), bus-interface.md (Level 1 contract), acceptance.md (what any controller must do)
├── external/      open-tick (git submodule): time, scenarios, trace, CAN bridges, acceptance oracle
├── portable/      zone 1: no OS, no libc I/O, no plant. Goes to firmware
│   ├── j1939/       message codec and bench messages
│   ├── engine_ecu/  reference Level 2 engine ECU (v0.4)
│   ├── machine_ctrl/  reference Level 1 controller
│   ├── propulsion_ctrl/  reference remote control of the two-stroke (v0.6)
│   └── pms_ctrl/   reference power management system (v0.7)
├── sim/           zone 2: host-only simulator
│   ├── core/        plant physics (no I/O, no clock)
│   ├── plants/      d936la6/ (plant and its engine-ECU calibration), s50me/ (the two-stroke, v0.6)
│   ├── loads/       hydraulic pump, propeller (later)
│   ├── engine_ecu/  simulated engine ECU
│   ├── can_otk/     J1939 frames to and from open-tick's CAN frames
│   ├── accept/      open-crank's observables for the oracle (TSC1, OC_PUMP_CMD)
│   └── runtime/     bench, signals, in-memory loop, trace columns
├── platforms/     zone 3: per-target glue
│   ├── host/        open-crank-run, open-crank-accept-loop: headless closed loop
│   ├── linux-socketcan/  open-crank-sil, open-crank-mc, open-crank-accept
│   ├── renode/      (track R)
│   ├── stm32g4/     reference board firmware (CMake, no CubeIDE): see platforms/stm32g4/README.md
│   └── fpga/        (reserved)
├── scenarios/     operating profiles and fault cases, as CSV
├── tests/         unit and closed-loop tests
├── tools/         portability, mutation, trace-comparison, vcan-demo and acceptance checks
├── cmake/         toolchain file for Cortex-M4F
└── .github/workflows/
```

## Building

Any host with a C11 compiler and CMake 3.20 or newer. open-tick comes in as a git submodule, so clone with it:

```sh
git clone --recursive https://github.com/Open-Heavy-Machinery/open-crank.git
cd open-crank
```

In a clone made without `--recursive`, run `git submodule update --init` once. Since v0.5 the machine is described by profiles compiled to C at build time ([docs/parameters.md](docs/parameters.md)), so the build also needs the profile compiler's Python: open-tick's installer puts it in `~/.cache`, from `python3` 3.10 to 3.14, with PyYAML pinned by SHA-256 and without sudo. Then:

```sh
external/open-tick/tools/profile/install.sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

## Running without a CAN bus

`open-crank-run` runs a scenario closed loop with the reference controller, over an in-memory bus, as fast as the CPU allows (a 25 s scenario takes milliseconds):

```sh
./build/open-crank-run scenarios/hoist_step.csv
./build/open-crank-run --machine twin scenarios/twin/hoist_step.csv --trace twin.csv   # two engines (v0.5)
./build/open-crank-run --machine vessel scenarios/vessel/crash_stop.csv --trace crash_stop.csv   # the two-stroke on its propeller (v0.6)
./build/open-crank-run scenarios/overspeed.csv --trace overspeed.csv
./build/open-crank-run scenarios/overspeed.csv --trace overspeed.csv --frames overspeed.frames.csv
```

The machine `crane_mj` (v1.1) is `crane` with its mechanics computed by [open-crane](https://github.com/Open-Heavy-Machinery/open-crane)'s MuJoCo crane, in lockstep with the bench; `--peer` gives the command that starts it, from an open-crane checkout and its installer ([docs/acceptance.md](docs/acceptance.md#the-crane-with-mujoco-v11)):

```sh
PY=$(../open-crane/tools/install.sh)   # MuJoCo 3.17.0, pinned, in ~/.cache/open-crane, no sudo
./build/open-crank-run --machine crane_mj scenarios/crane_mj/slew_stop_sway.csv \
    --peer "$PY ../open-crane/ohm_cosim.py" --trace sway.csv   # the hook's sway is in crane.hook_dx_m, crane.hook_dy_m
```

`"$PY" ../open-crane/ohm_view.py --state udp`, started first, draws the MuJoCo crane while it runs.

With `--frames`, the same run also writes every frame of the in-memory bus, in open-tick's frame log format ([docs/acceptance.md](docs/acceptance.md#frame-logs---frames)): the trace and the frames come from one run, so they line up step by step. The frames are those `open-crank-accept-loop` writes for the same scenario; only the header's `source` differs (`ctest`: `run_frames_same_as_accept_loop`).

The trace is a CSV with one row per 10 ms step: speed, fuel, torques, ECU state, pump, controller state. To look at one, or to lay a board's trace over the simulator's, open it in [open-rig](https://github.com/Open-Heavy-Machinery/open-rig) with [`viewer.json`](viewer.json), which says which columns go in which panel, and which gauges a cluster shows, by SPN (`cluster`; open-rig v0.4). For the machine `crane`, [`viewer-crane.json`](viewer-crane.json) also describes the crane as a chain of joints from its trace columns (`kinematics`), which open-rig draws from the side and from above. The scenarios in `scenarios/` are the same files the closed-loop tests use; see [ARCHITECTURE.md](ARCHITECTURE.md#46-runtime-simruntime) for the signals you can set.

## Running on a virtual CAN bus

The SocketCAN executables need Linux and the `vcan` kernel module. Start the controller first; it waits for the engine:

```sh
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
./build/open-crank-mc vcan0                               # terminal 1: reference machine controller
./build/open-crank-sil vcan0 scenarios/hoist_step.csv     # terminal 2: plant, engine ECU, pump, operator panel
candump vcan0                                             # terminal 3: watch the bus
```

On a two-engine machine (v0.5) the controller claims its address: `./build/open-crank-mc vcan0 --claim` and `./build/open-crank-sil vcan0 scenarios/twin/hoist_step.csv --machine twin`. On the vessel (v0.6) the device under test is the bridge's remote control: `./build/open-crank-mc vcan0 --propulsion` and `./build/open-crank-sil vcan0 scenarios/vessel/start_ahead.csv --machine vessel`. On the machine `power` (v0.7) it is the power management system: `./build/open-crank-mc vcan0 --pms` and `./build/open-crank-sil vcan0 scenarios/power/blackout_recovery.csv --machine power`.

**Free operation (v1.2):** on `crane` and `crane_mj`, drive the crane yourself from a node of your own on the bus, a cab, with no script. `./build/open-crank-accept vcan0 scenarios/crane_mj/free_operation.csv --machine crane --cab <address>` starts both engines and leaves OC_CRANE_LEVERS and OC_OPERATOR to the cab at `<address>`; the oracle reads the levers from it and grades only what holds whatever you do, and Ctrl+C ends the run with its verdicts. Any CAN node that sends those two messages can be the cab ([docs/acceptance.md](docs/acceptance.md#free-operation-v12); `tools/scripted_cab.py` is the one the tests use). open-crane v0.4's virtual cab is one for people *(planned)*.

To test your own controller instead of `open-crank-mc`, follow [docs/bus-interface.md](docs/bus-interface.md).

## Run the demo on a real board

The reference controller on an STM32G431 board, against the simulated engine, over a real CAN bus. No STM32CubeIDE and no button to press. You need a NUCLEO-G431KB, an MCP2562FD transceiver and a CANable 2.0-compatible USB-CAN adapter, wired as in [platforms/stm32g4/README.md](platforms/stm32g4/README.md#hardware), and a Debian or Ubuntu PC.

```sh
tools/board/setup.sh      # checks the PC and installs what is missing (it asks first)
sudo slcand -o -c -s5 /dev/serial/by-id/<your-adapter> can0 && sudo ip link set can0 up
tools/board/bench.sh      # about 5 minutes
```

`bench.sh` is the standard bench check:

1. It builds the firmware from this commit and measures the bus round trip with an echo firmware. This checks the wiring, the termination, the adapter and the bit rate.
2. It programs the reference controller and plays every scenario (fifteen). It resets the board before each one and prints each pass/fail report as it goes. Run `candump can0` in another terminal to watch the frames.
3. It ends with `report.md`: your setup, the round trip, every verdict and every reaction time next to the reference bench's.

**BENCH OK** means your bench behaves like the reference one, and is ready for your own firmware. The traces it leaves can be opened in [open-rig](https://github.com/Open-Heavy-Machinery/open-rig). Details are in [platforms/stm32g4/README.md](platforms/stm32g4/README.md#the-bench-check).

## Level 2: your firmware as the engine ECU

At Level 2 the device under test is the controller *inside* the engine. It reads the crankshaft's 60−2 tooth wheel and the camshaft's pulse, works out where each piston is, and fires each injector at the right angle for the right time; the machine's controller asks it for a speed over J1939 (TSC1) and it reports back (EEC1). open-crank simulates the engine around it: the crank turns at the speed the plant computes, and every injection your ECU makes is captured, placed at the crank angle where it began, and burnt in its cylinder if it landed in that cylinder's window. Fire at the wrong angle or on the wrong cylinder and the engine does not run.

**In memory, no hardware.** The reference ECU's logic against the plant, through a model of the bridge, in a second:

```sh
./build/open-crank-l2-run scenarios/l2/hold_1500.csv
./build/open-crank-l2-run scenarios/l2/hoist_step.csv --trace hoist_l2.csv --jitter hoist_l2.jitter.csv
```

Eleven scenarios in `scenarios/l2/`, each with its criteria: start to idle, hold 750, 1500 and 2100 rpm, a 570 Nm load step, a lost crank tooth, an overspeed, and four hoist lever steps (v0.8, below). `--jitter` writes where the injections landed against where they were commanded ([docs/acceptance.md](docs/acceptance.md#level-2-the-engine-ecu-v04)).

**On the pins, with a board.** You need, besides the Level 1 bench ([Run the demo on a real board](#run-the-demo-on-a-real-board)): a Sipeed Tang Nano 20K running [open-tick](https://github.com/Open-Heavy-Machinery/open-tick)'s bridge, wired to the NUCLEO-G431KB as in [WIRING-L2.md](platforms/stm32g4/WIRING-L2.md) (crank, cam, six injectors, ground: nine jumper wires with a series resistor each).

```sh
eval "$(external/open-tick/tools/fpga_toolchain.sh)"     # the FPGA tools, into ~/.cache, no sudo
external/open-tick/gateware/tang_nano_20k/build.sh     # the bridge's bitstream, into external/open-tick/build-gateware
cmake --build build --target otk-hard-probe open-crank-ecu-check open-crank-hil
B=external/open-tick/build-gateware/bridge.fs
tools/board/wirecheck.py --probe build/open-tick/otk-hard-probe --bitstream $B          # every wire, about 15 s
tools/board/ecucheck.py --check build/open-crank-ecu-check --bitstream $B               # the ECU at fixed speeds, about 4 min
tools/board/hilrun.py --hil build/open-crank-hil --bitstream $B                         # the closed loop, about 4 min
```

1. `wirecheck.py` checks each wire on its own: a crossed or open one is named.
2. `ecucheck.py` programs the reference ECU, turns the crank at 200, 750, 1500 and 2400 rpm, and checks where every injection lands (within 0.5° of 10° before its TDC), how wide it is, and the ECU's EEC1.
3. `hilrun.py` runs every Level 2 scenario in a closed loop: the plant on the PC, one step per millisecond; the ECU on the board; TSC1 and EEC1 on `can0`. Each scenario's criteria are judged as in memory, and every run writes its trace, its frames, its verdicts, where its injections landed, and the link's own budget.

On the reference bench (2026-11-28), every scenario passed every criterion, and the start of injection landed within 0.03° of its angle ([docs/measurements/2026-11-28-hil/](docs/measurements/2026-11-28-hil/)). To put your own ECU there, flash your firmware instead of `oc-stm32g4-ecu`, with the same pins and the same CAN bus, and run `hilrun.py --no-flash`. Details: [platforms/stm32g4/README.md](platforms/stm32g4/README.md#the-engine-ecu-level-2), [docs/acceptance.md](docs/acceptance.md#on-the-board-in-a-closed-loop).

### Level 1 governs Level 2 (v0.8)

Both levels can be devices under test in one run: a machine controller sends TSC1 and the pump command to an engine ECU that runs the engine from the crank and cam. In the lever-step scenarios (`scenarios/l2/lever_step_*`: the hoist lever from 0 to 100 % at 750, 1000 and 1500 rpm, with 250 or 300 bar on the hook), the ECU's criteria and the controller's (`LV*`: no stall, the pump command never above the lever, the limit answering a speed deficit, the lever's flow reached) are judged together, and each names the device it grades ([docs/acceptance.md](docs/acceptance.md#level-1-governs-level-2-v08)). The reference controller passes them with its anti-stall ([docs/safety.md](docs/safety.md), SR-36 and SR-37): the engine stays at or above 747, 887 and 1413 rpm, where `v0.7.0`'s controller let it fall below 400 rpm and stopped in FAULT.

The controller can be in memory, or your own process or firmware on the bus:

```sh
./build/open-crank-l2-run scenarios/l2/lever_step_750_300.csv                    # both in memory
./build/open-crank-mc vcan0 &                                                     # the controller as its own process
./build/open-crank-l2-run scenarios/l2/lever_step_750_300.csv --can vcan0         # the ECU in memory, the controller on vcan0
tools/board/hilrun.py --hil build/open-crank-hil --mc build/open-crank-mc --bitstream $B   # on the board: the ECU on the NUCLEO, the controller on can0
```

On the reference bench (2026-12-05), every scenario passed every criterion with the controller as its own process on `can0`, and its TSC1 reached the ECU every 10.00 ms at p50 and 10.20 ms at p99 ([docs/measurements/2026-12-05-v08-board/](docs/measurements/2026-12-05-v08-board/)). To put your own controller there, run it on `can0` instead of `open-crank-mc` (address `0x27`) and give `open-crank-hil` `--external-mc`.

## Checks

- `tools/check_portable.sh` builds `portable/` for Cortex-M4F and checks that it needs nothing from outside but `memcpy`/`memmove`/`memset`/`memcmp`, and includes nothing outside itself. Needs `arm-none-eabi-gcc` (the pinned version: `tools/board/arm_toolchain.sh`).
- `tools/api_docs.sh` generates the reference of the embedded API ([docs/api.md](docs/api.md#the-reference)) with Doxygen, pinned by SHA-256 from `tools/doxygen.sh`, and fails if a declaration in the contract's headers is undocumented.
- `tools/board/setup.sh`, `tools/board/flash.sh` and `tools/board/reset.sh` get a Linux PC ready, build and program the reference board's firmware, and reset the board, all through the Nucleo's ST-LINK (see [platforms/stm32g4/README.md](platforms/stm32g4/README.md#build-and-program-without-cubeide)).
- `tools/board/bench.sh` is the standard bench check on a real board (see [Run the demo on a real board](#run-the-demo-on-a-real-board)).
- `tools/check_misra.sh` runs cppcheck's MISRA addon over `portable/` and fails on any finding beyond its baseline, `tools/misra-baseline.txt` (MISRA-oriented: it does not imply compliance). Every finding kept in the baseline is documented as a deviation in [`docs/misra_deviations.md`](docs/misra_deviations.md). `tools/check_misra_docker.sh` runs it, `--update` included, inside `ubuntu:26.04` with the same cppcheck as CI; needs Docker.
- `tools/mutation_check.sh` breaks each safety-relevant behaviour on purpose and checks that the tests catch it.
- `tools/compare_traces.sh` runs every scenario with two builds and compares the traces byte for byte. CI runs it on every pull request against its base branch, so a refactor that changes behaviour fails. A pull request that changes behaviour on purpose carries the `behaviour-change` label.
- `tools/vcan_demo_check.sh` runs the `vcan` demo above as two processes and checks that the controller takes control and holds speed through the hoist load.
- `tools/accept_vcan.sh` runs the acceptance suite ([docs/acceptance.md](docs/acceptance.md)) against the reference controller on `vcan`, with a fresh controller for each scenario.
- `tools/accept_mutants.sh` builds each deliberately broken controller and checks that the acceptance suite fails it by the expected criteria, in memory (no `vcan` needed); with `OC_CRANE_MJ_PEER` set to open-crane's `ohm_cosim.py`, the controller without the held cut (SR-43) is graded on MuJoCo's crane too ([docs/acceptance.md](docs/acceptance.md#deliberately-broken-controllers)).

CI runs every check above except the `tools/board/` scripts, which need a board (the `vcan` demo and the acceptance suite on `vcan` run when the runner provides `vcan`). It also builds the STM32G4 firmware with the pinned toolchain (job `firmware`), gcc and clang in Debug and Release with warnings as errors, and a sanitizer build.

## Legal and parameters

- **Apache-2.0.** The patent grant matters here; an OEM legal department should be able to read the license and not flinch.
- **SAE J1939 is a paywalled standard.** This repo does not include the spec text. PGN and SPN layouts here are original work from public sources; verify them against your own copy of J1939-71. The two bench messages (`OC_OPERATOR`, `OC_PUMP_CMD`) are this project's own and are not part of J1939.
- **Not affiliated with Liebherr, MAN Energy Solutions, Mitsui E&S or RKK Line (Ryukyu Kaiun).** Engine designations, and the ship whose engine `s50me` is modelled on, are named nominatively to identify what is being modelled; the model is not that ship's engine and is not calibrated against it.
- **MISRA C** applies to `portable/` only. The simulator is host code and is not held to it. MISRA rule texts are copyrighted and are not included in this repo.

## Contributing

Pre-alpha, so the fastest way to help is a well-argued issue rather than a pull request. If you have bench access to either reference engine and can correct or source a parameter, say so and cite where the number comes from. If you have the J1939 standard and find a layout that disagrees with [docs/bus-interface.md](docs/bus-interface.md), that is just as valuable.

# open-crank

> A heavy-duty diesel that answers back: connect your own firmware over J1939 and practise against an engine you could never keep at home.

`open-crank` is a simulated heavy-duty diesel engine that behaves enough like the real one to develop, test and break control software against it, on a laptop, in CI, on a real microcontroller board, and later on an FPGA rig. It speaks SAE J1939 over CAN, the same way a real engine does. Your firmware can be either of two things. It can be the machine's controller, asking the engine for speed over CAN (Level 1). Or it can be the engine's own ECU, reading the crank from its pins and firing the injectors (Level 2). An oracle grades it by what it sends. It is part of [Open Heavy Machinery](https://open-heavy-machinery.github.io) ([open-crank's page](https://open-heavy-machinery.github.io/open-crank/)): open tools to practise and develop embedded control for machines you cannot keep at home, starting with heavy machinery.

![hoist_step drawn by open-rig: the instrument cluster read from the bus, eight criteria passed, the engine's speed and the hoist pump](docs/images/hoist-in-open-rig.png)

*`scenarios/hoist_step.csv` drawn by [open-rig](https://github.com/Open-Heavy-Machinery/open-rig) with [`viewer.json`](viewer.json). At 8 s the operator pulls the hoist lever to 85 %. The reference controller ramps the pump up, its pressure reaches 270 bar, and the engine dips and comes back to 1500 rpm. At 18 s the lever is released and the pump command is back to zero within 20 ms. The oracle passes all eight criteria. The cluster at the top is read from the run's own J1939 frames.*

## Try it

On Linux you need git, a C11 compiler, CMake 3.20 or newer and `python3` 3.10 to 3.14:

```sh
git clone --recursive https://github.com/Open-Heavy-Machinery/open-crank.git && cd open-crank
external/open-tick/tools/profile/install.sh     # the profile compiler's Python, into ~/.cache, without sudo
cmake -S . -B build && cmake --build build
./build/open-crank-accept-loop scenarios/hoist_step.csv --verdicts hoist.verdicts.csv
./build/open-crank-run scenarios/hoist_step.csv --trace hoist.csv --frames hoist.frames.csv
```

The first run grades the reference controller and ends with `open-crank-accept-loop: PASS (8 of 8 criteria)`. The second writes the run itself. To see the image above, open these in [open-rig](https://open-heavy-machinery.github.io/open-rig/):
- `hoist.csv` as trace A;
- `viewer.json` as layout;
- `hoist.verdicts.csv`, `hoist.frames.csv` and `open-crank.dbc`.

The wiki's [demos](https://open-heavy-machinery.github.io/open-wiki/demos/) go further, step by step:
- [the controller as its own process on a virtual bus](https://open-heavy-machinery.github.io/open-wiki/demos/#3a-the-controller-as-its-own-process-on-a-virtual-bus);
- [on a real board](https://open-heavy-machinery.github.io/open-wiki/demos/#4-the-controller-on-a-real-board);
- [your firmware as the engine's own ECU](https://open-heavy-machinery.github.io/open-wiki/demos/#5-your-firmware-as-the-engines-own-ecu).

**Have a NUCLEO-G431KB and a USB-CAN adapter?** [Run the demo on a real board](docs/guide.md#run-the-demo-on-a-real-board): two commands program the board, run every scenario against it and tell you whether your bench matches the reference.

Every command is in [docs/guide.md](docs/guide.md).

## How it fits

```mermaid
flowchart LR
    fw["<b>Your firmware</b><br/>you write this"]
    bus(["<b>CAN bus</b>, J1939<br/>virtual or real wires"])
    subgraph sim ["The simulated machine, on the PC"]
        engine["Diesel engine + hydraulics<br/><i>open-crank</i>"]
        crane["Crane physics in MuJoCo<br/><i>open-crane</i>"]
        clock["Clock, scenarios, faults<br/><i>open-tick</i>"]
    end
    cab["Cab in the browser<br/><i>open-crane</i>"]
    oracle["Oracle: PASS or FAIL<br/><i>open-tick</i>"]
    rig["Replay in the browser<br/><i>open-rig</i>"]
    fw <-- "run at 1500 rpm / running at 1500 rpm" --> bus
    bus <--> engine
    engine <-. "lockstep, every 10 ms" .-> crane
    clock -.- engine
    cab <--> bus
    bus -. listens .-> oracle
    oracle -- files --> rig
    classDef yours fill:#f0883e33,stroke:#f0883e,stroke-width:3px
    classDef here stroke:#8b949e,stroke-width:4px
    class fw yours
    class engine here
    style sim fill:#4493f811,stroke:#4493f8,stroke-dasharray:6 6
```

*Your firmware (orange) against the simulated machine (blue). The box with the thick grey border is this repository.*

open-crank writes the engines, the machines around them and their reference firmware. Everything that is not specific to a machine comes from its siblings:

- **[open-tick](https://github.com/Open-Heavy-Machinery/open-tick)**, pinned as the git submodule `external/open-tick`, brings simulated time, scenarios, transport faults, the oracle, traces, frame logs and profiles. That is why one scenario and one set of criteria grade a controller the same way in memory, on `vcan` and on a board.
- At Level 2, **open-tick's Tang Nano 20K bridge** turns the simulated crank angle into a 60−2 wheel and a cam on the ECU's pins, and captures every injection. The bridge's oscillator paces the run, so the plant's 1 ms step follows the ECU's real time and not the PC's.
- **[open-crane](https://github.com/Open-Heavy-Machinery/open-crane)** computes the crane's mechanics in MuJoCo for the machine `crane_mj`. It is joined through **open-tick's lockstep co-simulation link**: at every 10 ms step the bench sends each movement's speed target and the most force its hydraulics can give. It then waits for MuJoCo's positions, speeds and forces before it moves on. The controller's cycle and MuJoCo's crane are therefore always at the same simulated time, whether the run goes as fast as the CPU allows or in real time against a board. Against the Level 1 board, open-crane measured all eight `crane_mj` scenarios passing every criterion, with each step late by at most 0.25 ms at p99 ([its measurement](https://github.com/Open-Heavy-Machinery/open-crane/blob/v0.4.1/docs/measurements/2026-12-08-board-cosim/README.md)). The engine's ECU on the Tang (Level 2) does not run with MuJoCo's crane yet. open-crane's virtual cab is a node on the bus that lets a person drive the crane from a browser (`--cab`, free operation).
- **[open-rig](https://github.com/Open-Heavy-Machinery/open-rig)** draws open-crank's runs: the trace with [`viewer.json`](viewer.json), the instrument cluster from the frames and this repository's [DBC](open-crank.dbc), and the crane as a chain of joints with [`viewer-crane.json`](viewer-crane.json).

## Documents

| To… | Read |
|---|---|
| build, run every machine, put the demo or your own firmware on a board | [docs/guide.md](docs/guide.md) |
| write your own controller or ECU against the bus | [docs/bus-interface.md](docs/bus-interface.md), [open-crank.dbc](open-crank.dbc) |
| know what any controller must do, and how it is graded | [docs/acceptance.md](docs/acceptance.md), [docs/safety.md](docs/safety.md) |
| use the embedded control API, kept under Semantic Versioning | [docs/api.md](docs/api.md) |
| port the reference firmware to another board | [docs/porting.md](docs/porting.md), [platforms/stm32g4/](platforms/stm32g4/README.md) |
| know where each number comes from | [docs/parameters.md](docs/parameters.md) |
| know why it is built this way, how it is built, and what comes next | [docs/README.md](docs/README.md#for-developers) |

**Status:** the latest release is [v1.3.0](https://github.com/Open-Heavy-Machinery/open-crank/releases/tag/v1.3.0). Since 1.0.0 the embedded control API follows Semantic Versioning. The rest is graded by its maturity in [OHM 1.0](https://github.com/Open-Heavy-Machinery/.github/blob/main/releases/ohm-1.0.md) *(planned)*: the embedded control API and the bus contract are *stable*; the simulator, the runners and the tools are *tested* and change with each milestone; the boards are *experimental*. Anything marked *(planned)* does not exist yet. Apache-2.0; never connect any of this to real machinery.

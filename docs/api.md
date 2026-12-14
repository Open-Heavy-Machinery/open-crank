# The embedded control API (v1.0)

From 1.0.0, open-crank declares a public API and keeps it under [Semantic Versioning 2.0.0](https://semver.org/spec/v2.0.0.html): software that uses it "MUST declare a public API", and "Version 1.0.0 defines the public API". This page is that declaration. Your firmware uses it to run open-crank's reference units, or to talk to them over the bus, without depending on the rest of the repository.

How to put one unit on a board, step by step, is in [porting.md](porting.md). This page says what is promised and what is not. What each function, type, field and constant means is in the headers' own comments, and in the reference Doxygen generates from them (`tools/api_docs.sh`; [below](#the-reference)): this page does not repeat it.

## What the contract is

**The codec headers** (`portable/j1939/include/opencrank/`), every declaration in them:

| Header | What |
|---|---|
| `j1939.h` | `J1939Frame`, identifiers, TSC1, EEC1, ET1, EFL/P1 |
| `j1939_81.h` | NAME, Address Claimed, Cannot Claim, Request (J1939-81) |
| `j1939_diag.h` | DM1, and receiving a DM1 that comes as a BAM (J1939-21) |
| `oc_msgs.h` | OC_OPERATOR, OC_PUMP_CMD, and the addresses `OC_ADDR_MACHINE_CTRL`, `OC_ADDR_BENCH` |
| `oc_crane_msgs.h` | the crane's levers, valves and sensors (the controller's side) |
| `oc_ep_msgs.h` | the electrical plant's breakers, status and generators |
| `oc_me_msgs.h` | the two-stroke's telegraph, status and bridge lever |
| `version.h` | `OC_VERSION_MAJOR`, `_MINOR`, `_PATCH`, `_STRING`, `_NUMBER` |

**The call pattern of the four reference units:**

| Unit | Header | Functions | Most frames a step returns | Parameters |
|---|---|---|---|---|
| machine controller | `machine_ctrl.h` | `mc_init`, `mc_init_after_watchdog`, `mc_handle_frame`, `mc_step`, `mc_clear_fault`, `mc_state_name`, `mc_fault_name` | `MC_STEP_MAX_FRAMES` (5) | `McParams`, `MC_DEFAULT_PARAMS` |
| engine ECU (Level 2) | `ecu.h` | `ecu_init`, `ecu_handle_frame`, `ecu_step`, `ecu_width_ticks`; the wheel's `ecu_wheel_init`, `_tooth`, `_cam`, `_poll`, `_set_width`, `_status` | `ECU_STEP_MAX_FRAMES` (2) | `EcuParams`, `ECU_DEFAULT_PARAMS` |
| power management system | `pms_ctrl.h` | `pms_init`, `pms_handle_frame`, `pms_step` | `PMS_MAX_FRAMES` (4) | `PmsParams`, `PMS_DEFAULT_PARAMS` |
| propulsion controller | `propulsion_ctrl.h` | `pc_init`, `pc_handle_frame`, `pc_step` | `PC_STEP_MAX_FRAMES` (2) | `PcParams`, `PC_DEFAULT_PARAMS` |

That covers each function's signature and meaning (in [the reference](#the-reference)), the constants and enumerations in those headers, the fields of each `*Params` struct, and the **context rules** of [porting.md](porting.md): one context for each controller, two for the ECU (its wheel in the capture interrupt, its governor in the main loop), as written there.

**What each unit sends and reads on the bus** is in [bus-interface.md](bus-interface.md), and what it guarantees in [safety.md](safety.md). Changing the meaning of a frame, a signal or a requirement is changing the API.

## What may change, and how

- **A patch version** (1.0.x) fixes a defect without changing anything above.
- **A minor version** (1.x.0) may add: a field in a `*Params` struct, a function, a constant, a message, a unit. Start your parameters from the `*_DEFAULT_PARAMS` and set the fields you need by name, so that a new field takes its default:

  ```c
  McParams p = MC_DEFAULT_PARAMS;
  p.crane = true;
  mc_init(&ctx, &p);
  ```

  A new field may need you to recompile; it does not need you to change your code. That is not a breaking change (Zephyr's API lifecycle: a breaking change "forces users to modify their existing code in order to maintain the current behavior of their application").
- **A major version** (2.0.0): removing or renaming anything above, changing a signature, a constant's value, a field's type, or a meaning on the bus.

## What is not a contract

- **The contexts' fields** (`McCtx`, `EcuCtx`, `EcuWheel`, `PmsCtx`, `PcCtx`, and `EcuArmPoint`, `PmsSet` inside them). They are plain storage, declared in the header only so that you can allocate them statically. Their fields may change in any version: read the unit's state through what it sends, or through the functions above. (The reference platforms and tests read some fields for their reports; that is their business, not yours.)
- **`portable/*/src/`**, including `j1939_scaling.h`. Nothing there is installed.
- **Everything outside `portable/`**: the simulator, the runners, the bench, the tools. They change with each milestone.
- **Numbers that are calibration, not interface**: the default parameters' values may be tuned in a minor version when a finding asks for it. The change is listed in the CHANGELOG and [parameters.md](parameters.md).

## Promises

Every unit and codec, in every version of 1.x:

- **no heap**: no `malloc`, no `free`;
- **no `double`**: `float` only, so a single-precision FPU (the Cortex-M4F) does the arithmetic in hardware. `tools/check_portable.sh` fails on any soft-double helper in a Cortex-M4F build;
- **no blocking, no I/O, no clock**: a function returns, and the platform sends the frames it was given;
- **time is a `uint32_t` millisecond counter** that the platform keeps and that only goes up; every unit copes with its wrap-around. The ECU's wheel takes a free-running 32-bit timer's ticks, wrap-safe as well;
- **a step returns at most its `*_MAX_FRAMES`**: give it that much room and nothing is lost;
- **from the C library only `memcpy`, `memmove`, `memset` and `memcmp`**, the four functions GCC asks of every freestanding environment;
- **a fixed stack**: no recursion, no variable-size arrays, no indirect calls; the worst case of each public function, from the call graph, is in the [STM32G4 README](../platforms/stm32g4/README.md#stack-usage-of-the-controller).

## Limits that stay in 1.x

- **The reference ECU's governor does not know the Level 2 loop's delay** (F-101). With the bridge's 30-step capture path between the ECU and the plant, the governor oscillates at 750 rpm under the pump's full load. The reference controller's work speed (1000 rpm while the levers ask for flow) keeps it away from that. A governor that knows the delay is left for a later 1.x, as a new parameter.
- **The reference ECU's actual torque is an estimate** from the fuel it injects (F-99, [bus-interface.md](bus-interface.md)). With no boost sensor, it does not see the turbocharger's lag, which the simulated ECU's plant adds.
- **The units speak classical CAN at 250 kbit/s with 29-bit identifiers**, J1939-21 framing. CAN FD and 11-bit identifiers are out.

## How to use it

Build `portable/` for your target and install it. The library and the contract's headers are all a project needs:

```sh
cmake -S portable -B build-m4f -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=MinSizeRel
cmake --build build-m4f
cmake --install build-m4f --prefix /opt/opencrank
```

Then compile against `<prefix>/include` and link `<prefix>/lib/libopencrank_portable.a`. [`examples/api_consumer`](../examples/api_consumer) does exactly that, and nothing more. The controller governs the reference ECU in memory, with a toy engine in place of the plant, and the PMS, the propulsion controller and the crane mode run beside them. CI builds it for the Cortex-M4F and runs it on the host.

## The reference

`tools/api_docs.sh` generates an HTML reference of the contract's headers with Doxygen ([docs/api-reference/Doxyfile](api-reference/Doxyfile)): every function, type, field, constant and enumeration, from the comments in the headers. The contexts' fields are left out, since they are not contract. Doxygen comes pinned by SHA-256 from `tools/doxygen.sh`, into `~/.cache`, never from the system.

- **CI fails on an undocumented symbol or a malformed comment** (job `api`), and uploads the reference as the artifact `api-reference`.
- **A published reference, one per release tag,** *(planned)*: until then, the artifact of a CI run or `tools/api_docs.sh` locally.

## How the contract is checked

- **`tools/check_api.py`** extracts the contract from the headers: the prototypes (types only), the constants and enumerations with their values, the public structs' fields, the opaque structs' names, the default parameters. It compares them with the snapshot of the current major version, [`api/v1.0.0.txt`](../api/v1.0.0.txt). Anything removed or changed fails; anything added passes and is listed. It also checks `version.h` against the CHANGELOG, and that the headers this page declares above, the ones it reads and the `INPUT` of [`docs/api-reference/Doxyfile`](api-reference/Doxyfile) are the same, naming any header that is in one and not in another. It runs in CI (`portable/ on Cortex-M4F`) and in CTest (`api_snapshot`), on the source tree and on the installed headers.
- **`examples/api_consumer`**, as above.
- **`tools/check_portable.sh`**, unchanged since v0.4: the promises above, on a Cortex-M4F build.
- **`tools/api_docs.sh`**: every declaration in the contract's headers is documented ([The reference](#the-reference)).

A release that adds to the API writes the next snapshot (`tools/check_api.py --write`), so the next minor version is checked against it.

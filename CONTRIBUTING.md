# Contributing to open-crank

Pull requests are welcome, from people and from AI agents. It is early ([OHM 1.0](https://github.com/Open-Heavy-Machinery/.github/blob/main/releases/ohm-1.0.md) *(planned)* says which parts are already stable), so a well-argued issue is worth as much as a pull request: a parameter with its source, a byte layout checked against your copy of SAE J1939-71, or your own controller and what broke. The organisation's issue templates ask for what helps.

This page says how to set up, what to run before a pull request, and the rules that keep open-crank's reference firmware real firmware.

## Set up

A C11 compiler, CMake, and `python3` 3.10 to 3.14 for open-tick's profile compiler. Clone with the submodule:

```sh
git clone --recursive https://github.com/Open-Heavy-Machinery/open-crank.git
cd open-crank
external/open-tick/tools/profile/install.sh     # a venv in ~/.cache, pinned by SHA-256, no sudo
cmake -S . -B build -DOC_WERROR=ON
cmake --build build -j
```

For anything in `portable/` or `platforms/stm32g4/`, the pinned Arm toolchain: `export PATH="$(tools/board/arm_toolchain.sh):$PATH"` (into `~/.cache`, SHA-256 checked, no sudo).

## Checks before a pull request

CI runs every one of these on each push ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)), and its result is the reference: a figure that depends on the compiler, such as stack or size, is CI's, not your machine's.

| # | What | Run it locally | CI job |
|---|---|---|---|
| 1 | Build and test, warnings as errors | `ctest --test-dir build --output-on-failure -j "$(nproc)"` | `host`: gcc and clang, Debug and Release |
| 2 | Sanitizers | configure with clang and the job's `-fsanitize=…` flags, then 1 | `sanitizers` |
| 3 | `portable/` is firmware: Cortex-M4F build, undefined symbols, stack, includes | `tools/check_portable.sh` (Arm toolchain) | `portable/ on Cortex-M4F` |
| 4 | The embedded API keeps its snapshot; the version agrees with the CHANGELOG | `python3 tools/check_api.py` | `portable/ on Cortex-M4F` |
| 5 | Every declaration of the API's headers documented | `tools/api_docs.sh build/api` (Doxygen pinned, into `~/.cache`) | `api` |
| 6 | MISRA-oriented check of `portable/`, against the baseline | `tools/check_misra.sh` (CI's cppcheck), or `tools/check_misra_docker.sh` | `misra` |
| 7 | The STM32G4 firmware, without CubeIDE and without CubeMX code | `cmake -S platforms/stm32g4 -B build-stm32g4 -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/arm-none-eabi.cmake -DOC_WERROR=ON && cmake --build build-stm32g4` (Arm toolchain) | `firmware` |
| 8 | Traces unchanged against the base branch, byte for byte | `tools/compare_traces.sh <base build> <your build> scenarios` | `traces` |
| 9 | Tests that can fail | `tools/mutation_check.sh` | `mutation`, in four shards |
| 10 | The acceptance suite fails each broken controller; every safety requirement is checked | `tools/accept_mutants.sh` and `python3 tools/check_requirements.py` | `mutation`, shard 1 |
| 11 | The DBC agrees with the encoders | `tools/check_dbc.sh build` (cantools from `tools/requirements-dbc.txt`) | `dbc` |
| 12 | The Level 2 wiring diagrams agree with `WIRING-L2.md` | `tools/wireviz.sh --check` | `wiring` |
| 13 | The `vcan` demo, the acceptance suite and free operation on `vcan` | with `vcan0` (or `unshare -rn`): `tools/vcan_demo_check.sh build vcan0`, `tools/accept_vcan.sh build vcan0`, `tools/free_vcan_check.sh build vcan0 crane` | `vcan-demo`, in six shards |
| 14 | `crane_mj` with MuJoCo's crane | open-crane at CI's `OPEN_CRANE_COMMIT`, its `requirements.txt` in a virtual environment, configure with `-DOC_CRANE_MJ_PEER="python <open-crane>/ohm_cosim.py --state-port 0"`, then `ctest --test-dir build -L crane_mj` | `crane_mj` |
| 15 | The README and the guide, verbatim | their commands, as written | `readme` |

On a board (no CI can): `tools/board/bench.sh` for Level 1, and `wirecheck.py`, `ecucheck.py` and `hilrun.py` for Level 2 ([docs/guide.md](docs/guide.md#run-the-demo-on-a-real-board)). A change to the firmware says in its pull request whether it ran on a board, and how.

If you cannot run a check, say so in the pull request; CI will.

## Rules of this repository

1. **`portable/` is firmware.** It depends on nothing but `<stdint.h>`, `<stdbool.h>` and `<stddef.h>`: no `printf`, `malloc`, files, sockets, OS calls, `double` or open-tick ([ARCHITECTURE.md §3](ARCHITECTURE.md)). `tools/check_portable.sh` enforces it. A change there changes the reference firmware every board runs, and may change the API: say so first, in an issue or in the pull request's description, and expect it to be discussed.
2. **MISRA-oriented, honestly.** A new finding in `portable/` is fixed, or kept in `tools/misra-baseline.txt` with a documented deviation in [docs/misra_deviations.md](docs/misra_deviations.md). It does not imply compliance, and the rule texts are never copied here.
3. **The embedded API follows Semantic Versioning** ([docs/api.md](docs/api.md)). Removing or changing anything in the snapshot is a major version; adding is a minor one. The version in `version.h` and the CHANGELOG's section go together, in the release's pull request.
4. **Moving code must not move behaviour.** Every scenario's trace is compared byte for byte with the base branch. A pull request that changes behaviour on purpose says so and carries the `behaviour-change` label.
5. **A test that cannot fail proves nothing.** A safety behaviour gets a mutation in `tools/mutation_check.sh` or a broken controller in `tools/accept_mutants.sh`, and every safety requirement in [docs/safety.md](docs/safety.md) is checked by a criterion or a test.
6. **Every number has a source.** A parameter is marked as sourced, estimated or inherited, and a correction cites where it comes from ([docs/parameters.md](docs/parameters.md)). Figures in a document or a pull request are copied from the output or the file that holds them.
7. **No code generated by STM32CubeMX and no text under STMicroelectronics' copyright** in the repository. ST's CMSIS and HAL are fetched at build time, pinned by SHA-256; CI fails on CubeMX-generated code.
8. **SAE J1939 is a paywalled standard.** Layouts here are original work from public sources; never paste the standard's text.
9. **Nothing stronger than the code.** What does not exist yet is marked *(planned)*. "It builds" is not "it works": on a board, it works when it passes on the bus.

## Pull requests

- **Description**, in English, with the organisation's template: what changes, the checks above with their results, and the public pages it makes stale (the wiki, the website, the profile, a release's notes).
- **Commits** in English, in the repository's style (`area: what changed`). If an AI agent helped, say so with an `Assisted by:` trailer naming it.
- **Ready for review** only once CI is green on the last commit.

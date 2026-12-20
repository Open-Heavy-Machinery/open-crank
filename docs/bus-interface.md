# Bus interface (Level 1)

This is the contract between the simulated machine and a **Level 1 device under test**: a machine controller that asks the engine for speed and reads its status. If you write your own controller, this page is all it needs to know. The reference implementation is [`portable/machine_ctrl`](../portable/machine_ctrl).

Everything travels as 29-bit CAN frames with J1939 framing, so the same controller works against the SIL on `vcan`, in an emulator, and (from v0.2) on a real board.

**Machine-readable form: [`open-crank.dbc`](../open-crank.dbc).** Every message below, with its signals, scaling, value tables, period (`GenMsgCycleTime`) and, for each field this page gives an SPN, that SPN (the signal attribute `SPN`), as a DBC for cantools, SavvyCAN or Vector tools (`ProtocolType "J1939"`, `VFrameFormat` J1939PG; identifiers with the nominal source addresses). **This page is the contract; the DBC must agree with it**, and CI checks that it agrees with the code that puts the frames on the bus: `tests/dbc_vectors.c` encodes frames with open-crank's encoders and `tools/check_dbc.py` decodes them with the DBC, signal by signal (`tools/check_dbc.sh`, which also checks that 27 deliberate errors in the DBC are caught). It also checks each signal's SPN against this page. DBC cannot describe J1939 transport: a DM1 with two codes or more travels as a BAM (TP_CM_BAM, TP_DT), and a reader reassembles it itself.

> **Verify against your copy of SAE J1939-71.** The J1939 layouts below are original work from public sources. The repository ships no spec text.

## Bus

Classical CAN (CAN 2.0B, not CAN FD), 29-bit identifiers, 8-byte data field, J1939-21 framing. On a real bus, 250 kbit/s, the rate of the J1939-11 physical layer. On `vcan` the bit rate does not apply.

With a slcan USB-CAN adapter:

```sh
sudo slcand -o -c -s5 /dev/serial/by-id/<your-adapter> can0 && sudo ip link set can0 up
```

## Nodes and addresses

| Node | Source address | Sends | Notes |
|---|---|---|---|
| Engine (simulated engine ECU) | `0x00` | EEC1, ET1, EFL/P1 | Engine #1. Silent while the key is off. |
| Machine controller (device under test) | `0x27` | TSC1 (to `0x00`), OC_PUMP_CMD, DM1; on the two-engine machines also Request and Address Claimed | Default of the reference controller; the engine accepts TSC1 from any address. |
| Bench (operator panel, environment) | `0xFC` | OC_OPERATOR; on the machine `crane` also OC_CRANE_LEVERS and OC_CRANE_SENSORS (v0.9) | Always on. With `--cab` (v1.2, `crane` and `crane_mj`) it sends neither OC_OPERATOR nor OC_CRANE_LEVERS: a cab does. |
| A cab (free operation, v1.2) | any other, given with `--cab` | OC_OPERATOR, OC_CRANE_LEVERS | Your own node; open-crank does not simulate it. |
| Engine B (simulated engine ECU, two-engine machines, v0.5) | `0x01` | EEC1, ET1, EFL/P1, DM1, Address Claimed | Machines `twin` and `mixed` (`--machine`). Runs on its own low-idle governor; the device under test does not command it. |

**Two-engine machines (v0.5).** On `twin`, `mixed`, `twin_conflict_a_wins` and `twin_conflict_b_wins`, both engines claim their addresses with J1939-81 at key-on and send nothing else for 250 ms (see "Address claiming" below). Engine A is at `0x00` and engine B at `0x01`. The reference controller claims `0x27` there too, and follows its engine by NAME. The machine `single`, every scenario's before v0.5, claims nothing: its engine transmits from key-on and the controller commands `0x00`, as before.

## Messages

Byte numbers are **0-based** (J1939 documents count from 1). Unused bytes and bits are `0xFF` / `1`. One-byte values `0xFB`–`0xFF` and two-byte values above `0xFAFF` mean "error" or "not available" and must not be read as numbers.

**The 10 ms exchange.** On the single-engine machine, the operator's controls, the controller, the engine and the pump trade these frames. Each message is specified below; the timeouts are in [safety.md](safety.md) (SR-4) and [ARCHITECTURE.md](../ARCHITECTURE.md#45-machine-controller-core-portablemachine_ctrl). In a run of `hoist_step`, the frame log shows EEC1 first at every step, then TSC1 and OC_PUMP_CMD.

```mermaid
sequenceDiagram
    participant O as Operator's controls (0xFC)
    participant C as Machine controller (0x27)
    participant E as Engine (0x00)
    participant P as Hydraulic pump
    O->>C: OC_OPERATOR every 20 ms: target speed, hoist lever
    loop every 10 ms
        E->>C: EEC1: engine speed, torque, who controls the engine
        C->>E: TSC1: requested speed, counter and checksum
        C->>P: OC_PUMP_CMD: pump displacement
    end
    Note over E: no valid TSC1 for 200 ms: back to its own idle governor
    Note over C: no valid EEC1 for 200 ms: FAULT (SR-4)
```

### Bench test frame (bench → board, test only)

`0x18FF2DFC` (PGN `0xFF2D`, from the bench, `0xFC`), 8 bytes of `0xFF`. The bench sends it every step while the scenario signal `test.dut_hang` is 1. Only the hang-test build `oc-stm32g4-demo-hangtest` reacts: it stops its control loop, so that the watchdog can be tested (`tools/board/watchdog_check.sh`). The reference controller and any other device under test ignore it.

### Bench test claim (bench → controller, test only, v0.5)

`0x18EEFF27`: Address Claimed for `0x27` with the NAME `0x30001E00FFE00000`, the reference controller's with identity number 0, so it is the lower. The bench sends it once, when the scenario signal `test.mc_address_claim` goes to 1, as another node taking the controller's address would (`scenarios/twin/mc_address_lost.csv`). It needs a controller that claims; a controller that does not ignores it.

### TSC1, Torque/Speed Control 1 (PGN 0, to the engine), every 10 ms while overriding

| Byte | Content | Scaling |
|---|---|---|
| 0, bits 0-1 | Override control mode (SPN 695): `00` disabled, `01` speed control, `10` torque control, `11` speed/torque limit | |
| 0, bits 2-3 | Requested speed control conditions (SPN 696) | ignored by the simulated engine |
| 0, bits 4-5 | Override control mode priority (SPN 897), `00` highest .. `11` lowest | ignored by the simulated engine |
| 1-2 | Requested speed (SPN 898), little-endian | 0.125 rpm/bit |
| 3 | Requested torque (SPN 518) | 1 %/bit, offset −125 % |
| 7 | Message counter (SPN 4206) in bits 0-3, message checksum (SPN 4207) in bits 4-7 | **required since v0.3.1.** The counter goes up by 1 on every TSC1 you send, and 15 wraps to 0. The checksum is `((sum >> 4) + sum) & 0x0F`, where `sum` adds data bytes 0-6, the counter and the four bytes of the 29-bit identifier (`id & 0xFF`, `(id >> 8) & 0xFF`, `(id >> 16) & 0xFF`, `id >> 24`), as J1939-71 defines it. See `j1939_tsc1_checksum()` |

Identifier example: priority 3, from `0x27` to `0x00` → `0x0C000027`.

### EEC1, Electronic Engine Controller 1 (PGN 61444, broadcast), every 10 ms

| Byte | Content | Scaling |
|---|---|---|
| 0, bits 0-3 | Engine torque mode (SPN 899) | `0` while the engine's own governor is in control, `0xF` (not available) otherwise |
| 1 | Driver's demand engine percent torque (SPN 512) | 1 %/bit, offset −125 % |
| 2 | Actual engine percent torque (SPN 513) | 1 %/bit, offset −125 % |
| 3-4 | Engine speed (SPN 190), little-endian | 0.125 rpm/bit |
| 5 | Source address of the controlling device (SPN 1483) | your address while your TSC1 is honoured; `0x00` otherwise |

Percent torque is relative to the engine reference torque, 1600 Nm for `d936la6`.

**Engine torque (v1.0, F-99).** Both engine ECUs fill SPN 512 and 513 as J1939 defines them, in percent of the reference torque:
- SPN 512, the driver's demand: the governor's fuel times the full-load indicated torque at the engine's speed (the full-load brake curve plus friction).
- SPN 513, the actual torque: the indicated torque. The simulated ECU (`sim/runtime/src/engine_four_stroke.c`) reads it from its plant, so a turbocharger still spooling shows as actual below demand. The reference engine ECU on the board (`portable/engine_ecu/src/ecu.c`) estimates it from the fuel it injects, with the same curve and reference in its parameters (`EcuParams`, [parameters.md](parameters.md)). It has no boost sensor, so its SPN 513 equals its SPN 512.

Until v0.9 the reference ECU sent its governor's fuel percentage in both (F-99); a controller that read torque saw different numbers from the two ECUs at the same operating point. The reference controller does not read them: its anti-stall uses the speed in SPN 190 (SR-36).

### ET1, Engine Temperature 1 (PGN 65262), every 1000 ms

| Byte | Content | Scaling |
|---|---|---|
| 0 | Engine coolant temperature (SPN 110) | 1 °C/bit, offset −40 °C |

### EFL/P1, Engine Fluid Level/Pressure 1 (PGN 65263), every 500 ms

| Byte | Content | Scaling |
|---|---|---|
| 3 | Engine oil pressure (SPN 100) | 4 kPa/bit |

### DM1, active diagnostic trouble codes (PGN 65226, broadcast from the engine), every 1000 ms and at once on a change (since v0.3.1)

| Byte | Content | Values |
|---|---|---|
| 0 | Lamps, 2 bits each: MIL (bits 7-6), red stop (5-4), amber warning (3-2), protect (1-0) | `00` off, `01` on |
| 1 | Lamp flash status | `0xFF` |
| 2 + 4k … 5 + 4k | DTC k: SPN bits 0-7; SPN bits 8-15; SPN bits 16-18 in bits 7-5 and FMI in bits 4-0; conversion method in bit 7 (0) and occurrence count in bits 6-0 | no active code: one DTC of all zeros |

The simulated engine reports two codes:
- `fault.engine_dtc_red`: SPN 100 (oil pressure) FMI 1, with the red stop lamp. A controller must release, as for any fault.
- `fault.engine_dtc_amber`: SPN 110 (coolant temperature) FMI 16, with the amber lamp. A controller should limp home.

With one code or none, DM1 is one 8-byte frame, padded with `0xFF`. With two, it is 10 bytes and travels as a **BAM** (J1939-21):
- a TP.CM to global, `0x18ECFF00`: control byte 32, size, number of packets, `0xFF`, PGN `0x00FECA` low byte first;
- then TP.DT frames, `0x18EBFF00`, 50 ms apart, each with its sequence number and 7 bytes, the last one padded with `0xFF`.

The reference controller drops a BAM whose packet is out of sequence or later than 750 ms (T1). The engine itself keeps running: the codes are reports, not shutdowns.

### DM1 of the machine controller (PGN 65226, broadcast from the controller), every 1000 ms

The controller reports its own faults with DM1, in the layout above, from its own address: priority 6, `0x18FECA27` from `0x27` (`DM1_MC` in the DBC). The first one goes out with the controller's first step, then one every 1000 ms. It is periodic only: the reference does not send one at once when its state changes, so a new fault reaches the bus within 1 s.

| State | Lamps | DTC |
|---|---|---|
| WAIT_ENGINE, RUN | all off | none (one DTC of all zeros) |
| FAULT | red stop on, the others off | one: SPN 520192 + the fault number, FMI 31 (condition exists), occurrence count 1 |

520192 (`0x7F000`) is the start of J1939's proprietary SPN range. The fault numbers are those of `McFault` (`portable/machine_ctrl/include/opencrank/machine_ctrl.h`):

| SPN | Fault |
|---|---|
| 520193 | engine status lost (no valid EEC1 within 200 ms) |
| 520194 | overspeed |
| 520195 | stall |
| 520196 | override rejected (EEC1 does not show the controller in control) |
| 520197 | watchdog reset (the board restarted after its watchdog fired) |
| 520198 | the engine's red stop lamp |
| 520199 | engine address lost (J1939-81, v0.5: no address carries its engine's NAME any more) |
| 520200 | own address lost (J1939-81, v0.5): never on the bus, because the controller has then lost `0x27` and is silent; it shows in the trace |

The controller keeps one fault, so its DM1 always has at most one code and is always one frame: it never needs a BAM. The simulated machine does not read it.

### OC_OPERATOR, operator controls (open-crank, PGN 65312 / `0xFF20`, from `0xFC`), every 20 ms

**Not part of J1939.** Proprietary B range. Stands in for a CAN joystick or operator panel.

| Byte | Content | Scaling |
|---|---|---|
| 0-1 | Target engine speed (hand throttle), little-endian | 0.125 rpm/bit; `0xFFFF` = not set |
| 2 | Hoist lever | 0.4 %/bit (0–100 %) |
| 3, bits 0-1 | Fault-reset button | `00` released, `01` pressed |

### OC_PUMP_CMD, hoist pump displacement (open-crank, PGN 65313 / `0xFF21`, from the controller), every 10 ms

**Not part of J1939.** Stands in for the pump's proportional-solenoid output.

| Byte | Content | Scaling |
|---|---|---|
| 0 | Displacement command | 0.4 %/bit (0–100 %) |

## Address claiming (J1939-81)

**Status:**
- **The codec is built:** `portable/j1939/src/j1939_81.c`, with `opencrank/j1939_81.h` and `tests/test_j1939_81.c`. The DBC has its messages.
- **The simulated engines claim** on the two-engine machines (`sim/runtime/src/engine_four_stroke.c`, `tests/test_two_engines.c`):
  - at key-on, each sends Address Claimed for its address and sends nothing else for 250 ms, counted from that first claim;
  - each answers a Request for Address Claimed to global or to its address, with Address Claimed again;
  - a node that claims its address with a higher NAME gets Address Claimed again;
  - if the other node's NAME is lower, the engine sends Cannot Claim once and stays silent until key-off, taking no TSC1;
  - each ECU accepts TSC1 to the address it holds, or to global.
- **The reference controller claims** on the two-engine machines (`McParams.address_claiming`; `portable/machine_ctrl`, `tests/test_mc_claim.c`):
  - at its first step it sends a Request for Address Claimed to global (`0x18EAFF27`), then Address Claimed for `0x27` (`0x18EEFF27`) with its NAME. The Request goes first, so that nothing but answers follows the claim within 250 ms. Then it sends nothing else for 250 ms, counted from that claim: its first TSC1, pump command and DM1 come 250 ms after its first step;
  - **its engine is the address of the last Address Claimed carrying its engine's NAME** (`0x30000000FFE00001`, engine A's). Until it has one, or once it loses it (that NAME sends Cannot Claim, or another NAME claims that address), the engine is unbound. EEC1 and DM1 then count from no address. It sends no TSC1 at all, since there is no engine to address, and it commands the pump to 0. In RUN, it goes to FAULT with "engine address lost" (SPN 520199);
  - it answers a Request for Address Claimed to global or to `0x27`;
  - another NAME claiming `0x27`: against a higher one it sends Address Claimed again. A lower one wins: the controller sends Cannot Claim (`0x18EEFFFE`) once and then nothing else: no TSC1, no pump command, no DM1. It stays in FAULT with "own address lost", which no fault reset clears, until it is restarted. The engine then returns to low idle through its 200 ms TSC1 timeout, and the pump command goes stale to 0.
- **The reference engine ECU claims** when `EcuParams.address_claiming` is on (v0.9; `portable/engine_ecu`, `tests/test_ecu.c`). It is off by default, so `single` and Level 2's v0.4 runs do not change. On, it behaves as the simulated engines above, with power-on as key-on: Address Claimed at its first step, EEC1 only 250 ms later, an answer to every Request for Address Claimed to global or to its address, and in a conflict the lower NAME keeps the address. If it loses, it sends Cannot Claim once, then nothing, and takes no TSC1 until it restarts. Level 2 turns it on for a machine with claiming, such as `crane`, with engine A's address and NAME. On the board this is the firmware `oc-stm32g4-ecu-claim`.
- **The machine `single` does not claim**, and neither does the controller there (`MC_DEFAULT_PARAMS`, the maintainer's decision of 2026-12-03). The engine of `single` sends no Address Claimed, so a controller that followed it by NAME would never find it. `single`'s traces stay byte for byte as before v0.5. On `vcan` the claiming controller is `open-crank-mc --claim`; on the board it is the firmware `oc-stm32g4-demo-claim`.

> **Sources.** Each value below cites a public source; open-crank has no copy of SAE J1939-81. Where no public source was found, the row says **unverified**: check it against your copy of SAE J1939-81 or the SAE J1939DA digital annex.
> - [Linux] the Linux kernel's J1939 stack: `include/uapi/linux/can/j1939.h` and `net/can/j1939/address-claim.c` (GPL-2.0, read on 2026-12-03), and its documentation, [docs.kernel.org/networking/j1939.html](https://docs.kernel.org/networking/j1939.html);
> - [AgIsoStack] AgIsoStack++'s NAME class, `isobus/include/isobus/isobus/can_NAME.hpp` (ISO 11783, whose NAME is J1939's; read on 2026-12-03).

### The NAME

A 64-bit number. Each field's bits:

| Bits | Field | Source |
|---|---|---|
| 0-20 | Identity number (21 bits): the manufacturer's serial number | [Linux] `j1939.h` |
| 21-31 | Manufacturer code (11 bits) | [Linux] |
| 32-34 | ECU instance (3 bits) | [Linux] |
| 35-39 | Function instance (5 bits) | [Linux] |
| 40-47 | Function (8 bits) | [Linux] |
| 48 | Reserved: sent as 0, ignored when read | [Linux] |
| 49-55 | Vehicle system (7 bits) | [Linux] |
| 56-59 | Vehicle system instance (4 bits) | [Linux] |
| 60-62 | Industry group (3 bits) | [Linux] |
| 63 | Arbitrary address capable | [Linux] |

**Arbitration: the lower NAME wins an address.** [Linux] `address-claim.c` keeps the claimer whose NAME is lower, and drops the one whose NAME is higher. A node that is arbitrary-address capable has bit 63 set, so it loses against every node that is not. `j1939_name_wins(a, b)` is `a < b`, and a NAME does not win against itself.

### Messages

| Message | Identifier | Data | Source |
|---|---|---|---|
| **Address Claimed**, PGN 60928 (`0x0EE00`), to global | priority 6, from the claimed address: `0x18EEFF00` from the engine, `0x18EEFF27` from the controller | 8 bytes: the NAME, least significant byte first | [Linux]: PGN `J1939_PGN_ADDRESS_CLAIMED 0x0ee00`; the payload read with `le64_to_cpup`, and 8 bytes required |
| **Cannot Claim**: Address Claimed from the null address `0xFE` | `0x18EEFFFE` | 8 bytes: the NAME | [Linux]: `J1939_IDLE_ADDR 0xfe`; the documentation names PGN `0x0ee00` "Address Claim/Cannot Claim Address" |
| **Request**, PGN 59904 (`0x0EA00`), to a node or to global | priority 6: `0x18EAFF27` from the controller, to global | 3 bytes: the requested PGN, least significant byte first. `00 EE 00` asks for Address Claimed | [Linux]: `J1939_PGN_REQUEST 0x0ea00`; the requested PGN read as `data[0] \| data[1] << 8 \| data[2] << 16` |

The addresses: `0x00` to `0xFD` can be claimed (`J1939_MAX_UNICAST_ADDR 0xfd`), `0xFE` is the null address and `0xFF` the global one [Linux]. **Priority 6** for Address Claimed and Request is open-crank's choice, the priority it sends information at. It is **unverified** as J1939-81's default.

### When a node may transmit after claiming

- **Verified:** a node must not transmit until 250 ms after it has claimed an address, except to answer a Request for Address Claimed. The claim holds if no contending claim arrives within those 250 ms. [Linux] quotes this in `address-claim.c` from ISO 11783-5 §4.5.2 (d): "No CF shall begin, or resume, transmission on the network until 250 ms after it has successfully claimed an address except when responding to a request for address-claimed." Its documentation says: "If no-one else contests the address claim within 250ms after transmission, the kernel marks the NAME-SA assignment as valid." This is ISO 11783-5's wording, quoted by the kernel, not J1939-81's: the page has not checked J1939-81 itself. The same comment adds that the 250 ms count from the first Address Claimed, even if the node sends another one in that time to settle a contention.
- **Unverified:** whether nodes at addresses 0-127 and 248-253 may begin at once, without the 250 ms wait. No public source read here states it. **The maintainer's decision (2026-12-03): every claim waits 250 ms**, the more conservative reading. The simulated engines (`0x00`, `0x01`) are in that range, so they would start 250 ms earlier if the exception holds.

### The NAME field values open-crank uses

| Field | Value | Provenance | Source |
|---|---|---|---|
| Industry group | 3, construction equipment (a crane) | J1939 | [AgIsoStack] `IndustryGroup`: `Global = 0`, `OnHighwayEquipment = 1`, `AgriculturalAndForestryEquipment = 2`, `ConstructionEquipment = 3`, `Marine = 4`, `IndustrialOrProcessControl = 5`; 6 and 7 reserved |
| Function, engines | 0, engine | J1939 | [AgIsoStack] `Function`: `Engine = 0`, under "Common Functions" |
| Function, the controller | 30, management computer #1 ("manages vehicle systems, i.e. powertrain") | Choice | [AgIsoStack] `Function`: `ManagementComputerOne = 30`, under "Common Functions". No public source read here names a function for a machine's supervisory controller; this is the closest. **Unverified** against J1939DA |
| Function instance | engine A 0, engine B 1 | Choice | Tells two engines of one machine apart. In a conflict over one address, engine A's lower NAME wins (`twin_conflict_a_wins`) |
| Vehicle system, its instance | 0, 0 | Choice | Not set by any source read here. **Unverified** |
| Manufacturer code | 2047, the field's largest value | Choice | **Unverified:** the code must be assigned to no real manufacturer. No public source read here lists the unassigned codes; SAE J1939DA does |
| Identity number | engine A 1, engine B 2, the controller 3 | Choice | Unique per node of a machine. `twin_conflict_b_wins`'s engine B has 0, and the bench's test claim of `0x27` also uses 0, so that each is the lower NAME |
| Arbitrary address capable | 0 (no) | Choice | No engine or controller in v0.5 picks another address: that is out of v0.5's scope |

**The engines' NAMEs** (`profiles/machines/*.yml`; every field not listed is 0):

| Engine | Identity | Function instance | NAME | Machines |
|---|---|---|---|---|
| A, `d936la6` at `0x00` | 1 | 0 | `0x30000000FFE00001` | `single` (no claim), `twin`, `mixed`, `twin_conflict_a_wins` |
| B at `0x01` (`0x00` in `twin_conflict_a_wins`) | 2 | 1 | `0x30000008FFE00002` | `twin` (`d936la6`), `mixed` (`d9508a7`), `twin_conflict_a_wins` (`d936la6`) |
| B at `0x00`, `twin_conflict_b_wins` | 0 | 0 | `0x30000000FFE00000` | `twin_conflict_b_wins` (`d936la6`) |

Engine A's NAME is the lower in `twin_conflict_a_wins`, so it keeps `0x00`. In `twin_conflict_b_wins` engine B's is the lower: when engine B is keyed on, it takes `0x00` from engine A.

**The controller's NAME** (`MC_NAME_DEFAULT`): identity number 3, manufacturer code 2047, function 30, industry group 3, every other field 0: `0x30001E00FFE00003`. The NAME of its engine (`MC_ENGINE_NAME_DEFAULT`) is engine A's, `0x30000000FFE00001`; `tests/test_two_engines.c` checks it against every machine that claims.

**Do a crane's two engines share one J1939 segment? Unverified.** A search for public sources (2026-12-03) found only secondary mentions:
- separate CAN networks for the carrier and the superstructure are common on mobile cranes, joined through slip rings;
- some designs carry the engine's diagnostics on rings of their own.

No primary source read here says whether the two engines share a segment: the one manufacturer document found could not be fetched. The bench models one segment either way, because that is what exercises J1939-81.

## The two-stroke engine's control interface (v0.6)

**Not part of J1939, and not MAN's or Mitsui's.** A real ME engine's control system is not controlled over J1939, and its own interface is proprietary. For the two-stroke engine `s50me` open-crank defines its own three messages, "ME-style" only in what they carry: an order from the bridge's remote control (the device under test), the engine's status, and the bridge lever. They use J1939's 29-bit framing in the Proprietary B range, broadcast, so the CAN bridge, the DBC and open-rig read them like the rest; the codec is `portable/j1939` (`opencrank/oc_me_msgs.h`).

| Node | Address | Sends |
|---|---|---|
| Remote control (device under test) | `0x27` | OC_ME_TELEGRAPH |
| Engine control system (simulated) | `0x00` | OC_ME_STATUS |
| Bench (the bridge lever) | `0xFC` | OC_ME_BRIDGE |

Speeds are **signed** (ahead > 0, astern < 0): two bytes, little-endian, 0.01 rpm/bit, offset −320 rpm, so `0x0000` is −320 rpm, `0x7D00` is 0 rpm and `0xFAFF` is +322.55 rpm; above `0xFAFF`, not available. Two-bit flags are `00` off, `01` on.

### OC_ME_TELEGRAPH, the remote control's order (open-crank, PGN 65328 / `0xFF30`, `0x0CFF3027`), every 100 ms

| Byte | Content | Scaling |
|---|---|---|
| 0-1 | Speed order: > 0 ahead, < 0 astern, 0 stop | signed speed, as above |
| 2, bits 0-1 | Fault reset | `00` no, `01` yes |
| 7, bits 0-3 | Message counter: the sender adds 1 per frame, 15 wraps to 0 | |
| 7, bits 4-7 | Checksum: the algorithm of TSC1's SPN 4207 (J1939-71) over bytes 0-6, the counter and the four bytes of the identifier | |

The engine control system ignores an order whose checksum does not match, as if it had not arrived ([safety.md](safety.md), SR-19). A non-zero order from stop starts the engine in its direction; 0 stops it; the opposite sign reverses it through stop (SR-20). Orders older than 500 ms count as lost: the engine **holds the last valid order** and reports the remote control lost (SR-18).

### OC_ME_STATUS, the engine's status (open-crank, PGN 65329 / `0xFF31`, `0x0CFF3100`), every 100 ms

| Byte | Content | Scaling |
|---|---|---|
| 0-1 | Engine speed | signed speed, as above |
| 2 | Fuel index | 0.4 %/bit (0–100 %) |
| 3 | Starting-air receiver pressure | 0.2 bar/bit (0–50 bar) |
| 4, bits 0-3 | State: `0` off, `1` ready, `2` starting (on air), `3` running, `4` stopping (fuel cut, to stop or reverse), `5` shutdown | |
| 4, bits 4-5 | Local control: the engine room has taken control | flag |
| 4, bits 6-7 | Auxiliary blowers running | flag |
| 5, bits 0-1 | Shutdown active (SR-15, SR-16) | flag |
| 5, bits 2-3 | Slowdown active (SR-17) | flag |
| 5, bits 4-5 | Remote control lost: no valid order for 500 ms (SR-18) | flag |
| 5, bits 6-7 | Start blocked: a start failed or had no air; cleared by a stop order | flag |
| 6, bits 0-3 | Shutdown cause: `0` none, `1` overspeed, `2` lube-oil pressure | |
| 6, bits 4-7 | Slowdown cause: `0` none, `1` jacket-water temperature | |

### OC_ME_BRIDGE, the bridge lever (open-crank, PGN 65330 / `0xFF32`, `0x18FF32FC`, from the bench), every 100 ms

Stands in for the lever's own wiring to the remote control.

| Byte | Content | Scaling |
|---|---|---|
| 0-1 | The lever's speed order | signed speed, as above |
| 2, bits 0-1 | Fault-reset button | `00` released, `01` pressed |

## The power management interface (v0.7)

**Not part of J1939.** The machine `power` is four generator sets on one main switchboard, after the SHUREI II's electrical plant. Its device under test is a **power management system (PMS)**. The PMS commands each set's engine with standard TSC1, in speed mode, at the engine's own address. It commands the switchboard with open-crank's own messages, `OC_EP_*`. J1939 has generator-set messages: the Basler DGC-2020 manual (9400200990 Rev X, table 4-5) lists PGNs 65018, 65028, 65029 and 65030 with their byte positions, but not their resolutions, and SAE J1939-75, the generator-set application layer, was not read. So open-crank defines its own three messages. They use J1939's 29-bit framing in the Proprietary B range, broadcast, as `OC_ME_*` does. The codec is `portable/j1939` (`opencrank/oc_ep_msgs.h`), and the switchboard's side is `sim/runtime/src/switchboard.c`.

| Node | Address | Sends |
|---|---|---|
| PMS (device under test) | `0x27` | TSC1 to each set (`0x00`–`0x03`), OC_EP_BREAKER |
| Generator sets 1–4 (simulated engine ECUs) | `0x00`–`0x03` | EEC1, ET1, EFL/P1, DM1, Address Claimed, as engines A–D |
| Main switchboard (simulated) | `0x50` | OC_EP_STATUS, OC_EP_GEN |

The switchboard's address is open-crank's choice: no other node of open-crank uses it. No public source read here assigns an address to a switchboard. The switchboard does not claim it (J1939-81). It is always powered: in a blackout it reports the blackout instead of going silent. Generator N is engine N's. Two-bit orders are `00` off (open, restore), `01` on (close, shed), `11` no order; `10` reads as no order. Two-bit flags are `00` off, `01` on. Powers are signed: two bytes, little-endian, 0.5 kW/bit, offset −16,000 kW, so `0x7D00` is 0 kW. A negative power is a set driven as a motor.

### OC_EP_BREAKER, the PMS's order to the switchboard (open-crank, PGN 65344 / `0xFF40`, `0x0CFF4027`), sent when the PMS has an order

| Byte | Content | Scaling |
|---|---|---|
| 0 | Breaker orders: generator 1 in bits 0-1, 2 in bits 2-3, 3 in bits 4-5, 4 in bits 6-7 | two-bit order: open, close, no order |
| 1, bits 0-1 | Non-essential load: shed or restore | two-bit order |
| 2 | Set orders (since v0.7 step 4): set 1 in bits 0-1 … set 4 in bits 6-7 | two-bit order: `00` stop, `01` start, `11` no order |
| 7, bits 0-3 | Message counter: the sender adds 1 per frame, 15 wraps to 0 | |
| 7, bits 4-7 | Checksum: the algorithm of TSC1's SPN 4207 (J1939-71) over bytes 0-6, the counter and the four bytes of the identifier | |

The message has no period: the PMS sends one when it has an order. The switchboard takes it from any source address. It **refuses** a frame whose checksum does not match, or whose counter is the counter of the last order it took. A refused frame is counted and changes nothing. A counter that jumps, because frames were lost on the way, is accepted. An order it takes acts once:
- **close** on an open breaker goes to the synchronism check. Onto a live bus, the set's slip and phase angle must be inside the window. Onto a dead bus, the set must be near its rated frequency, with no other breaker already closing. A refused close is latched as the breaker's event `1` until the breaker's next order. An accepted close closes after the breaker's closing time;
- **open** on a closing or closed breaker opens it at once;
- **shed** and **restore** switch the non-essential load off and on;
- **start** and **stop** go to the set's local panel (since v0.7 step 4). A start order holds the set's start signal, as an operator holding the start button would, until its engine reaches its running speed or its ECU's cranking limit (`max_crank_s`) passes; it also undoes an earlier stop. A stop order takes the set's key off until the next start order. The panel acts on top of the scenario's own `engineN.key_on` and `engineN.start`: a key the scenario turned off stays off;
- an order that changes nothing (close on a closed breaker, open on an open one, no order) is ignored, and leaves the breaker's last event as it is. To try a refused close again, send close again.

Orders for a generator the machine does not have are ignored. The switchboard's own controls, the scenario signals `elec.genN.close` and `elec.shed`, still work beside the PMS's orders, as a hand on the switchboard would.

### OC_EP_STATUS, the switchboard's status (open-crank, PGN 65345 / `0xFF41`, `0x0CFF4150`), every 100 ms

| Byte | Content | Scaling |
|---|---|---|
| 0-1 | Bus frequency; 0 in a blackout | 0.01 Hz/bit |
| 2 | Breaker states: generator 1 in bits 0-1 … generator 4 in bits 6-7 | `00` open, `01` closed, `10` closing, `11` no such generator |
| 3, bits 0-1 | Blackout: no breaker closed | flag |
| 3, bits 2-3 | Non-essential load shed | flag |
| 3, bits 4-5 | Overload: the load above the closed sets' rated kW | flag |
| 4-5 | Load drawn from the bus | signed power, as above |
| 6, bits 0-3 / 4-7, 7, bits 0-3 / 4-7 | Each breaker's last event, generators 1 to 4 | `0` none, `1` close refused, `2` opened by reverse power, `3` opened by a pole slip, `4` opened by the overload trip, `15` no such generator |

It goes out at every whole 100 ms of simulated time. The switchboard's protections, each reported as its breaker's event:
- **reverse power:** a set driven as a motor beyond its setting, for its delay, has its breaker opened;
- **overload trip** (since v0.7 step 3): a load above `overload_pct` of the closed sets' rated kW, for `overload_ms`, opens the most loaded set's breaker. The delay starts over for the sets left. Shedding load before this happens is the PMS's job. The overload flag is set as soon as the load passes the closed sets' rating;
- **pole slip:** a set more than 90° from the bus has its breaker opened at once. This is the limit of the linear model, not a relay.

The settings are in [parameters.md](parameters.md) (switchboard `msb`).

### OC_EP_GEN, one generator's measurements (open-crank, PGN 65346 / `0xFF42`, `0x0CFF4250`), every 100 ms per generator

| Byte | Content | Scaling |
|---|---|---|
| 0 | Generator, 1 to 4 | |
| 1-2 | Active power the set delivers | signed power, as above |
| 3-4 | Slip: the set's frequency minus the bus's; not available on a dead bus | 0.001 Hz/bit, offset −32 Hz; a larger slip saturates at −32 or +32.255 Hz |
| 5-6 | Phase angle: the set's minus the bus's, −180° to +180°; not available on a dead bus | 0.01 °/bit, offset −180° |
| 7, bits 0-1 | Close permitted: the switchboard would accept a close order now (synchronism check, or the dead-bus rule) | flag |

Generator N's frame goes out N steps of 10 ms after each status, so the switchboard sends at most one frame per step. At the synchronism check's slip window, 0.1 Hz, the phase angle moves 3.6° between two frames of one generator. That is well inside the 10° window.

### The reference PMS (`portable/pms_ctrl`, since v0.7 step 4)

What open-crank's own PMS does; a PMS under test may do it another way, and is judged by the criteria in `scenarios/power/` ([acceptance.md](acceptance.md)). Its states, its decisions and its faults are in `opencrank/pms_ctrl.h`; its settings, with their provenance, in [parameters.md](parameters.md#the-reference-pms-v07).
- **Every 10 ms** it sends two sets' TSC1 (sets 1 and 2 on one step, 3 and 4 on the next), so each set gets one every 20 ms, plus OC_EP_BREAKER when it has an order and its DM1 when due: at most four frames a step.
- **Blackout:** it sheds the non-essential load and starts two sets; the first one up to speed closes onto the dead bus and the other synchronises to it.
- **Synchronising:** a running set's speed request follows its slip (OC_EP_GEN) towards a slip that brings its phase angle to the middle of a window narrower than the switchboard's; it orders the close when OC_EP_GEN says it is permitted and both slip and angle are inside that window. A refused or late close is tried again, three times.
- **Frequency and load sharing:** one trim common to the online sets brings the bus back to 60 Hz, and each set's own share brings its power to the mean.
- **Sets online:** a standby set starts when the load stays above 85 % of the online sets' rating for 5 s, or when fewer than two are online or coming; one is unloaded, opened and stopped when the load stays below 70 % of the rating without it for 20 s.
- **Shedding:** on a set lost, a blackout, or the overload flag for 2 s; restored when the online rating covers the load before the shed. It restores only a shed it ordered.
- **Its DM1** (from `0x27`, every 1000 ms, amber lamp, FMI 31) carries the lowest-numbered alarm active as SPN 520240 + alarm: 1 the switchboard's status lost (it then holds every set's request and sends no order until the status is back), 2 a running set not under its TSC1 (EEC1's controlling address), 3 a connected set's EEC1 lost, 4 a set failed. With no alarm it sends no DTC.

**Faults:** `fault.switchboard_tx_lost` stops the switchboard's frames at the source. `fault.link.switchboard.*` act on its own link, the six link faults as on every link. The PMS's orders travel on the controller's link (`fault.link.mc.*`, `fault.mc_tx_lost`).

**Bus load** (at 250 kbit/s, counting 128 to 152 bits per 29-bit 8-byte frame). With TSC1 to each set every 20 ms, as the v0.7 design sets it, the frames per second are:

| Frames | Per second | Bus load |
|---|---|---|
| Four EEC1 every 10 ms, two TSC1 every 10 ms, the status every 100 ms (the design's count) | 610 | 31.2–37.1 % |
| The same, plus each generator's OC_EP_GEN every 100 ms | 650 | 33.3–39.5 % |
| The same, plus the four engines' ET1, EFL/P1 and DM1 | 666 | 34.1–40.5 % |

This leaves out the PMS's own DM1 and OC_EP_BREAKER, which goes out only on an order. The reference PMS sends exactly the design's TSC1 count.

**Measured on the board** (v0.7 step 5, 2026-12-05, [measurements](measurements/2026-12-05-power-board/README.md)): with the reference PMS on the NUCLEO-G431KB and every frame of each scenario counted bit by bit, stuff bits included ([`tools/board/busload.py`](../tools/board/busload.py)), `blackout_recovery` puts 666.5 frames/s on the bus, **36.9 % of 250 kbit/s** (37.7 % with the 3-bit intermission). The largest one-second load of any scenario is 37.3 % (38.1 %), in `load_step_sharing`. That is inside the count's 34.1–40.5 %. The mean frame is 138.6 bits, where the count's range is 128–152. A scenario in which a set stops sends fewer frames (`set_lost`, 33.7 % mean).

## The crane's interface (v0.9)

**Not part of J1939.** The machine `crane` is a mobile crane with two engines on one segment: the superstructure's engine A (`0x00`) turns one load-sensing pump for the crane's four movements, and the chassis' engine B (`0x01`) idles on its own governor (both claim their addresses, as on `mixed`). Its device under test is the machine controller, as on `single`: it commands engine A with TSC1 and the pump with OC_PUMP_CMD, and the crane's spools with open-crank's own OC_CRANE_VALVES. The bench sends the operator's levers and the crane's sensors in two more messages of open-crank's own. The levers follow the LTM 1130-5.1's two 4-way master switches (operating instructions BAL 20502-04-02, 4.01). No public source read here gives a crane's lever or spool messages, so the three are open-crank's design. They use J1939's 29-bit framing in the Proprietary B range, broadcast, as `OC_ME_*` and `OC_EP_*` do, and **only the machine `crane` sends them**: every other machine's frames are unchanged. The controller's half of the codec is `portable/j1939` (`opencrank/oc_crane_msgs.h`), the bench's half `sim/runtime/src/crane_bus.c`.

| Node | Address | Sends |
|---|---|---|
| Machine controller (device under test) | `0x27` | TSC1 to engine A, OC_PUMP_CMD, OC_CRANE_VALVES, DM1, Request and Address Claimed |
| Engine A, superstructure (simulated, or the board at Level 2) | `0x00` | EEC1, ET1, EFL/P1, DM1, Address Claimed |
| Engine B, chassis (simulated) | `0x01` | EEC1, ET1, EFL/P1, DM1, Address Claimed |
| Bench (operator panel, the crane's sensors) | `0xFC` | OC_OPERATOR, OC_CRANE_LEVERS, OC_CRANE_SENSORS; with `--cab` (v1.2) only OC_CRANE_SENSORS |
| A cab (free operation, v1.2) | given with `--cab` | OC_OPERATOR, OC_CRANE_LEVERS |

The reference controller takes OC_OPERATOR and OC_CRANE_LEVERS from any source address, so a cab of your own drives it unchanged; the frames are the same whoever sends them, and the identifiers below carry the bench's address only as the nominal one. On `crane` the hoist is read from OC_CRANE_LEVERS. OC_OPERATOR keeps the hand throttle and the fault-reset button; its hoist lever is ignored there. The axes are in the same order in all three messages: **hoist, luff, telescope, slew**. Their signs: positive raises the hook (master switch 1 pulled back), raises the boom (master switch 1 to the left), extends the boom (master switch 2 forward), and slews anticlockwise seen from above. A field of 12 bits is packed least significant bit first, across bytes; a raw value above `0xFAF` reads as not available, as all ones do.

### OC_CRANE_LEVERS, the operator's levers (open-crank, PGN 65360 / `0xFF50`, `0x18FF50FC`, from the bench), every 20 ms

| Byte | Content | Scaling |
|---|---|---|
| 0-1 | Hoist lever (master switch 1, Y) | 0.01 %/bit, offset −320 %: `0x7D00` is 0 %, −100 % to 100 % |
| 2-3 | Luffing lever (master switch 1, X) | as above |
| 4-5 | Telescoping lever (master switch 2, Y) | as above |
| 6-7 | Slewing lever (master switch 2, X) | as above |

The scenario sets them with `crane.hoist`, `crane.luff`, `crane.tele` and `crane.slew`. A lever's frame older than the controller's `operator_timeout_ms` (200 ms) counts as all levers at 0.

### OC_CRANE_VALVES, the controller's spool commands (open-crank, PGN 65361 / `0xFF51`, `0x0CFF5127`), every 10 ms

| Bits | Content | Scaling |
|---|---|---|
| 0-11 | Hoist spool | 0.05 %/bit, offset −100 %: raw 2000 is 0 %, 4000 is 100 % |
| 12-23 | Luffing spool | as above |
| 24-35 | Telescoping spool | as above |
| 36-47 | Slewing spool | as above |
| 48-55 (byte 6) | The load moment limiter's utilisation | 0.5 %/bit, 0 to 125 % |
| 56-57 | The load moment limiter's state | `00` normal, `01` warning (90 % or more), `10` stop (100 % or more), `11` not available |

The controller sends it with each TSC1, from the same address. The crane takes each spool as the fraction of that movement's full-speed flow it asks for; a spool command older than `pump_cmd_timeout_ms` (200 ms) counts as 0, as a de-energised proportional valve would. The pump itself gives no more than its command in OC_PUMP_CMD, and no more than the spools ask for at the engine's speed (load sensing). When the flow it gives is less than the flow the spools ask for, every movement slows by the same factor. The crane's numbers are in [parameters.md](parameters.md) (crane `boom60`, pump `ls180`).

### OC_CRANE_SENSORS, the crane's sensors (open-crank, PGN 65362 / `0xFF52`, `0x18FF52FC`, from the bench), every 20 ms

| Bits | Content | Scaling |
|---|---|---|
| 0-15 | Slewing angle, 0 to 360° | 0.01 °/bit |
| 16-27 | Luffing angle | 0.025 °/bit, offset −5° |
| 28-39 | Boom length | 0.02 m/bit |
| 40-51 | Rope paid out | 0.1 m/bit |
| 52-63 | The luffing cylinder's holding pressure | 0.1 bar/bit, 0 to 401.5 bar |

From these a load moment limiter computes the load on the hook and the radius itself, as LICCON does (BAL 4.02 §1.1): the cylinder's pressure gives the moment about the boom's pivot, and the boom's own moment, from its angle and length, comes off it. The rope is for a view of the hook; the limiter does not need it.

## How the simulated engine behaves

- **Starting** is the operator's job (scenario signals `key_on`, `start`); the engine ECU cranks, fuels above 100 rpm and hands over to its governor above 500 rpm.
- **Speed control.** A TSC1 in speed-control mode with a valid requested speed moves the governor setpoint, clamped to 750–2100 rpm. The engine then reports your address in EEC1 byte 5.
- **Other override modes** (torque control, limits) are treated as "override disabled" in v0.1: the engine returns to its fallback speed (low idle on every engine so far).
- **Stale requests.** If no TSC1 arrives for 200 ms the engine drops the request and returns to its fallback speed on its own governor (`fallback_rpm`): low idle on every engine but the generator set `aux4s`, whose fallback is its rated speed, 1800 rpm (since v0.7), so that a set on a live bus holds it.
- **Integrity (since v0.3.1).** The engine refuses a TSC1 whose checksum (SPN 4207) is wrong, or whose counter (SPN 4206) is the same as that of the last TSC1 it accepted. A refused TSC1 counts as a lost one. A counter that jumps (frames lost on the way) is accepted. A device under test written before v0.3.1 sends byte 7 as `0xFF`: its counter never moves, so the engine refuses every TSC1 after the first. It never gets speed control and fails criterion G3.
- **Overspeed.** Above 2400 rpm the engine cuts fuel and stays tripped until the shaft has stopped. It does not restart by itself.
- **Pump.** A displacement command older than 200 ms counts as zero.

## What a controller is expected to do

The reference controller does the following, and the closed-loop tests check it. Your controller may do more, and it does not have to do it this way.

- Wait for the engine: a valid EEC1 with speed above 600 rpm for 500 ms.
- Ask for the operator's target speed with a slew limit, through TSC1 every 10 ms.
- Check that it is actually in control: EEC1 byte 5 must show its address within 500 ms.
- On loss of EEC1 (200 ms), overspeed (2300 rpm), stall (below 400 rpm) or a rejected override: release the override (TSC1 mode `00`), command zero displacement, and stay in FAULT until the operator presses fault reset.
- Report its own state as DM1 once a second: in FAULT, the red stop lamp and which fault.
- Keep the engine from stalling under the hoist (v0.8, SR-36 and SR-37). While the lever asks for flow it asks for at least 1000 rpm, and the pump command rises at most 50 %/s. When its request exceeds EEC1's speed by more than 120 rpm with the pump commanded, it lowers the pump's limit (to 20 % at 300 %/s; it recovers at 20 %/s once the deficit is below 40 rpm). The limit is also capped by the engine's full-load curve over the pump's torque at relief. The pump command never exceeds the lever. The limit shows on the bus only as OC_PUMP_CMD below the lever in OC_OPERATOR: there is no DTC for it.
- On a two-engine machine (v0.5): claim `0x27`, find its engine by NAME, and command no engine while it has none (see "Address claiming").
- On the machine `crane` (v0.9, `--crane`): read OC_CRANE_LEVERS (each lever older than 200 ms counts as 0, and within 1 % of 0 as 0) and OC_CRANE_SENSORS, and send OC_CRANE_VALVES after OC_PUMP_CMD every 10 ms. Its load moment limiter warns from 90 % and, from 100 % or with its sensors lost, cuts hoisting up, luffing down and telescoping out (SR-38, SR-39). While the levers ask for flow it asks for the speed at which the pump gives it, 5 % more for the governor's error under load, from 1000 to 1900 rpm. The flow it commands is the lowest of the flow asked for, the pump's at EEC1's speed under the anti-stall limit, and the ramp; every spool gets its lever times the same share, and OC_PUMP_CMD is that flow over the pump's at EEC1's speed (SR-40, SR-41).

This section describes the reference controller. What any controller must do to pass the acceptance suite, judged only by the frames it sends, is in [acceptance.md](acceptance.md).

## Trying your controller

```sh
./build/open-crank-sil vcan0 scenarios/hoist_step.csv   # the simulated machine
your-controller vcan0                                   # your device under test
candump vcan0
```

To exercise faults, run the other files in `scenarios/` (signals starting with `fault.`), or write your own; see [ARCHITECTURE.md](../ARCHITECTURE.md#46-runtime-simruntime).

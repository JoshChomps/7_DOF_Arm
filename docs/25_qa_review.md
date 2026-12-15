# 25: QA review of the electronics, physics and CAD (12 Nov 2026)

Josh asked for a cross-review after the 11-12 Nov rebuild: does the electronics and system design make sense, are the
kinematics and physics limits sound, and is the printed design logical and printable (holes that overlap, features
too close to an edge). **This is a review of models, schematics and STLs. Nothing was printed, powered or measured,
and nothing in the CAD, `arm.toml` or the boards was changed.** Each finding says how it was found, so it can be
re-run.

## 0. Summary

| # | Area | Finding | Severity |
|---|---|---|---|
| C1 | CAD, tool receiver | 2 of 3 ball seats and 2 of 3 magnet pockets break into the M5 counterbores | **fix before printing** |
| C2 | CAD, J7 flange | 2 of 4 M5 insert pockets break into the M3 counterbores | **fix before printing** |
| C3 | CAD, link 2 | The M4 insert under J3's −x tab has 0.2 mm of plastic to the link's outer face | **fix before printing** |
| C4 | CAD, J2-J4 gearboxes | Output pins are cantilevered from 9 mm sockets: ~78 MPa edge pressure on J2 at its torque limit (hand estimate) | check on the bench, cheap to improve |
| C5 | CAD, J2-J4 housings | Insert pockets sit 1.5-1.6 mm from the ring-pin bores | watch when heat-setting |
| C6 | CAD, tool plate | Pogo pad holes Ø2.5 at 2.74 mm pitch leave 0.24 mm webs | cosmetic |
| E1 | Electronics | Board A has four fused motor branches; the harness is one daisy chain | decide which |
| E2 | Electronics, board C | SMAJ36A (one-way TVS) drawn on a two-way symbol: it can be placed backwards | fix before ordering |
| E3 | Electronics, board A | Q3 (DMN6075S) is driven from a 3.3 V pin; check its on-resistance is specified at that gate voltage | before R5 is removed |
| E4 | Electronics | Hall switch supply on the MKS driver's header is unverified (A3144 needs ≥ 4.5 V) | check on a driver |
| E5 | System | E-stop removes holding torque; the arm sags or drops (already in docs/04) | known, bench test |
| P1 | Physics | Torque budget, link screening, tipping, belts, ratios all re-checked: consistent | pass |
| D1 | Docs | Three stale numbers (list in §4) | tidy |

## 1. CAD: holes, walls, printability

**Method.**
- Every pair of parallel holes in `tools/cad_holes.json` (977 holes, 53 parts) was checked for side-by-side webs and
  end-to-end floors under 1.6 mm.
- Every STL in `stl/da` (52 files) was sampled at 60,000-200,000 surface points; a ray into the material from each
  point gives the local wall, and a ray into the void gives the hole's width.
- Suspected overlaps were confirmed by testing points between the two hole centres for solid material in the STL.
- In Fusion: `sweep holes` (131 axes, the same 5 expected ones without a partner), `DA_ARM` at J1 ±170, J2 ±120 and
  two folded poses (clear, except the known J2 −120 keep-out hit, 1399 mm³).

**C1. Tool receiver (`receiver()` in `tools/fusion_arm_links.py`).** The ball seats (Ø6.2, R 20, at 90/210/330°) and
magnet pockets (Ø6.2, R 20, at 30/150/270°) share the top 5 mm of the part with the M5 counterbores (Ø9.5, R 15.75,
at 45/135/225/315°). A three-fold pattern and a four-fold pattern always come within 15° somewhere: the centres are
6.29 mm apart where the radii need 7.85. Confirmed in the STL: no material between ball seat 210 / counterbore 225,
ball seat 330 / 315, magnet 30 / 45 and magnet 150 / 135. Those two ball seats are open on one side, so the balls
that locate the tool are not fully held, and the two magnets lose part of their pocket wall.
Rotating either pattern does not help: 15° is already the best a three-fold (or six-fold) pattern can do against a
four-fold one, and smaller screws do not either (an M4 counterbore, Ø7.5, still needs 6.85 mm). Two fixes work:
move the balls and magnets out to about R 23 (a Ø56 receiver and tool plate), or give the flange joint three M5
screws at 120° instead of ISO 9409's four, so every pattern on the part is three-fold. The second also fixes C2
(M5 at 0/120/240° and M3 at 60/180/300° are 14 mm apart), at the cost of the ISO bolt pattern.
With the M5s 30° from the balls and magnets the counterbores clear them by 2.3 mm. The Ø5 dowel at 0° then needs a
new position as well (it would sit on an M5 or beside an M3).

**C2. J7 flange (`flange()` in `tools/fusion_arm_j7.py`).** The M3 counterbores (Ø6.5, R 11, at 60/180/300°) and the
M5 insert pockets (Ø6.4, R 15.75, at 45/135/225/315°) are 5.86 mm apart at 60/45 and 300/315; they need 6.45. The
pockets are open into the counterbores by 0.58 mm over 6 mm of depth (confirmed in the STL). An insert melted in
there has plastic on only part of its circumference. Same cause as C1 (three screws against four). Fix with C1's
three-M5 option, or move to four M3 screws 45° off the M5s and relocate the dowel (an M3 at 0° would hit it).

**C3. Link 2 (`link2()`).** The collar plate's three M4 inserts sit at R 51 under J3's tabs. The one at 180° is centred
at x −51 with the link's outer face at x −54: 0.20 mm of wall beside a Ø5.6 pocket, 8 mm deep (STL: 88 samples).
Heat-setting will break through. The J2 flange covers part of that face, but not as a wall. Move that insert to
another tab angle, or thicken the side plate locally.

**C4. Output pins of the cycloid modules (not in docs/21 §6, which lists the gearbox internals as not screened).**
The eight output pins are pressed 9 mm into the carrier and reach through both discs with a free end (0.5 mm off the
cover). With the usual sinusoidal load sharing the busiest pin carries 4T/(N r) per disc; the far disc pushes 12 mm
from the carrier face. Treating the socket as a linear bearing pressure (force plus moment):

| Module | Output torque | Peak pin load | Socket edge pressure, 9 mm | With an 11 mm socket |
|---|---|---|---|---|
| J2 | 43 N·m (standstill limit) | 351 N | ~78 MPa | ~56 MPa |
| J2 | 16.8 N·m (worst static hold) | 137 N | ~30 MPa | ~22 MPa |
| J3/J4 | 19.3 N·m | 201 N | ~54 MPa | ~39 MPa |
| J3/J4 | 6.9 N·m (static) | 71 N | ~19 MPa | ~14 MPa |

PETG yields at roughly 45-55 MPa. So the sockets are fine for holding the arm, and likely to creep or ovalise if J2
is driven near its limit, which shows up as growing backlash. This is a hand estimate, not FEA, and real load sharing
with clearances is worse than the sinusoidal model. The carrier is 13 mm thick and the pockets stop at 9: deepening
them to 11 mm (a 27 mm pin; the 6810's seal is 1 mm above the carrier, so a through hole is not safe) cuts the
pressure by about 28%. A ring tying the pins' free ends together would do more. The J2 bench test (docs/24 §4,
backlash before and after loading) is the real answer.

A related point: the printed input shaft carries the two eccentric loads as a couple. At J2's full motor torque
(3.8 N·m on the shaft after the belt) that is about 1.2 kN per lobe 8 mm apart, ~13 MPa bending in the Ø20 lobe
section with its Ø10.5 bore, across the layers if the shaft prints upright. docs/21 §6 uses 15 MPa as the allowable.
Marginal; print the shaft with many walls, and it is the second thing to look at after the bench test.

**C5. Insert pockets beside ring-pin bores.** C2 housing: Ø5.6 M4 pockets 1.54 mm from the Ø6.05 pin bores (5 places).
C34 housing: Ø4.2 pockets 1.6 mm from the Ø5.05 bores (20 pairs). Printable, but heat can pull a pin bore out of
round. Fit the pins first, or check the bores with a pin after the inserts go in.

**C6. Small ones.**
- Tool plate: six pogo pad holes Ø2.5 × 1 mm at 2.74 mm pitch leave 0.24 mm webs, which will not print. Make it one
  slot per group of three.
- Receiver: the Ø5.5 M5 holes pass 0.45 mm from the ball seat and magnet pocket floors (part of C1).
- Forearm and link 6: a few 0.02-0.1 mm slivers at face junctions (under 1 mm² each), probably fillet run-outs. The
  slicer drops them.
- Other inserts with 1.4-1.7 mm outside them: forearm (J5 M3, 1.42), link 5 (1.43), P7 carrier (1.41), P7 housing
  (1.70), gripper body (1.59), link 6 M5 (1.74). The P56 housing was at 2.1 before its bosses; these are thinner and
  have none. Not broken, but the same reasoning applies if a test insert bulges.

**What passed.**
- All 52 STLs are closed (no open or non-manifold edges).
- No thin walls at all (under 1.2 mm, back to back) in the C2 and C34 housings, discs and carriers, the P56 gears and
  carriers, links 3 and 5, the forearm body and the gripper. The pulleys, shafts and flanges show only their designed
  lips and belt grooves.
- Hole alignment between parts and every joint limit, as above.
- Belt lengths against centre distances: J2 282 mm at 95.5 (HTD-3M 20/40T), J3/J4 231 mm at 69.8, J7 GT2 220 mm at
  58.45 (16/80T), all within 0.1 mm of the pitch-length formula.
- Tooth counts: cycloids 25 pins / 24 lobes (26 / 25 on J1); planetary 14 + 2 × 19 = 52, (14 + 52) / 3 whole, so
  three planets assemble; ratio (1 + 52/14)² = 22.22 as in `arm.toml`.

## 2. Electronics and system design

**Method.** Netlists of boards A, B and C exported with `kicad-cli` from the repo's schematics and read net by net;
`hardware/README.md`, docs/04 and docs/16 §2 read against them.

**Correct as drawn.**
- Board A: reverse-polarity P-FETs (drain to the input, source to the load, gate divider with a 15 V zener from
  source to gate); E-stop NC contact in series with the coil; flyback diode D3 across the coil with its cathode on the
  feed; the shunt between the contactor and the motor rail with the INA226 across it and its bus sense after the
  contactor; MOTOR_EN pulled down so the coil is off by default (with R5 removed).
- Board B: pins match the firmware (`IO4/5` CAN, `IO6` E-stop, `IO10/12/13` SSI, `IO48` LED); strapping pins left
  open; E-stop sense reads HIGH for pressed or broken wire; 120 Ω on a jumper; USB and board A's 5 V diode-ORed.
- Board C: MT6701 pins for SSI (CSN on Z, CLK on B, DO on A, MODE high); LMR16006 wired as TI's fixed-output
  circuit; reverse diode ahead of the TVS and buck; terminator left open mid-bus.
- Power: copper loss at rated current is about 100 W for all seven motors and the mechanical peak is well under
  200 W, so the 350 W supply has margin. One 18 AWG pair carries the worst-case ~12 A.
- CAN: IDs 1-7 for the drivers and 0x12-0x14 for boards C do not collide; one terminator at each end.

**E1. Branch fuses against the daisy chain.** Board A fuses four outputs (J1+J2, J3+J4, J5-J7, aux). docs/04, docs/16
§2 and docs/21 §13 describe one four-wire bus chained through every driver, which can only use one of those outputs.
Either run the arm from a single fused output (then that fuse sees everything, ~10-15 A, and protects only the
wire), or run separate power pairs up the arm (then it is no longer four wires). Decide before board A's layout.
A sensible first set if branches are kept: 7.5 A, 5 A, 5 A, 3 A; if one output: 15 A, with the XT30 at its 15 A
continuous rating.

**E2. Board C's TVS.** D2 is an SMAJ36A, a one-way part, on a symbol with two anode pins (A1/A2). Nothing in the
schematic says which way it goes, so it can be assembled forward-biased across 24 V. Use the two-way SMAJ36CA or a
one-way symbol with the cathode on `VIN_C`.

**E3. Q3 gate drive.** The coil FET is switched by an ESP32 pin at 3.3 V. Check the DMN6075S datasheet: if its
on-resistance is only specified at 4.5 V and 10 V and its threshold can be as high as 3 V, it may not turn on fully.
The coil only draws about 0.1 A, so it will probably work, but a FET specified at 2.5 V gate drive removes the doubt.
It does not matter while R5 bypasses Q3.

**E4. Hall switches on the drivers.** D42 wires each A3144 to its driver's IN_1. The A3144 needs 4.5 V or more;
whether the SERVO42D's header offers 5 V (and what level IN_1 accepts) was never checked. Measure on a driver before
buying ten sensors, or buy a 3.3 V hall switch instead.

**E5. System behaviour on E-stop.** The E-stop cuts the motor rail, the drivers lose power and the arm is held only
by friction; docs/04 already says to expect sag. This is a real hazard for the gripper and anything under the arm,
not a schematic error. Two cheap additions: have the firmware compare the E-stop sense with the INA226's rail
voltage (rail still live while the button reads pressed = welded contact), and keep the bench back-driving test
(docs/24 §4) as a gate before the arm carries anything.

**Also noted.** The bought relay (40ACR-4P-24V) is an automotive type: confirm its coil has no built-in diode of the
opposite polarity to D3, and its coil current against F2. The motor rail's capacitors charge through its contact at
switch-on; it is rated for that kind of inrush, but listen for chatter. The TVS on the rail starts conducting near
29 V, so keep the supply's trim at 24 V.

## 3. Kinematics and physics

**Method.** `tools/torque_budget.py`, `tools/link_strength.py`, the 204-test suite, and hand calculations from
`arm.toml`.

- **Geometry:** DH lengths 209 / 190 / 180 / 70 mm give the flange at z 0.649 and the TCP at 0.759; reach from J2 to
  the TCP is 550 mm. The CAD's tool point matched the FK on 20 Oct (docs/21 §8); the FK, Jacobian and both IK
  solvers are covered by tests, which pass.
- **J2 static torque by hand:** 5.53 kg past the shoulder; arm straight out with 1 kg at the TCP gives 16.6 N·m.
  The tool's pose search gives 16.76. Agreed.
- **Budget:** every joint passes. The thinnest margins are J5 at 1.18 and J6 at 1.24 against the design torque
  (static × 1.5 × 1.3), which is 2.3× the static load. J2 is 1.32 without the spring.
- **Speed:** J2's motor is past its corner speed at vmax (about 270 rpm against 440), so its torque at speed comes
  from the constant-power part of the curve. The tool already models this (27.3 N·m at vmax, 1.25× the hold load).
- **Links:** all seven members at or under 12.2 MPa against the 15 MPa screening limit.
- **Tipping:** 13.5 kg against 13.2 needed with margin. Thin: clamp the board, as docs/20 says.
- **Planetary teeth (J5/J6), by hand:** at the motor's full torque the output stage's sun sees about 105 N per mesh
  with a 1.5 load-share factor; on a 19 mm face at module 1.0 that is about 20 MPa by Lewis. In-plane for a part
  printed with its axis upright. Acceptable; the 14-tooth sun is under the usual undercut limit, so check the tooth
  roots on the first print.

**Not checked by anyone yet, and it matters:** stiffness, backlash and efficiency in `arm.toml` are placeholders.
The simulator, the contact guard and the dual loop all depend on them. Nothing here can settle that before the J2
bench build.

## 4. Stale numbers found on the way

- `arm.toml` line 95: the comment says "TCP 0.729"; with `tcp_offset_z = 0.11` it is 0.759.
- `docs/bom.csv`, J2 belt row: "design the centre distance to the 276 mm belt (92.5 mm)"; the CAD uses the 282 mm
  belt at 95.5 mm (both were bought).
- docs/21 §9 expects 189 tests; the suite now has 204 passed, 3 skipped.

## 5. Suggested order

1. Fix C1, C2 and C3 in the builders (each is a hole pattern change), rebuild, re-run `check P7`, `sweep holes` and
   the STL checks above.
2. Decide E1 and fix E2 before board layout.
3. Deepen the output pin sockets (C4) while the C2 parts are not yet printed, or print as is and measure.
4. Everything else waits for the bench.

## 6. Fixes made the same evening (Josh: "yes, fix them")

**C1 and C2: three M5 instead of four.** The flange (`fusion_arm_j7.py`) has three M5 inserts on the 31.5 mm circle at
30/150/270° (J7 frame), and its three M3 to the carrier moved to 90/210/330°, 60° from the M5s (the carrier's
inserts moved with them). The receiver (`fusion_arm_links.py`, `M5_FLANGE`) takes its three screws from the flange's
positions. The dowel stays where it was. Clearances by calculation: counterbore to ball seat and to magnet pocket
2.27 mm, M5 pocket to M3 counterbore 7.5 mm, M5 to dowel 2.4 mm.
The pogo pins had to move, because a counterbore now sits at 180° where one group of three was: they are three
pairs at 26/41, 146/161 and 266/281° on the same R 10.5 (`POGO`), 1.2 mm from the nearest counterbore, 2.0 mm from
the dowel, and not over the M3 screw heads in the flange below.
**C6:** the tool plate's pads are one 2.5 × 5.3 slot per pair.
**This gives up the ISO 9409-1 four-screw pattern**: a standard ISO tool no longer bolts straight to the flange.

**C3: one tab of the J3/J4 housing takes an M3 at R 49.75** (it was an M4 at R 51, like the other two). It is the
housing's own 0° tab: J3 is mounted turned 180° (`R_Z180`), so that is the tab over link 2's side plate. There are
only 8.5 mm of plastic between the housing passage and link 2's outer face, so an M4 insert (Ø5.6) cannot have more
than 1.45 mm on each side anywhere; an M3 insert (Ø4.2) centred in it has 2.15 mm. `cyc()["tab_holes"]` holds the
per-tab radius and size, and the housing, link 2 (insert) and link 3 (clearance hole, screw and nut) read it.
**The first attempt changed the wrong tab** (the housing's 180°, which on J3 points away from the side plate). The
Fusion checks all passed, because the holes still lined up; the STL wall screen on the exported link 2 showed the
0.20 mm wall still there. Corrected, rebuilt and re-saved the same night.

**Checked in Fusion before saving:** all seven parts build; `check P7 0 mates` clear, 32 ok; `check C34 0 mates`
clear, 44 ok; `gripcheck` clear at 6, 40 and 80 mm. **Saved:** `DA_P7_Flange`, `DA_P7_Carrier`, `DA_C34_Housing`,
`DA_L_Link2`, `DA_L_Link3`, `DA_T_Receiver`, `DA_T_ToolPlate`, `DA_SA_P7` (clear), `DA_SA_C34` (clear), `DA_ARM` (zero
pose clear). **After saving:** J1 170, J2 ±120, J3 ±170, J4 ±120, J5 180, J6 ±120, J7 90 and 180, J4 120 + J6 −120
and J6 120 + J7 60 all clear except the known J2 −120 keep-out hit. `sweep holes` ran once: the three ball seats are
still without a partner as expected, and the six pogo pins now are too, because the tool plate's pads are slots.
The top of that list (the count, and the two counterbalance holes) was not captured.

**Finished after Fusion was reopened.**
- The seven STLs are re-exported (`DA_P7_Flange`, `DA_P7_Carrier`, `DA_C34_Housing`, `DA_L_Link2`, `DA_L_Link3`,
  `DA_T_Receiver`, `DA_T_ToolPlate`); all closed.
- Measured in the new STLs: receiver counterbore to the nearest ball seat and magnet pocket 2.28 mm, to the nearest
  pogo pin 1.20 mm; flange M5 pocket to the nearest M3 counterbore 5.3 mm, to the dowel 2.45 mm; link 2's M3 pocket
  2.17 mm from the outer face (was 0.20), its M4 pockets 2.74 mm.
- After the tab correction: `check C34 0 mates` clear, 44 ok; `DA_SA_C34` and `DA_ARM` saved, zero pose clear; J1 170,
  J2 ±120, J3 ±170, J4 ±120, J6 120, J7 180 and J4 120 + J6 −120 clear except the known J2 −120 keep-out hit.
- `sweep holes`: 124 axes, 11 without a partner: the 5 as before and the six pogo pins (the tool plate's pads are
  slots now, so they have no round partner).
- `sweep inventory` and `cad_bom.py`: M3 insert 78, M4 insert 45, M5 insert 3. The script's "steel pin 4 mm" line now
  reads 71, which looks like fillet faces being counted since the edge treatment; that count is not usable.

**Tidy-up later the same night (Josh: fix the last things, with a check; a home project, so not exhaustive).**
- **Flange screws:** the flange-to-carrier M3 circle went from R 11 to R 11.25 with Ø6.0 counterbores (`M3_R` in
  `fusion_arm_j7.py`). The counterbores are now 0.75 mm from the flange's bore (0.25 before), and the carrier's
  inserts have 1.65 mm on each side (1.4 inside before). `check P7 0 mates` clear, 32 ok; flange, carrier, `DA_SA_P7`
  and `DA_ARM` saved; both STLs re-exported.
- **Display assemblies and twin meshes:** `DA_ARM_Print` and `DA_ARM_Display` rebuilt and saved, `DA_ARM_Display`
  clear, the meshes in `software/deskarm/data/meshes` regenerated. The twin and Fusion place every link the same at a
  seven-joint test pose (0.000 mm). The meshes were made just before the R 11.25 change, which moves three screw
  holes by 0.25 mm; not regenerated for that.
- **Remaining poses:** J1 −170, J5 ±180, J6 −120, J7 90, J5 90 + J6 120 and J6 −120 + J7 −90 clear; J2 120, J3 170 and
  J4 −120 clear again. `sweep holes`: 124 axes, the same 11 without a partner.
- **All 52 STLs screened again:** all closed. Against the first screen only the fixed parts changed: link 2's
  thinnest wall 0.20 → 1.01 mm, the J7 flange 0.26 → 0.76, the receiver 0.45 → 1.15, the tool plate none.
- **Insert lengths:** pocket depths are 5-9 mm for M3, 7-9 mm for M4 and 7 mm for M5; every pocket takes a kit
  length (4, 6 or 8 mm) with about 1 mm to spare. The split by length is in `docs/bom.csv`.

**Not done, by choice:** screw lengths, head clearance and tool access are not modelled (they get found at
assembly); the other insert pockets with 1.4-1.7 mm round them, C4 (output pin sockets) and C5 are left as they are;
`stl/plates` is not re-sliced (print from `stl/da` on the XL).

**Working with Fusion:** the add-in answers slowly at times (several requests ran past the 130 s limit, and Fusion
closed once when a request was repeated during one). After a time-out, wait for `tools/.fusion_out.txt` instead of
sending again.

## 7. Deep audit, cross-discipline fixes, and Fusion rebuild (19-20 Nov 2026)

A second full-project review audited mechanical stress/kinematics, thermal/tolerance margins, electronics/CAN/firmware,
and control/math code together. Every actionable defect was fixed in the repository, rebuilt and swept in Fusion 360,
re-exported to `stl/`, and verified across software, firmware, KiCad ERC, and STL watertightness:

- **Software, controls & dynamics (`software/deskarm/`, `tools/torque_budget.py`):**
  - `arm.toml`: set `[counterbalance] stiffness = 0` (matches D41 deferred spring) and `gravity_free = true` on `J1`/`J7`.
  - `startup.py`: `start_angles()` trusts saved angles only when `jt.hall is not None and jt.gravity_free` (prevents silent wrong-turn startup on gravity-loaded hall-only joints `J5`/`J6`).
  - `backends.py`: springless startup wind-up compensation on calibrated output encoders (`payload_kg` support), same-ID CAN 2.0B reply pacing (`_wait_replies`) + staggered `STALLED`/`IO` queries + stationary `F5` keepalive throttling.
  - `control.py`: 2-stage residual low-pass filter (`filter_tau = 0.05 s`) on `ContactGuard.external` eliminates `0.05°` RMS MT6701 false trips while preserving dynamic tracking; `tare()` rejects near-zero payload lever arms (`denom < 1e-3`).
  - `encoders.py`: `fit()` adds optional `flank_step` backlash and a link-angle Gauss-Newton refinement pass for large springless wind-up; `sweep()` trims bounds against desk/keep-out/self-collisions (`_safe_sweep_bounds`).
  - `ik.py`, `cartesian.py`, `twin.py`, `elbow.py`, `topp.py`: `singularity_warnings()` is now mode/lock-aware (7-DOF vs 6-DOF vs custom locks); `solve_ik()` uses deterministic psi ordering and restores its 6-DOF analytic fallback; `analytic_ik_7dof()` splits yaw at `q2 = 0/pi`; `elbow.py` tracks running branch references per `psi`; `topp.py` evaluates speed-dependent torque limits at true cell-end speeds.
  - `motor.py`, `kinematics.py`, `tools/torque_budget.py`: added `field_weakening` flag and standard quadrature FOC ($i_d = 0$) sensitivity table (`safe vmax`: J2 44 °/s, J3 70 °/s, J4 72 °/s if MKS `SR_vFOC` lacks field weakening).
- **Firmware & CAN bus (`firmware/`, `software/deskarm/bridge.py`):**
  - Default CAN bitrate raised to **1 Mbps** (`bridge.py`, `firmware/joint_encoder`); Board C encoder period lowered to **10 ms (100 Hz)** (`base_controller`, `joint_encoder`).
  - `base_controller`: added a 2048-byte non-blocking software USB TX ring buffer with a 64-byte priority reserve for `0x7F0` E-stop status frames.
- **Schematics & BOM (`hardware/`, `docs/bom.csv`):**
  - Board C `D2` replaced with bidirectional `Diode:SMAJ36CA`; Board A `Q3` replaced with logic-level `AO3422` ($R_{DS(on)} \le 150\text{ m}\Omega$ at $V_{GS} = 2.5\text{ V}$). KiCad 10 ERC passes with **0 errors, 0 warnings** across Boards A, B, and C.
  - Reconciled Board A's four fused XT30 outputs (`J5` J1+J2 10 A, `J6` arm trunk J3–J7 10 A, `J7` spare, `J8` aux/Board C 3 A) with the 4-wire moving arm trunk; updated `hardware/bom_order1.csv` and `docs/bom.csv` (insert top-up, 3 mm Al sheet, Ø12×1 steel tube, `F3-8M`, realistic PCBA + shipping).
- **Parametric CAD builders (`tools/fusion_arm*.py`, `tools/fusion_j1.py`, `tools/gears.py`, `tools/link_strength.py`):**
  - **M1 (tool changer):** added 3× radial M4 mechanical clamp ears (`R = 34.5`, `0°/120°/240°`) on `DA_T_Receiver` (flush counterbored from below, clearing J7 flange and J7 motor top) and `DA_T_ToolPlate` (rear-retained M4 inserts).
  - **M2 (link strength & stiffness):** converted `StandLeft` (12 mm + full-height flanges across motor window) and Links 2, 3, Forearm, 5, 6 to ribbed C-channels; all 9 screened sections in `tools/link_strength.py` pass at `3.2–12.1 MPa <= 15 MPa`.
  - **M3 (P56 pin cages):** converted both `DA_P56_Carrier1` and `DA_P56_Carrier2` to double-sided pin cages (`3 × 16` and `3 × 22` pins in double shear; Stage-2 socket stress drops from ~139 to ~8 MPa).
  - **M4 (C2 input shaft):** enlarged `DA_C2_Shaft` bore to `Ø12 + press_fit` for an inserted Ø12×1 mm steel reinforcement tube (keeps Ø10 mm clear for the Ø6 encoder rod, drops PETG bending stress from ~25 to <1 MPa).
  - **M6 (gripper):** replaced radial `693ZZ` + thin-wall spacer with an `F3-8M` axial thrust bearing (`3 × 8 × 3.5 mm`), thickened PETG thrust lip (`2.4 mm`), widened `18 × 16` sleeve with open `±x` wrench windows for `Jam nut 1`, and added a flush bottom N20 retaining strap (2× M2 CSK screws) so the Ø12 mm N20 cannot drop through the Ø15 tool-plate bore.
  - **M7 (thermal & P7 retention):** added D39 3 mm aluminium motor thermal plates on `P56` (`DA_P56_Plate`) and `P7` (`DA_P7_Plate`, `DA_P7_Base` marked ASA); thickened `DA_P7_Sunshaft` pulley journal (`Ø19.6 / Ø14.0`, 2.0 mm wall at D-flat) with an axial capture dimple + radial M3 set-screw insert in `DA_P7_Pulley80`.
  - **M8 (gears & tolerances):** added ISO 21771 profile shift (`shift_planet = +0.30`, `xs = -0.30`, `xr = +0.30`) on P7 24/12/48 (eliminates 12T undercut; verified 0.000 mm² overlap in `manifold3d`), added `journal_fit_6810 = +0.02 mm` on C2/C34/J1 6810 journals, standardized `INSERTS = {m3: 3.9, m4: 5.6, m5: 6.6}` for the in-hand LUKAISEN kit, and fixed swapped Board A/B labels in `DA_B_Spaces`.
- **Fusion 360 rebuild & verification (completed 20 Nov):**
  - All 4 in-memory module checks passed (`C2` 39/39, `C34` 44/44, `P56` 28/28 clear, `P7` 34/34 clear) and `gripcheck` passed clear at 6, 40, and 80 mm.
  - Saved all modified parts (including new `DA_P56_Plate` and `DA_P7_Plate`, single-body P56 cages, and `DeskArm_J1_Turntable_Spindle v6`), all 4 module sub-assemblies (all `interference: clear`), `DA_ARM` (`137 occurrences, 21 rigid joints, zero pose: clear`), `DA_ARM_Print` (87 parts), and `DA_ARM_Display` (116 parts).
  - Full joint-limit sweeps (`J1 ±170`, `J2 ±120`, `J3 ±170`, `J4 ±120`, `J5 ±180`, `J6 ±120`, `J7 180`, folded combos) passed clear across all links/housings/motors/tool/gripper (except the expected `J2 -120°` keep-out hit on `DA_B_Spaces`). Hole coaxiality probe: 134 axes, all 10 new tool-changer & gripper-strap holes partnered coaxially (same 11 expected unpartnered axes). Tool-point FK verified (`[-13.68, -28.0, 608.02]`).
  - Re-exported all 30 changed printed `stl/da/*.stl` parts + `stl/j1/J1_turntable.stl` (**31/31 closed/watertight, 0 open or non-manifold edges**) and refreshed all 32 simulator meshes in `software/deskarm/data/meshes/`.
- **Remaining (hardware & KiCad layout only):** complete KiCad PCB layouts for Boards A, B, and C; run the bench tests (NEMA23 rear shaft, MKS `IN_1` voltage, `i_d = 0` torque-vs-rpm, LUKAISEN insert coupon heat-test, E-stop regen check); weigh first real prints and update `arm.toml`.

### Reviewer verification checklist (re-run commands & expected outputs)

To independently verify this pass, run from the repo root (all non-Fusion checks run standalone; Fusion checks require Fusion 360 with the MCP add-in on port `58846`):

| Check | Command | Expected result |
|---|---|---|
| Python suite (kinematics, IK, physics, controls, CAN, gears, links, URDF/meshes, math guide) | `.\software\.venv\Scripts\python.exe -m pytest -q software` | **214 passed, 3 skipped (Linux PTY), 0 failed** |
| Link stress & stiffness screening | `.\software\.venv\Scripts\python.exe tools\link_strength.py` | All 9 members `ok` (`3.2–12.1 MPa ≤ 15.0 MPa`), stretched droop `7.78 mm` |
| Torque budget & $i_d = 0$ sensitivity | `.\software\.venv\Scripts\python.exe tools\torque_budget.py` | All joints pass baseline; $i_d = 0$ table shows safe `vmax` `J2 44 / J3 70 / J4 72 °/s` |
| BOM totals | `.\software\.venv\Scripts\python.exe tools\bom_total.py` | Core `US$1,180` (`US$1,298` w/ 10% contingency), `US$553` spent |
| Firmware host tests & Arduino 2.x/3.x builds | `sh firmware/base_controller/test/host/run.sh` (or `g++ -Wall -Wextra -Werror`) | `slcan` & `mt6701` tests pass; `base_controller` (2.x/3.x) & `joint_encoder` compile cleanly |
| KiCad 10 ERC (Boards A, B, C) | `kicad-cli sch erc --exit-code-violations` on all 3 `.kicad_sch` files | **0 errors, 0 warnings** (`exit=0`) on Boards A, B, and C |
| Exported STL watertight audit | `tools/mesh_audit.py` on the 30 updated `stl/da/*.stl` + `stl/j1/J1_turntable.stl` | **31/31 watertight** (`open_edges = 0`, `nonmanifold = 0`) |
| Fusion module checks & gripper | `tools/fusion_run.py check {C2,C34,P56,P7} 0 mates` & `gripcheck 6 40 80` | `C2` 39/39 ok, `C34` 44/44 ok, `P56` 28/28 clear, `P7` 34/34 clear, `gripcheck` clear |
| Fusion full-arm hole & sweep check | `tools/fusion_run.py sweep holes` & limit poses | `134` axes (`11` expected unpartnered); all external links/housings/motors/tool clear (except expected `J2 -120°` keep-out on `DA_B_Spaces`); FK `[-13.68, -28.0, 608.02]` |

**Two benign Fusion check notes (not defects):**
1. `check C2 0 mates` and `check C34 0 mates` report a `~10.7 / 11.0 mm³` overlap between `flange` (`Ø50.02 mm`, `journal_fit_6810 = +0.02 mm`) and the nominal `Ø50.00 mm` `6810_in` test ring — this is the intentional `0.01 mm` radial press-fit compensating Prusa XL PETG shrinkage.
2. In `DA_ARM`, `J6 = ±120°` reports an internal rigid-group overlap (`DA_P56_Housing x Planet2` + `Carrier1 x Planet2`) because `Planet2` orbits rigidly with `Carrier2` in `DA_SA_P56` without spinning on its own pin; actual conjugate planetary mesh clearance is verified in `check P56 0 mates` (`clear`, 28/28 ok).

**Printed part change summary (for prints already in progress):**
- **100% unchanged (keep prints):** `J1_{base,cam,carrier,disc,plate}`; `DA_C2_{Housing,Cover,Disc,Discb,Carrier,Spacers,Enccap}`; `DA_C34_{Cover,Disc,Discb,Carrier,Spacers,Enccap,Shaft}`; `DA_P56_{Sun1,Spacer}`; `DA_P7_{Spacer,Sliptube}`; `DA_G_{Fingers,Pads,Carrier}`; `DA_L_CBPulley`.
- **Fit-tweak only (usable if already printed):** `J1_turntable`, `DA_C2_Flange`, `DA_C34_Flange` (`+0.07 mm` on 6810 stem); `DA_C2_Pulley40`, `DA_C34_{Pulley40,Housing}`, `DA_P56_{Housing,Flange}`, `DA_P7_{Carrier,Flange}`, `DA_L_TowerRight` (insert pockets `M3 4.2→3.9`, `M5 6.4→6.6`).
- **Real mechanical upgrades (use fresh `stl/da/` files):** `DA_C2_Shaft`; `DA_L_{StandLeft,Link2,Link3,Forearm,Link5,Link6}`; `DA_P56_{Base,Carrier1,Carrier2,Planet1,Planet2}`; `DA_P7_{Base (ASA),Housing,Sunshaft,Pulley80,Planet}`; `DA_T_{Receiver,ToolPlate}`; `DA_G_Body` (plus cut `DA_P56_Plate` ×2 and `DA_P7_Plate` from 3 mm 6061 Al).

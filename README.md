# 7-DOF Desk Arm

[![tests](https://github.com/JoshChomps/7_DOF_Arm/actions/workflows/tests.yml/badge.svg)](https://github.com/JoshChomps/7_DOF_Arm/actions/workflows/tests.yml)

A from-scratch, mostly 3D-printed, 7-axis (redundant) desktop robot arm with a **swappable end effector**
(3-finger gripper, octopus-style soft gripper, and later a human-like hand). It is built on a student budget:
everything that can be printed is printed, and only motors, bearings, fasteners and electronics are bought.

![Digital twin](docs/img/twin.png)

> **Status (December 2026):** the first third of the arm is printed, assembled and being tested on the bench.
> The whole arm is modelled in Fusion 360 by script, mated, swept through its joint ranges and hole-checked
> ([20](docs/20_cad_full_arm.md), [22](docs/22_print_readiness.md)), and a cross-discipline QA pass covered the CAD,
> schematics, BOM, firmware and controls ([25](docs/25_qa_review.md)). The **digital twin runs today** in simulation
> (below). Masses come from the CAD and the slicer; stiffness, backlash and efficiency stay **estimates** until the
> actuator bench measures them. Target: feature-complete in **March 2027**.

## At a glance

| | |
|---|---|
| Layout | **7-DOF SRS**, the human-arm layout of the KUKA iiwa and Franka: shoulder yaw-pitch-roll (J1-J3), elbow (J4), spherical wrist (J5-J7). With J3 locked it runs as a 6-DOF arm with closed-form IK |
| Size | ~440 mm reach, **1 kg payload at full reach**; 9.77 kg arm mass from the CAD (PAROL6 class) |
| Actuators | Closed-loop steppers (1× NEMA23, 6× NEMA17) on MKS SERVO42D/57D CAN drivers |
| Gearboxes | Printed **cycloidal** drives on J1-J4 (J2-J4: 2:1 belt + 24:1 cycloid = 48:1), **planetary** on the wrist |
| Wiring | 24 V + CAN bus: 4 wires through hollow joints, slip ring on J7 |
| Software | Own digital twin (Python, Viser, MuJoCo): IK, trajectories, collision guards, physics with real motor torque curves; the same UI drives the real arm over CAN |
| Electronics | Bought joint drivers; custom KiCad boards for power/E-stop, the base controller, encoders and tools; ESP32-S3 USB↔CAN firmware |
| Budget | Target ≤ USD 1,000 (tools separate); current core estimate **~USD 1,180** ([07](docs/07_bom_budget_sourcing.md), [bom.csv](docs/bom.csv)) |

## Run the digital twin (no hardware needed)

```
cd software && pip install -e ".[twin,sim,dev]" && python -m deskarm.twin                  # http://localhost:8080
python -m deskarm.twin --backend physics --payload-kg 0.5                                      # gravity + torque limits
python -m deskarm.twin --backend can-sim                                                       # real-arm code, simulated drivers
```

In the browser you can drag the tool, lock joints, constrain the tool (vertical, plane, translate-only), swivel the
elbow, and run straight-line moves and recorded programs with trapezoid, jerk-limited S-curve or **time-optimal
(TOPP-RA)** timing, with desk and self-collision guards. Two simulation back ends:

- **Kinematic**, for fast planning.
- **MuJoCo physics**, with each motor's torque limit falling with speed like a real stepper's, an itemised mass model
  (motor, driver and gearbox per joint), springy, backlashy printed gearboxes and the J2 counterbalance spring.

The same UI drives the real arm through `CanBackend` (MKS drivers over CAN); so far it has run only against simulated
drivers (`--backend can-sim`). Kinematics, closed-form and numerical IK, trajectories, masses, drives and a URDF are
all generated from one config file, `software/deskarm/data/arm.toml`. See [software/README.md](software/README.md).

## Design decisions

| Topic | Choice | Why | Doc |
|---|---|---|---|
| DOF | 7-DOF SRS, run as 6-DOF first | Any joint can be locked with the full pose still reachable; null-space control; full-arm mirroring. The extra joint reuses the elbow actuator | [01](docs/01_requirements.md) |
| Big joints J1-J4 | Printed cycloidal: J1 25:1; J2-J4 2:1 belt + 24:1 cycloid | High ratio, low backlash when printed, tolerates shock loads. The belt puts the motor beside the axis and leaves the centre free for the harness | [03](docs/03_actuators_gearboxes.md) |
| Wrist J5-J7 | Planetary: J5/J6 2-stage 22.2:1 on 40 mm NEMA17s; J7 a 20 mm pancake at 15:1 | J5 holds the tool sideways, so it needs J6's torque; the lighter wrist cuts the load on every joint behind it | [03](docs/03_actuators_gearboxes.md), [15](docs/15_mass_and_design_options.md) |
| First hardware | An actuator test bench: cycloidal vs planetary, same motor | Settles the gearbox choice with measurements from this printer instead of other people's numbers | [08](docs/08_roadmap.md), [24](docs/24_first_prints_and_j2_bench.md) |
| Custom circuits | Buy the joint drivers; design power/E-stop, base controller, encoder and tool boards | Real PCB work kept off the critical path; a custom FOC driver is a side project | [10](docs/10_drivers_and_custom_pcbs.md) |
| Controls track | FOC testbed → dual-loop → TOPP-RA → visual servoing → MPC / impedance | Each step is a self-contained controls milestone | [11](docs/11_controls_vision_track.md) |
| Tool changer | ISO 9409-style flange, kinematic coupling, pogo-pin CAN + 24 V, one MCU per tool | Every gripper uses the same connector and reports its own ID | [06](docs/06_end_effectors_tool_changer.md) |

## Docs

The [math guide](docs/14_math_guide.md) is the best single read: every module's math with figures, equations and
runnable examples. The [project history](docs/17_project_history.md) records what was done each day, what was learned
and which conclusions turned out wrong.

1. [Requirements and target specs](docs/01_requirements.md)
2. [Prior art and research](docs/02_prior_art_research.md): open-source arms, actuators, hands, soft grippers
3. [Actuators and gearboxes](docs/03_actuators_gearboxes.md): cycloidal vs planetary vs harmonic vs belt/QDD
4. [Electronics and control hardware](docs/04_electronics_control.md)
5. [Software and kinematics](docs/05_software_kinematics.md)
6. [End effectors and tool changer](docs/06_end_effectors_tool_changer.md)
7. [BOM, budget and sourcing](docs/07_bom_budget_sourcing.md)
8. [Roadmap and milestones](docs/08_roadmap.md)
9. [Decision log and open questions](docs/09_decisions_open_questions.md)
10. [Drivers and custom PCBs](docs/10_drivers_and_custom_pcbs.md)
11. [Controls and vision track](docs/11_controls_vision_track.md)
12. [Printing and fabrication](docs/12_printing_fabrication.md)
13. [Purchasing calendar](docs/13_purchasing_calendar.md)
14. [Math guide](docs/14_math_guide.md)
15. [Mass and design options](docs/15_mass_and_design_options.md): where the weight is and what each fix buys
16. [Packaging and routing](docs/16_packaging_and_routing.md): where the electronics live and how the harness runs
17. [Project history and research notes](docs/17_project_history.md)
18. [CAD and mechanical architecture](docs/18_cad_mechanical_architecture.md) (read with 19)
19. [CAD review](docs/19_cad_review.md): dimensions, holes and bores, assemblies, range of motion, PETG and heat
20. [The full arm in Fusion](docs/20_cad_full_arm.md): every part by script, mated, swept, hole-probed
21. [Checks on the full CAD](docs/21_checks_and_review.md): spring, BOM from the holes, slicing, masses, link strength
22. [Print readiness](docs/22_print_readiness.md): every part judged for fit, form and printing; print order
23. [Singularities and cyclic coordinate descent](docs/23_singularities_and_ccd.md): which singularities seven joints really have, and whether CCD beats DLS (it doesn't here)
24. [First prints and the J2 bench](docs/24_first_prints_and_j2_bench.md): hardware list, assembly order and hand tests
25. [QA review](docs/25_qa_review.md): CAD/STL hole and wall screen, schematic/BOM audit, structural, thermal, firmware and control fixes

Also: [print tolerances](docs/print_tolerances.md), [actuator bench procedure](tests/actuator_bench.md), [BOM](docs/bom.csv).

## Tools

All tools read the same `arm.toml` as the simulator, so the sizing numbers and the sim cannot disagree.
Install with `pip install -e "software[tools]"`.

| Tool | What it does |
|---|---|
| `tools/torque_budget.py` | What each joint must hold (worst pose, rated payload) against what its motor and ratio deliver at standstill and full speed, plus a tipping check |
| `tools/design_options.py` | The same budget for what-if designs side by side (lighter wrist motors, motors moved inboard, 6-DOF, shorter arm) |
| `tools/cycloid.py` | Cycloidal disc generator: checks eccentricity, undercut and web thickness, writes a DXF for Fusion |
| `tools/gears.py` | Planetary calculator (valid tooth counts, 1 or 2 stages) and involute gear generator (DXF + herringbone STLs) |
| `tools/coupons.py` | Tolerance test coupons (pins, bearing seats, heat-set inserts, shaft pegs) as STLs |
| `tools/print_pack.py` | The first print jobs oriented, placed and sliced into Bambu Studio projects, plus the aluminium motor plates as DXF/SVG |
| `tools/fusion_skeleton.py` | Run inside Fusion 360: the CAD skeleton (link lengths, limits, joint axes) from `arm.toml` |
| `tools/math_figures.py` | Redraws the math guide's figures from the real code |
| `tools/bom_total.py` | Budget totals in USD and CAD, and spend per purchase window, from `docs/bom.csv` |

```
python3 tools/torque_budget.py --payload-kg 0.5
python3 tools/cycloid.py --pins 25 --R 50 --Rr 3 --e 1.6 --out cad/bench/cycloid_j2_24to1.dxf
python3 tools/gears.py search --ratio 25 --module 1.25 --max-od 90 --stages 2
```

## Firmware

[`firmware/base_controller`](firmware/base_controller/README.md) is an ESP32-S3 USB↔CAN bridge (SLCAN, works with
python-can on Windows and the Pi) that also sends E-stop and bus-health status frames. The protocol core is
unit-tested and verified end to end against python-can on a PC; the ESP32 glue is compile-checked against stubs of the
real ESP-IDF and Arduino headers, and CI builds it with `arduino-cli` for esp32 cores 2.0.17 and 3.3.12 with no
warnings. It has not run on a real ESP32 yet.

CI (`.github/workflows/tests.yml`) runs the firmware host tests and all Python tests.

## Repo layout

```
docs/        plans, decisions, math guide, reviews, BOM
software/    the deskarm package: kinematics, IK, trajectories, physics sim, twin UI, CAN back end, tests
tools/       sizing calculators and CAD/print generators
firmware/    base controller and joint encoder
hardware/    KiCad schematics for boards A, B and C
cad/         generated bench DXF/STL (the arm itself lives in Fusion 360)
stl/         print-ready exports: coupons, the J1 hub, every printed part from J2 out, sliced plates
tests/       actuator bench procedure and results
```

## Credits

Original design, inspired by PAROL6, Faze4, Thor, OpenArm, Amazing Hand and others. See [CREDITS.md](CREDITS.md).
No licence has been chosen yet, so all rights are reserved for now.

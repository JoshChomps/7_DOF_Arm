# Print tolerances (fill in after printing the coupons)

Generate: `python3 tools/coupons.py` → `stl/coupons/*.stl`; `python3 tools/print_pack.py coupons rings` slices them
into `stl/plates/` ([24](24_first_prints_and_j2_bench.md)). Print each coupon **with the same material, nozzle, layer
height and walls as the real parts**. Record the column that fits as wanted. Seats, journals and pins go into `FITS`
in `tools/fusion_arm.py` and `tools/fusion_j1.py`; the insert pockets are plain numbers in the builders (4.2, 5.6, 6.4).

The coupons were changed on 26 Oct to the sizes the CAD actually uses (they had tested 623/608 seats and 3/8 mm pegs,
and had no column at the CAD's +0.05 pin fit or its 6.4 M5 pocket). Each one has a column at the CAD's current guess:

**Result column: Prusa XL, PETG, Josh's coupons, 9-11 Nov 2026** (the slicer profile was not recorded; the other
printers are blank). A fit belongs to one printer, filament and profile. **Josh will print the real parts on the Prusa XL
(11 Nov)**, so these results apply as they are, provided the real parts use the same filament, nozzle, layer height
and walls as the coupons (note them here once known). The other printers stay blank. Judged by feel, no caliper readings were taken.

| Fit | Coupon | Want | CAD before | Prusa XL PETG (chosen) | A1 mini PLA | A1 mini PETG | CORE One L PETG | CORE One L ASA |
|---|---|---|---|---|---|---|---|---|
| Dowel pin, sliding (cycloid ring pins) | pins | pin turns by hand, no wobble | +0.05 | not tested (dowel pins not bought) | | | | |
| Dowel pin, press (output pins) | pins | press in with a vise | 0 | not tested | | | | |
| 6 mm steel ball seat (tool changer) | pins (6 mm row) | ball seats, no rattle | +0.2 (6.2 hole) | not tested | | | | |
| 623 seat (10 mm, wrist planets) | bearings | firm press by thumb | +0.05 | **+0.10, assumed** (no 623s yet; the 624ZZ tried is a different bearing) | | | | |
| 6802 seat (24 mm, input shafts) | bearings | firm press | +0.05 | **+0.10, assumed** (no 6802s yet) | | | | |
| 6804 seat (32 mm, cycloid discs) | bearings | firm press | +0.05 | **+0.10** (+0.10 and +0.15 both press in, hold and spin; +0.15 is easier) | | | | |
| 6810 seat (65 mm, J1-J4 outputs) | rings_6810 | firm press | +0.05 | **+0.10** (+0.10 and +0.15 both fit, hold, no rattle, spin; 0 too tight) | | | | |
| 6806 seat (42 mm, wrist outputs) | rings_6806 | firm press | +0.05 | **+0.10** (+0.05 also fits; +0.15 easiest; 0 too tight) | | | | |
| 6810 journal (50 mm, output flange stems) | rings_6810 cups | slides on with a firm push, no wobble | −0.05 | **+0.02 (`journal_fit_6810`)**. At −0.05 and even 0, the printed cup rattled and fell off upside down on the Prusa XL; bumped to +0.02 in `fusion_arm.py` and `fusion_j1.py` (pending rebuild + coupon check) | | | | |
| 6806 journal (30 mm) | rings_6806 cups | | −0.05 | **−0.05** (−0.15 fitted best, but −0.05 also works; one value for every journal) | | | | |
| 6802 journal (15 mm, input shaft) | pegs (15 row) | | −0.05 | **−0.05, assumed** (no 6802s yet) | | | | |
| 6804 journal (20 mm, eccentric lobes) | pegs (20 row) | | −0.05 | **−0.05** (0 also fits but is hard to get off) | | | | |
| M3 heat-set insert | inserts (4.2 row) | goes in straight, no bulging | 4.2 | **3.9 (`INSERTS["m3"]`)**, sized for in-hand LUKAISEN OD 4.2 mm (−0.3 mm interference; heat-test before printing full arm) | | | | |
| M4 heat-set insert | inserts (5.6 row) | | 5.6 | **5.6 (`INSERTS["m4"]`)**, sized for in-hand LUKAISEN OD 6.0 mm (−0.4 mm interference; heat-test before printing full arm) | | | | |
| M5 heat-set insert | inserts (6.4 row) | | 6.4 | **6.6 (`INSERTS["m5"]`)**, sized for in-hand LUKAISEN OD 7.0 mm (−0.4 mm interference, avoids wall cracking; heat-test before printing full arm) | | | | |

Inserts in hand: LUKAISEN 180-piece kit (label read from a photo): M3 40, M4 25, M5 15, lengths 4/6/8 (M3, M4) and
6/8/10 (M5), OD 4.2 / 6 / 7. The CAD count (docs/21 §2, plus the 3 tool-changer M4 clamp ears) is about 78 M3, 48 M4,
3 M5, so this kit is short ~38 M3 and ~23 M4 (top-up added to `docs/bom.csv`). The coupon pockets are 7 mm deep, so the test used the 6 mm lengths.

What the results say: on this printer the printed holes come out small (the seats need about +0.10 mm, the 6804's
+0.15 was the last column) and the printed cylinders slightly big or on size, except the large Ø50 mm 6810 cup which
shrunk slightly small. In `FITS` / `INSERTS` (`tools/fusion_arm.py`, `tools/fusion_arm_j7.py`, `tools/fusion_arm_links.py`,
`tools/fusion_j1.py`): **`seat_fit` = +0.10**, **`journal_fit` = −0.05**, **`journal_fit_6810` = +0.02**, and
**`INSERTS` = 3.9 / 5.6 / 6.6 mm** (re-export STLs in Fusion and heat-test inserts on a coupon before printing the arm).
Print `DA_P7_Base` in **ASA** (D39, sits beneath the 14.4 W J7 pancake motor and 3 mm Al thermal plate).
**11-12 Nov snapshot:** every seat part was rebuilt at +0.10 and exported to `stl/da` and `stl/j1`; rebuild again after
opening Fusion to apply the `journal_fit_6810`, `INSERTS`, ribbed links, P56 cages, P7 shift/plate, and gripper updates.

Not on a coupon: the 608 (counterbalance pulley, deferred with the spring), the MR126 (encoder caps) and the F3-8M
axial thrust bearing (gripper, Ø8.2 mm bore). Start them from the 6802 result.

---

## What the CAD assumes until then

The current builders take every fit from one table, `FITS` in `tools/fusion_arm.py` and `tools/fusion_j1.py`, which
is also written into each part as Fusion user parameters: `seat_fit` +0.05 mm until 11 Nov, **+0.10 mm in the builders
now** (bearing outer ring in a printed bore; every seat part rebuilt and re-exported 11-12 Nov),
`journal_fit` −0.05 mm (inner ring on a printed journal), `pin_fit` +0.05 mm (dowel in a hole), `press_fit` 0 and
`clear_fit` +0.2 mm. When the coupons give real numbers, change that table and rebuild. The insert pockets and the
tool changer's 6.2 mm ball seats are separate numbers in the builders and are changed by hand.

The 19 Oct parts (replaced on 20 Oct, [19](19_cad_review.md)) used the same fits; their table is kept below:

| Feature / Hardware | Nominal Size | CAD Model Hole / Feature | Diametral Clearance | Notes |
|---|---|---|---|---|
| **6810 Bearing Seat** (J1 Base, J2 Cheeks) | OD 65.00 mm, W 7.0 mm | **Ø65.05 mm** × 7.50 mm depth | +0.05 mm | Stepped seat with Ø56 mm inner ring relief |
| **6810 Bearing Journal** (J1 Spindle) | ID 50.00 mm | **Ø49.95 mm** | -0.05 mm (h7) | Abuts against Ø53.5 mm seal-clearing step |
| **6806 Bearing Seat** (J5 Forearm Hub) | OD 42.00 mm, W 7.0 mm | **Ø42.05 mm** × 7.50 mm depth | +0.05 mm | Stepped seat with Ø30 mm through-bore |
| **6806 Bearing Journal** (Wrist Yoke Stem) | ID 30.00 mm | **Ø29.95 mm** | -0.05 mm (h7) | Abuts against Ø34.0 mm thrust shoulder |
| **6804 Eccentric Bearing Seat** (J1/J2 Cycloid) | OD 32.00 mm, W 7.0 mm | **Ø32.05 mm** × 6.00 mm depth | +0.05 mm | Through bore in cycloidal discs |
| **6802 Bearing Seat** (J6 Pitch Ears) | OD 24.00 mm, W 5.0 mm | **Ø24.05 mm** × 5.50 mm depth | +0.05 mm | Through-bore Ø15.5 mm for wiring/axle |
| **608-2RS Bearing Cavity** (Counterbalance) | OD 22.00 mm, W 7.0 mm | **16.00 mm** slot width | +2.0 mm (pair) | Houses dual 608 bearings (14 mm combined) |
| **5.0 mm Dowel Pin Flutes** (J1 Base) | OD 5.00 mm | **Ø5.05 mm** flutes | +0.05 mm | Sliding/press fit into cycloid pin ring |
| **6.0 mm Dowel Pin Flutes** (J2 Reducer) | OD 6.00 mm | **Ø6.05 mm** flutes | +0.05 mm | PCD 100.0 mm |
| **M3 Fastener Clearance** (Links, Ears, Standoffs)| M3 (3.0 mm) | **Ø3.40 mm** | +0.40 mm | Free clearance through-hole |
| **M4 Fastener Clearance** (Turntable Spindle) | M4 (4.0 mm) | **Ø4.50 mm** | +0.50 mm | Free clearance with Ø8.0 × 4.2 mm counterbore |
| **M5 Fastener Clearance / Slots** (NEMA23) | M5 (5.0 mm) | **5.40 mm** slot width | +0.40 mm | Slotted belt tensioning travel ±3.0 mm |
| **M6 Fastener Clearance** (Desk Mounting) | M6 (6.0 mm) | **Ø6.50 mm** | +0.50 mm | Free clearance with Ø11.0 × 6.0 mm counterbore |
| **M3 Heat-Set Insert Pocket** | OD 4.2 mm (Voron-style) | **Ø4.00 mm** × 5.50 mm depth | -0.20 mm | 8° taper lead-in |
| **M4 Heat-Set Insert Pocket** (Cheek Foot) | OD 6.0 mm | **Ø5.80 mm** × 9.00 mm depth | -0.20 mm | Deep pocket for high pullout load |
| **M5 Heat-Set Insert Pocket** (Tool Flange) | OD 7.4 mm | **Ø7.20 mm** × 8.00 mm depth | -0.20 mm | **Rear-entry** (10 mm solid retaining shoulder) |

Notes (slicer settings, date, filament brand):
- Slicer XY hole compensation: `+0.10 mm` recommended when printing without reaming.
- Perimeters: 6-8 walls (at least 2.5-3.5 mm of solid wall around every fastener).
- Infill: 35-45% Gyroid.


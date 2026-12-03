# PCB version of the 9-DOF robot (5RSS-S-4RSS)

A desktop version of the 9-DOF parallel robot with grasping capabilities in
which every structural part is a printed circuit board. The base board carries
the controller (ESP32-S3), the 12 V power stage and the servo bus; the servo
cages, cranks, platforms, stud tabs and fingers are plain FR4 boards that are
slotted together and soldered. Every board can be ordered from JLCPCB with the
files in [`fab/`](fab); the base board is also assembled by JLCPCB (SMT).

The prismatic actuators of the original robot are replaced by nine Feetech
STS3215 serial bus servos with cranks, so each leg becomes an RSS chain
(revolute crank, spherical joint, rod, spherical joint). Five legs drive
platform 1 and four legs drive platform 2. The two platforms are joined by an
M3 ball link; their relative rotation about y opens and closes the gripper.

![Three poses of the robot](docs/robot_poses.png)

## Contents

| Folder | Contents |
|---|---|
| `design/` | RSS kinematic model, workspace and torque evaluation, geometry optimisation, final geometry (`geometry_pcb.json`), validation |
| `pcbgen/` | Python generator of every board (KiCad 7 `pcbnew` API), grid router, JLCPCB BOM and CPL export, DRC |
| `fab/` | KiCad boards, Gerber zips, DRC reports, BOM and CPL of the base |
| `docs/` | Figures |

To regenerate everything (KiCad 7 with its Python module, shapely, numpy, scipy):

```bash
cd design && python3 validate.py          # model checks and figure
cd ../pcbgen && /usr/bin/python3 build_all.py
```

## Kinematic model and geometry

Leg i has its crank pivot at S_i = R_s r_i + e_i n_i + h_s z, where r_i is the
radial direction at angle psi_i, n_i the servo shaft direction (r_i turned by a
yaw angle in the base plane) and e_i the offset from the shaft face to the
crank. The crank tip is B_i = S_i + c (cos(theta_i) h_i + sin(theta_i) z) and
the platform ball is A_i = p + Q a_i. The rod length condition |A_i - B_i| = l
gives the closed-form inverse kinematics E cos(theta) + F sin(theta) = G for
each leg. The velocity equations are J xdot = K thetadot, with rows of J equal
to [m_i, (Q a_i) x m_i] and K diagonal, and the servo torques follow from
J^T lambda = -w and tau = K lambda.

The geometry was obtained by differential evolution (`design/optimize.py`).
The cost is the largest servo torque over the workspace set, with penalties on
reachability, crank angle margin, misalignment of the ball links, distances
between legs, overlap of the servo cages, board size and conditioning of J.
The per-servo yaw angle was needed: with the rods in radial planes the robot is
close to a singular configuration at home (the original 5PSS prototype has
1/cond(J) = 7e-4 at home).

Main dimensions (mm): R_s = 98.0, h_s = 35.2, c = 31.7, l = 155.3,
r_p = 69.0, home height 193.4, base board diameter 332.

Workspace set used for the checks: translations of +/-20 mm in x and y and
+/-15 mm in z, common rotations of +/-15 deg about each axis, gripper from
10 deg closed to 30 deg open, and grasp combined with tilt. The gripper angle
g = b2 - a2 opens the fingers when negative: they are 10 mm apart at g = 0 and
about 33 mm apart at g = -25 deg.

| Result over the workspace set | Value |
|---|---|
| All poses reachable | yes |
| Smallest crank angle margin | 16.3 deg |
| Largest ball-link misalignment (crank / platform) | 23.7 / 17.9 deg |
| Smallest distance between cranks / between rods | 44 / 21.0 mm |
| Smallest 1/cond(J) | 0.013 |
| Largest servo torque (static load case below) | 0.45 N m |
| FK(IK(x)) error | 3e-12 mm |
| J, K against finite differences | 5e-10 (relative) |

Static load case: platforms 0.15 kg plus a 0.2 kg payload, a grasp moment of
150 N mm between the platforms and a side force of 2 N along x or y.

The STS3215 at 12 V gives about 2.9 N m of stall torque, so the margin is large;
the limit in practice is the stiffness of the FR4 parts and the ball links.

## Boards

![Base board, top](docs/base_top.png)

| Board | Size (mm) | Qty to order | Qty needed |
|---|---|---|---|
| `base` (2 layers, SMT assembly) | 332.1 x 332.1 | 5 (1 assembled) | 1 |
| `servo_side_plate` | 47.9 x 54.1 | 20 | 18 |
| `crank` | 49.3 x 24.1 | 10 | 9 |
| `stud_tab` | 14.1 x 21.2 | 10 | 9 |
| `joint_tab` | 14.1 x 13.2 | 5 | 2 |
| `finger` | 20.1 x 67.7 | 5 | 4 |
| `platform_1` | 77.9 x 135.5 | 5 | 1 |
| `platform_2` | 75.2 x 122.1 | 5 | 1 |

![Platforms](docs/platforms.png)

![Small parts: servo side plate, crank, stud tab, joint tab, finger](docs/small_parts.png)

All boards: FR4, 2 layers, 1.6 mm, 1 oz copper, HASL lead free (or ENIG),
any solder mask colour. The KiCad DRC of every board has no unconnected item
and no copper violation; the only remaining warnings are silkscreen overlaps.

### Ordering at JLCPCB

1. Upload `fab/<board>/<board>_gerber.zip` for each board (one order per
   board; the small parts can also be panelised by JLCPCB).
2. For the base, select "PCB Assembly", top side, and upload
   `fab/base/base_BOM_JLCPCB.csv` and `fab/base/base_CPL_JLCPCB.csv`. All 25
   BOM lines have an LCSC part number, checked in the JLCPCB parts library.
3. In the assembly preview, check the rotation of every part, especially U2
   (ESP32-S3 module), J2 (USB-C), Q1, U1 and U5, and the polarity of D1, D2,
   D3, C1, C2 and LED1. Correct the rotations in JLCPCB's preview if needed.
4. J1 (XT30) and the nine servo connectors J10 to J18 are through-hole: JLCPCB
   solders them as THT assembly, or they can be soldered by hand.

## Electronics of the base board

![Controller](docs/controller_zoom.png)

- Input: XT30 connector J1, 12 V, at least 10 A. Reverse polarity protection
  with a P-MOSFET (AO4407A, Q1) and 12 V Zener gate clamp, SMBJ15A TVS, two
  470 uF bulk capacitors.
- 3.3 V: TPS563201 buck converter fed from +12 V or from USB VBUS through two
  SS34 diodes, so the ESP32 can be programmed without the 12 V supply.
- ESP32-S3-WROOM-1-N8R2 with native USB on a USB-C connector (USBLC6 ESD
  protection, 5.1 k CC resistors), RESET and BOOT buttons.
- Half-duplex servo bus: U3 (74LVC1G125) drives the bus from BUS_TX when
  BUS_DIR is low (OE is active low); U4 is always enabled and copies the bus to
  BUS_RX. The bus has a 10 k pull-up to 3.3 V and a 100 ohm series resistor.
  The STS3215 accepts 3.3 V logic on its signal line.
- Supply voltage measurement: 33 k / 10 k divider from +12 V on IO1 (2.8 V at
  12 V).
- Copper: GND pour on the top layer, +12V pour on the bottom layer (servo
  supply), GND on the bottom layer under the logic part.

| ESP32-S3 pin | Net | Function |
|---|---|---|
| IO38 | BUS_TX | UART TX to the servo bus |
| IO39 | BUS_RX | UART RX from the servo bus |
| IO40 | BUS_DIR | low = transmit, high = receive |
| IO41 | LED | status LED (active high) |
| IO1 | VSENSE | supply voltage, ADC (x 4.3) |
| IO0 | BOOT | boot button |
| IO19 / IO20 | USB D- / D+ | native USB |

Servo connectors J10 to J18 (2.5 mm pitch, compatible with the STS3215 cable):
pin 1 GND, pin 2 +12V, pin 3 signal, marked G, V, S on the silkscreen. Check
the pin order of the servo cable with a multimeter before connecting.

![Base board, bottom copper](docs/base_bottom.png)

## Mechanical parts to buy

| Part | Qty |
|---|---|
| Feetech STS3215, **12 V version** (30 kg cm) | 9 |
| 12 V power supply, at least 10 A, with XT30 plug | 1 |
| M3 ball stud | 19 |
| M3 ball link (rod end) | 19 |
| M3 threaded rod, cut so that the ball-centre distance is 155.3 mm | 9 |
| M3 x 25 hex standoff (5 per servo cage) | 45 |
| M3 screws and nuts, servo horn screws | as needed |
| Rubber feet, M3 (4 mounting holes in the base) | 4 |

Do not use the 7.4 V version of the STS3215: the base board supplies 12 V to
all servos.

## Assembly

1. Solder J1 and J10 to J18 if they were not assembled by JLCPCB.
2. Servo cages: insert the two side plates of each cage in the base slots
   (the horn relief towards the label "shaft"), solder the tabs on both faces,
   place the servo between the plates and fix the five M3 x 25 standoffs
   around it; they hold the plates together and keep the servo in place.
3. Cranks: screw each crank to the servo horn through the four radial slots,
   then fix a ball stud in the Ø3.2 hole at the tip.
4. Platforms: insert the stud tabs in the slots of the platforms, with the
   ball side outwards, and solder them. Insert the joint tab (ball stud on
   platform 1, ball link on platform 2) and the two fingers of each platform,
   and solder them.
5. Rods: assemble the threaded rods with two ball links each, set the
   ball-centre distance to 155.3 mm, then clip them on the studs.

## Calibration

Set each servo to its home crank angle before mounting the crank. The angle
theta is measured from the horizontal direction h_i of the crank plane, positive
upwards.

| Leg | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 |
|---|---|---|---|---|---|---|---|---|---|
| Platform | 1 | 1 | 1 | 1 | 1 | 2 | 2 | 2 | 2 |
| Home theta (deg) | 15.8 | 12.1 | 11.8 | 14.5 | 9.6 | 17.1 | 22.6 | 7.1 | 26.2 |

The inverse kinematics of `design/rss_kinematics.py` (`RSSRobot.inverse`) gives
the nine crank angles of any pose of the two platforms.

## Points to check before use

- Rotations of the parts in the JLCPCB assembly preview.
- Polarity of the XT30 connector against its moulded marking (the board is
  protected against reverse polarity, but it will not power up).
- Pin order of the servo cables (G, V, S).
- Servo horn: a thickness of 4 mm was assumed; measure it and the horn hole
  pattern before cutting the rods.
- The misalignment of the ball links reaches 23.7 deg; use ball links rated for
  at least 25 deg.
- The central ball link limits the relative rotation of the platforms
  (gripper opening) to about +/-25 deg.
- The ESP32 antenna is at the centre of the base, under the robot; keep metal
  parts away from it.

## References

- Feetech STS3215 drawing and specifications:
  [ST-3215-C044 datasheet](https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf)
- JLCPCB parts library: [jlcpcb.com/parts](https://jlcpcb.com/parts)

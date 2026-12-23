# Bill of materials — hardware

> **3VN Arm 1 only — kept, not taught.** What that arm would cost to buy and print. The course is taught
> on the [SO-101](so101.md), and Season 2 grows it into an
> [XLeRobot](xlerobot.md); neither uses what is on this page. The
> 3VN Arm 1 is the arm this project was first built on. One set of its
> parts was printed but never assembled; it is still in the tree and still tested
> (`PROFILE=threevn_arm_v1`); see `course/archive/README.md`.

> **Printed, not yet built.** The parts are parametric CAD generated
> from the robot profile (`make cad`, see [cad.md](cad.md)), so the
> filament figure below is measured from that geometry rather than
> projected, and one set has been printed. Nothing has been bought,
> assembled, wired or weighed yet, so every figure here is a design or a
> shop price, not a receipt.

**Two figures, stated separately and on purpose.** Quoting "$30 robot arm"
while excluding the controller, the power supply and the wiring would be a
misrepresentation. The arm can be ~$30. The *system* cannot.

| | Cost |
|---|---|
| **The moving arm** — servos, printed parts, fasteners | **~$26–38** |
| **Complete working system** — plus controller, power supply, e-stop and wiring | **~$48–67** |

Prices are typical retail at time of writing and vary by region and
supplier. Buying servos in multi-packs moves the arm figure toward $20.
Bought one at a time in Canada, in the pack sizes shops actually sell,
the list came to about **C$167 before tax** in November 2026.

---

## The arm (~$26–38)

| Item | Qty | Unit | Total | Note |
|---|---|---|---|---|
| MG996R metal-gear servo | 3 | $3–6 | $9–18 | base, shoulder, elbow |
| SG90 / MG90S micro servo | 2 | $2–3 | $4–6 | one for the wrist **and** one for the gripper ([hardware.md](hardware.md)) |
| PLA filament | **168 g** (direct drive, chosen) | $20/kg | $3–4 | **measured from the generated geometry**, including correct quantities (2 fingers, 4 bushings). The linkage exceeds the old 250 g estimate; see docs/cad.md |
| Servo horns | — | — | $0 | **Supplied with the servos.** The 25T spline is not printable (0.74 mm tooth pitch, 1.9 extrusions per tooth), so the printed adapter bolts to the metal horn |
| M3 assortment | see PRINTING.md | — | ~$5 | The holes are now **counted from the geometry** (11 M3 clearance, 12 bushed pivots, 6 horn screws for the direct arm). That is a face count, not a shopping list — a through-hole appears twice and two coaxial holes are one screw — so buy an assortment |
| M3 hardware, bearings, zip ties | — | — | ~$5 | |
| | | | **~$26–38** | |

## Making it work (+$22–29)

These are **not optional**. An arm with no controller and no power supply
does not move, and one with no way to cut its power should not.

| Item | Qty | Unit | Note |
|---|---|---|---|
| ESP32 DevKitC | 1 | ~$6.40 | the controller; it drives all five servos from its own pins |
| 5 V 5 A power supply | 1 | ~$10 | see below |
| Emergency stop, latching | 1 | ~$3–10 | in the servo supply line; see below |
| Dupont wire, barrel jack, capacitor | — | ~$3 | |

**On the power supply.** Do not power servos from the ESP32's USB rail.
Three MG996R servos can draw several amps under stall, which will brown
out the ESP32 and cause resets that look like firmware bugs. A separate 5 V
supply with a common ground is the minimum safe arrangement.

**On the emergency stop.** It goes in the servo supply's positive line,
so pressing it removes power from the motors and nothing else: the ESP32
stays up and can still report. The firmware's own stop depends on the
firmware running correctly; this one works when it has hung, which is
why [safety.md](safety.md) calls a hardware cut the one that matters.

**No servo driver board.** Earlier versions of this list had a PCA9685
PWM board. The firmware does not use one: it drives the five servos
straight from the ESP32's pins 13, 12, 14, 27 and 26
(`arm/firmware/esp32/src/main.cpp`).

**No IMU.** An MPU6050 used to be on this list because wheel odometry
gets a skid-steer base's heading 30% wrong. The base is optional, so the
IMU is too; it is listed below with it.

## Optional

| Item | Cost | Phase |
|---|---|---|
| USB camera (any UVC) | $8–15 | 12 — perception |
| Raspberry Pi 4/5 or mini PC | $60–120 | on-robot host, if untethering |
| 4× DC gear motors + driver + chassis | $25–40 | 10 — mobile base |
| IMU (MPU6050 / BNO055) | $3–12 | 10 — odometry |
| LiDAR (RPLIDAR A1) | $80–100 | 11 — navigation |

## What you also need, and probably have

A 3D printer (or a print service — ~$15–25 for the set), a soldering iron,
a multimeter, and a USB-C cable.

---

## Software: $0

Every component is free and open source, and all of it is permissively
licensed — which is what makes the container redistributable.

ROS 2 Jazzy, Gazebo Harmonic, `ros2_control`, RViz 2, Docker, Ubuntu,
Python, GCC. Full list with licences: [`../THIRD_PARTY.md`](../THIRD_PARTY.md).

---

## Safety

**This is an educational hobby robot, not industrial equipment.**

Software limits are not a safety system. `ros2_control` enforces joint
limits, and the firmware will enforce them again in Phase 5, but a servo
with a bug, a brownout, or a mechanical failure does not consult either.

- Keep fingers clear of the gripper and the elbow while powered.
- Power the arm from a bench supply with current limiting if you have one.
- Cut power at the supply, not in software, when something goes wrong.
- Do not leave it powered and unattended.
- MG996R servos have enough torque to hurt, and metal gears do not slip.

No mass in the config files is `provenance: measured` yet: they are
`computed` from the CAD or `estimated`. Weigh the parts after printing
and update them, because every margin computed from them (the torque
headroom, the tipping margin) is only as good as those numbers. See
[`roadmap.md`](roadmap.md).

# XLeRobot

> **Planned, not built.** XLeRobot is the robot for Season 2. Nothing in
> this repository describes, simulates or drives it yet: no profile, no
> URDF, no Makefile target. This page says what it is and how it will
> join the stack. The stages themselves are in the
> [seasons plan](../course/seasons-plan.md).

[XLeRobot](https://github.com/Vector-Wangel/XLeRobot) is an open,
low-cost household robot: two SO-101 arms, a two-servo head with a
camera, and a three-omni-wheel base, on an IKEA cart, powered by a
USB-C power station. Its builders put a complete build at about
US$660, excluding printing, tools, shipping and taxes.

## Why it follows the SO-101

A Season 1 student already has one of its arms. Season 2 grows that arm
into an XLeRobot one part at a time (wheels, then a head, then a second
arm), and nothing is replaced.

- **One servo, one bus.** Every joint and wheel is the Feetech STS3215
  the SO-101 already uses: 12 in the two arms, 3 on the omni wheels and
  2 in the head. The `feetech` target and `FeetechSystemInterface` that
  drive the SO-101 today are the starting point. No microcontroller sits
  in between, so the ESP32 firmware of the [3VN Arm 1](firmware.md)
  does not come back.
- **The laptop is the computer.** It rides on the cart, wired to the
  motor boards over USB. A Jetson on board is a bonus lesson, not a
  requirement.
- **Composed, not merged.** Each part gets its own description that
  still builds and runs alone, with a test that asserts it. The repo has
  done this once already, with the 3VN Arm 1 and its skid-steer base
  ([mobile manipulator](mobile-manipulator.md)). That base is not the
  XLeRobot's: it uses DC gearmotors and skid steer, not omni wheels on
  bus servos. The composition pattern carries over, the parts do not.

## What carries over unchanged

The [hardware seam](architecture.md), the profile as the one source of
truth, the test layers, CI, gated deploys, `provenance` on every
physical value, and the rule that safety lives on the robot: speed caps,
limits and the stop on a lost link are enforced robot-side and cannot be
turned off from a page or a cloud service.

## Every stage runs the same cycle

1. **Hardware added.** Build and wire the part.
2. **Simulation updated.** The part joins the description and the
   simulator; the existing tests still pass and the part gets its own.
3. **Capability unlocked.** Built and tested in simulation first.
4. **Tested on the real robot.** The same task on hardware, with
   measured numbers compared against the simulator's prediction.

The order of parts, and what each one unlocks, is in the
[seasons plan](../course/seasons-plan.md), section 3.

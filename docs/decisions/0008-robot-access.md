# ADR-0008: Who may move a robot, and where that is checked

**Status:** proposed · **Date:** 2026-12-22

## Context

Today every way to move the arm starts at the arm's own computer:

- the ROS 2 stack on the laptop (ADR-0003);
- the host tools and the chess player. The chess player's page listens
  only on `127.0.0.1` and refuses a request unless its Host, its Origin
  and a header of its own are right, so another website open in the
  same browser cannot press its buttons;
- the lab, through Web Serial, and only to an arm plugged into the
  visitor's own computer, after the browser has asked them.

Nothing remote can move an arm. That changes with Robot apps, where
someone runs a skill on an arm that is not on their desk, and with
Solutions, where 3VN and a customer's staff run robots at the
customer's site. Both need to know who a person is, which robot is
which, what each person may do on each robot, and afterwards who did
what.

Some of it exists already:

- `vps/learner` signs learners in with Google (OpenID Connect), keeps
  the session in a cookie sealed with an HMAC, and limits requests per
  client address.
- `vps/fleet` takes the status that robots push out; a robot never
  accepts a connection in. Every robot sends the same token.
- 3VN's house default is Google sign-in and then a token of the
  product's own, with one database and one role per product.
- A rule already written in `vps/fleet`: losing the server may cost us
  the view of a robot, never its motion.

## Decision

**The platform decides who may use a robot; the robot enforces it.**

### One door to the motors

Each robot runs one **robot agent**, the only program that moves the
arm for anyone not standing at it. It holds the servo bus, and whoever
asks, it enforces the limits from the robot profile (ADR-0005), a speed
cap, the keep-clear rules, the emergency stop and one controller at a
time, and it logs every command. It grows out of the chess player's
local server, which already guards its page, runs jobs and keeps
records.

The ROS stack keeps its own driver for the course (ADR-0003). The agent
and ROS never hold the bus at the same time: each refuses to start while
the other has the port.

### Who is who

- **People** sign in with Google, as `vps/learner` does. Sessions are
  short. An account that can change other people's access also needs a
  second factor.
- **Robots** each have their own key pair, made on the robot; the
  private key never leaves it. The owner pairs a robot by approving a
  short code the robot shows. One robot's key can be withdrawn without
  touching any other. This replaces the shared fleet token before any
  customer's robot connects.
- **Robots only dial out**, over TLS, to the platform. On the robot, the
  agent listens only on `127.0.0.1`, with the chess player's guards and
  a pairing token for anything that moves the arm.

### What each may do

Roles belong to a robot, never to the whole platform:

| Role | May |
|---|---|
| Owner | everything below, and give or withdraw the other roles |
| Operator | run the skills the owner allowed, inside a lease |
| Viewer | see status and records; the camera only if the owner turns it on |
| Maintainer | calibrate, change limits and update the agent, only with someone at the robot |

3VN's own support staff get in only through a grant from the owner that
ends by itself, and every use of it is logged.

### Leases

A booking becomes a **lease**: a short message signed by the platform
that names the robot, the person, the skills allowed, a start, an end, a
speed cap and an id of its own. The agent checks the signature against
the platform key it learned when it was paired, checks that the lease
names this robot and that its time has come and not gone, and accepts
one lease at a time. Every request carries its lease id; a request
without a live lease is refused. A lease withdrawn early is sent to the
agent, which keeps the withdrawn ids until they would have ended.

When a lease ends or the link drops, the agent finishes or stops the
motion in hand and goes to rest. The emergency stop and the person at
the robot always win over any lease.

### Skills, not joints

A remote request names a skill and its arguments (`chess.move e7e5`),
never a stream of joint angles. Driving the arm by hand stays local, or
with a maintainer and someone at the robot.

A skill written by someone else runs as a separate program that reaches
the arm only through the agent, under the lease of the person running
it. It never loads the driver itself. Our own skills, the chess mover
first, move onto the agent once it exists.

### Records and pictures

- **Every command, who sent it, under which lease, and what happened**
  goes into a log on the robot that is only ever added to, and a copy
  goes to the platform. The chess trial records are its first form.
- **Camera pictures** are the most sensitive thing we will hold: they
  show homes and workplaces. They are off by default for anyone remote,
  kept apart per customer, and deleted after a set time.

### Releases and contributions

- The agent installs only releases that carry our signature. Nobody
  logs in to a customer's robot from outside; the robot pulls its
  updates.
- Pull requests from outside run on GitHub's machines, with a read-only
  token and no secrets. A self-hosted runner never serves a public
  repository.
- The agent, the drivers, the limits and the keep-clear rules need the
  maintainer's review (ADR-0007).

### Why enforce on the robot

1. **The robot is the only place that can see the arm.** Its speed, its
   limits and who is standing next to it are known there, not on a
   server somewhere else.
2. **A platform can fail.** If it goes down, or someone breaks into it,
   the arm can still do no more than a lease already allowed, and never
   anything its own limits forbid.
3. **One door, not three.** Three programs drive the servos today. A
   remote request through each of them would need the same checks three
   times over.
4. **Dialling out needs no open port** at a student's home or a
   customer's site. That is how `vps/fleet` already works.

### What it costs

- **The chess player changes shape.** It talks to the agent instead of
  the bus, and the mover's plans become requests to it.
- **Keys are work:** pairing, withdrawing and renewing robot keys, and
  keeping the platform's own signing key safe.
- **Clocks matter.** A lease has a start and an end, so a robot's clock
  has to be roughly right, with a small allowance either way.
- **Remote use depends on the platform.** Local use, by design, does not.

### Not decided here

- A second way to sign in, for businesses, or passkeys.
- How a customer manages its own staff's accounts.
- How live camera pictures travel: through the relay, or peer to peer.
- Prices.

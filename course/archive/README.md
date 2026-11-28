# Archived course material

Not read by the site builder: it reads `course/*.yaml`, not this
folder.

The course used to be one course on two robots, the 3VN Arm 1 and the
SO-101, with every lesson's default text written for the 3VN Arm 1 and
the SO-101's as a version beside it. On 2026-11-27 it became one course
on the SO-101 alone. What was the 3VN Arm 1's is here, or in git:

| What | Where |
|---|---|
| The robot's card: price, what it teaches, status | `3vn-arm1.yaml` |
| The *Make your own robot* side track, the 3VN Arm 1's design story | `track-make-your-own-robot.yaml` |
| The 3VN Arm 1 version of every lesson | git, at commit `2f71290` |
| The site builder that rendered a course per robot | git, at commit `2f71290` |

To read a lesson as it was:

```bash
git show 2f71290:course/02-describing.yaml
```

The robot itself is not archived. Its description, simulation, CAD,
firmware and tests are all still in the tree and still run:
`make sim PROFILE=threevn_arm_v1`, `make play PROFILE=threevn_mm_v1`.

To bring the side track back as it was, move its file up to `course/`.
It is written for the 3VN Arm 1, so check its text first.

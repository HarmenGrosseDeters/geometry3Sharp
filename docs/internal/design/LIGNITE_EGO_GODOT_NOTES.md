# Lignite ego mode: notes for a later Godot version

Written 2026-12-23. The WPF ego mode (driving a bucket-wheel excavator by keyboard) got better but is still far from
good, so it rests. This page keeps what a rewrite can use. Code references are to PR #3585 (response and dig rate),
PR #3591 (reasons) and the parked draft PR #3595 (collisions).

## Why it felt bad

Measured headless on a synthetic 26 m bench at 60 frames per second on 4 cores. Not measured: real terrain, a
Windows machine, or how it looks and feels on screen.

| Cause | Measured before | After #3585 |
|---|---|---|
| Kinematics stepped in 0.25 s ticks | key to motion 250 ms at 1x | next frame |
| Dig rate not limited, exact cuts queued behind the wheel | cut step at 60x: p95 1.9 s, max 2.3 s | p95 0.17 s, max 0.32 s |
| Wheel cut far more than the machine can | 24,600 m³ beyond capacity in 15 s | 37 m³ |

Other causes, read from the code:

- A refused action often showed no reason, a technical one, or one that vanished at once.
- The body passed through the ground, and every part passed through belts and other machines.
- Motion and cutting run on two threads. Some refusals arrive after the move and pull the machine back.
- The motion thread sees a height-grid snapshot, while the truth is an exact solid. The two can disagree.
- The default time scale was 60x, so small key presses moved the machine a long way (now 10x).

Faster reaction alone did not cure the feeling. Tried on real terrain, digging then stopped showing altogether:

- The wheel sent four sweeps per simulated second and the worker cut them one batch after the other, so the queue
  grew into thousands. Bound the queue: join waiting sweeps, and let the machine wait for the ground.
- A cut over already dug ground removes nothing but adds triangles, until one cut takes a minute. Do not cut where
  nothing stands above the wheel.
- The real capacity as a speed limit left 1 % of key speed in a face. Show the load instead. #3591 turns the limit off
  by default, so the capacity row in the table above holds only with the limit switched on.
- A stopped or slow simulation looked like a working one. Say it on screen.

## Rules that do not depend on WPF

| Quantity | Value |
|---|---|
| Crawler speed | 0.12 m/s |
| Minimum turn radius; turn rate on the spot | 60 m; 0.02 rad/s |
| Slew rate; boom pitch rate | 0.035 rad/s; 0.045 rad/s |
| Boom pitch range (negative is up) | -0.46 to 0.34 rad |
| Capacity (Bagger 288) | 10,000 loose m³/h, swell 1.25, so about 2.2 bank m³/s |
| Travel grade limit; dozer micro slope | 3.18°; 8.5° |
| Margin to the map edge | 40 m |

- With the dig limit on, one dig budget is shared by drive, slew and boom. Each motion takes its share, so none starves another.
- Aim: refuse a move before it happens. In the WPF version an overhang is still found after the move.
- Aim: every refusal says why and what to do next, and marks the spot. #3591 gives plain words and a 3 s hold, but
  not every text names a next step and not every refusal has a spot.
- Reasons in use: machine down, map edge, slope, boom would hit or rests on the ground, boom end stops, terrace
  depth, face above reach, belt full or disconnected, wheel in the air, wheel at full capacity (only with the dig limit
  on), waiting for the cut, stopped simulation, failed cut, keys not reaching the view. The draft adds: body hits ground, ground higher than the wheel, belt in the way, machine in the way.

## What collisions need

The draft (#3595) is unreviewed and never seen on screen. Its approach:

- Sample points on the boom truss (with a radius), counterweight and deck; belts as thick segments with a clear height;
  other machines as cylinders.
- A move may not increase how deep the machine already is in something. This lets a stuck machine back out.
- The turning wheel removes ground, but may not enter ground that stands higher than its top.

Still missing: a check of the turning wheel against belts and machines, collision shapes taken from the model instead of hand-set numbers, the undercarriage against steep
ground, a cost measurement per frame, and the same checks for automatic mode.

## What to do differently from the start

These are proposals, not tested.

- One fixed 60 Hz simulation owns the machine and the ground it can touch. Godot only draws it and reads keys.
- Show material removal at once on a representation made for that (a chunked height field or voxels). Run exact
  Booleans only behind it, for volumes, or not at all in the driving mode.
- Every command returns either the motion done or a typed reason. The screen text is made from the type.
- Draw dug ground from the exact cut mesh, or at 1 m or finer all around the cut. A vertical wall drawn from a
  height grid with 2 or 4 m vertex spacing gets 2 to 4 m teeth.
- Slope the two end walls of each sweep as well as the outer arc. Today only the arc of an automatic-mode cut gets the
  batter; ego-mode cuts have none.
- Plan routes with the sideways tilt limit from the start. In the WPF demo 81 of 129 test routes exceed it (#3603).
- Route search got fast in #3588: cache the move tests of the whole terrain and redo only changed tiles, reject bad
  joints in the search and before the costly smoothing, run the slope-reserve variants in parallel, and plan off the
  UI thread with cancel.
- Define collision shapes with the model, and use the same shapes for driving, digging and route planning.
- Keep time compression apart from the physics, and tune the feel at 1x first.
- Decide early how much realism the game wants: at real capacity the wheel crawls through a deep face.
- Carry over the tests as behaviour (speeds, capacity, refusals), not the WPF code.

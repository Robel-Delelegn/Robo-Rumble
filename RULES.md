# Rules

**Goal:** push the other robot out of the ring.

## Match
- Best of 3 rounds: first to 2 wins. A drawn round is played again, up to 5 rounds in total. If
  the score is level after that, the match is a draw.
- Sides swap every round.

## Round
- The ring is a raised round platform, 1.5 m in radius and 0.2 m high.
- Robots start about 1.7 m apart, facing each other. The start varies a little with the seed,
  always as an exact mirror through the centre, so neither side gets a better start.
- You lose the round if
  - the centre of your body leaves the ring, or
  - you stay knocked over (tilted more than 60 degrees) for 3 seconds, or
  - your controller crashes or stops responding (see below).
- If both lose at the same moment, the round is a draw.
- After 20 seconds the legal ring (red line) shrinks steadily and reaches zero at 50 seconds. The
  platform stays, but a robot outside the line is out. Stalling therefore cannot work: hold the centre.

## Robots
- Both are the same Unitree Go2 with the same joint gains (kp 150, kd 1.5) and torque limits
  (23.7 Nm hip and thigh, 45.43 Nm calf).
- One change from the original model: bodies have friction (0.5), so pushing does not just slide off.

## Controllers
- `act` is called 50 times per simulated second and returns 12 target joint angles in radians: hip,
  thigh, calf for front-left, front-right, rear-left, rear-right. Targets are clamped to the joint ranges.
- You see your own joints, motion and position, the ring radius, the time, and the opponent's position,
  height, heading and tilt. You always see yourself starting on the negative x side.
- The simulator waits for both controllers, so a faster computer gives no advantage within the limit.
- Limits: 30 s to load, 10 s for `reset`, 0.1 s for each `act`. If you miss a step or return something
  invalid, your last action is held and the miss is logged. 50 misses in a row is a forfeit.
- A controller that has crashed also forfeits the remaining rounds.
- Entries: at most 200 files and 100 MB, no links.
- No interfering with the simulator, the other entry or the computer.

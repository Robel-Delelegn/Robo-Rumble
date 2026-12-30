# 3. Arena and rules

## Arena

- A round ring, 3.0 m wide (radius 1.5 m) and 0.2 m high. It does not shrink. Its surface is light with a white border.
- Four walls around it, 4.3 m from the centre and 0.56 m high. Nobody else is in the arena.
- Friction is 0.8 for the feet and 0.5 for the bodies.

## A match

A match has **five rounds**, one from each starting position. Whoever wins more rounds wins the match. If it is
level after five, up to 3 sudden-death rounds follow, face to face, until one side leads. If it is still level, the match is a draw.

| Round | Start | Your robot |
|---|---|---|
| 1 | Face to face | looks at the opponent |
| 2 | Offset | looks ahead, 0.4 m to the side of the line through the centre |
| 3 | Angled | turned 45 degrees |
| 4 | Side on | turned 90 degrees |
| 5 | Back to back | looks away from the opponent |

Each robot starts 0.85 m from the centre. Both get exactly the same start, turned by 180 degrees around the centre,
with the same small random changes (up to 5 cm, 0.08 rad). The sides swap every round.

## A round

A round lasts at most **2 minutes**. You **lose** it as soon as

- the centre of your robot's body is outside the ring, or
- your robot is knocked over: tilted more than 60 degrees for 3 seconds in a row. Getting up in time is allowed.

If neither has happened after 2 minutes, **the robot nearer the centre of the ring wins**: the horizontal distance of the body's
centre counts. Less than 1 cm difference is a draw. If both robots lose in the same step (0.02 s), the round is a draw.
The same goes for the very rare case that the physics breaks down.

## If a program fails

Before Start, the match checks both programs. If one is not connected, **the match does not start** and the window says which one and why.

If your program crashes during the match, misses 50 commands in a row, uses up its thinking time or adds a second publisher for `/lowcmd`, you lose that round
**and all rounds after it**. It is not restarted. If both fail, those rounds are draws.

## Not allowed

These rules rely on trust; the software does not enforce them.

- Getting information in any other way than through your robot's topics, for example from the simulator, its files or the other ROS domain.
- Disturbing the opponent's program, the simulator or the computer.
- Using the network, or getting help from a person during the match.
- Reading or writing outside your own folder, or leaving programs running after the match.

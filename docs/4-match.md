# 4. How a match is computed

The simulator is MuJoCo 3.9.0. Physics runs in steps of 0.004 s. Every fifth step the robots get new sensor readings and
answer with a command: 50 times per simulated second.

## Which program drives which robot

The first entry on the command line drives robot 1, the second robot 2, in every round, even though the robots swap their starting sides. Each robot has its
own ROS domain that no other program on the computer uses. Before Start, the match checks for each entry that

- the program is running, in its own robot's domain and in no other,
- it subscribes to `/lowstate`,
- it is the only one that publishes `/lowcmd` there, and
- a command it sends arrives at its robot.

The window and the terminal then show for example `Robot 1 (orange): Classic by Player A: connected`, or `NOT connected` with the reason. If another program
joins during the match, the match stops and does not count. Domains that something else is using are skipped, so two matches can run at the same time.

## One step

1. The simulator publishes a new camera picture and lidar cloud if there is one, then `/utlidar/imu`.
2. It publishes `/lowstate`, always last, to both robots.
3. Both programs think at the same time. The simulator waits for the first `/lowcmd` sent after the `/lowstate`.
4. When both have answered, or the time is up, it moves the physics on by 0.02 s.

A fast program makes the match compute faster, but gives no advantage: the simulated time stands still while you think.

## Time limits

| What | Limit |
|---|---|
| From starting your program to its first `/lowcmd` | 60 s |
| First `/lowcmd` of a round | 10 s |
| Every other `/lowcmd` | 0.1 s |
| All answers of one round together | 60 s, so 10 ms on average in a full round |

Before the match there is one practice exchange, so that your model is loaded and warmed up. `tick` is 0 then, as at the start of a round.
Your program keeps running through all rounds. Both programs share the processor; the graphics card is hidden from both.

## Repeatable results

The same entries with the same `--seed` give the same match, to the last digit, on the same computer. We tested this with the
classical example against itself: five runs, three of them beside a training run and two with every core overloaded, were identical. It holds only if

- your program has no randomness of its own (or a fixed seed), and
- every program uses the same computer and graphics card, if it uses the camera, and
- no command is missed. A miss depends on how busy the computer is.

Without `--seed` every match gets a new random one. It decides the small changes of the start and the sensor noise, and is stored in the recording.

## Recordings

Every match is saved in `matches/`, with what each program printed (`log_A.txt`, `log_B.txt`).

- `./play watch matches/<folder>/match.sumo` shows it again.
- `./play video matches/<folder>/match.sumo` makes an MP4.
- `./play verify matches/<folder>/match.sumo` computes the whole match again from the recorded motor commands. It says `EXACT` if every round ends in
  the same state to the last digit, `SAME RESULT` if only the last digits differ, as another processor may cause, or `FAILED`.

**A recording contains every motor command of both robots**, so an opponent can study it. It contains no code, no model and none of the printed text.
If you only want to show a match, share the MP4.

## How long a match takes

The window shows each round while the next one is being computed. Five full rounds take about 11 minutes to watch, eight with sudden
death about 17. Most matches are much shorter. The first round has to be computed before it is shown: a few seconds with fast
programs, a little over a minute if one uses its full thinking time.

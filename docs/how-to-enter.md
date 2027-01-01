# How to enter

1. **Choose a challenge** in the [list](../README.md#challenges) and download it as its page says.
2. **Get it ready, once:** `./setup.sh` ([details](setup.md))
3. **Copy the challenge's starter** and write your control into it. Put your names into `robot.yaml`.
4. **Try it** against an example: `./play fight my_robot <example>`
5. **Pack it:** `./play pack my_robot` checks your entry and writes the ZIP.
6. **Send the ZIP** to the person who runs the match. In WhatsApp, send it **as a document**.

On [match day](match-day.md), that person runs `./play fight player_a.zip player_b.zip`. The first ZIP drives robot 1, the second robot 2. The window shows
who is connected to which robot, and then Start.

You never choose a robot, a side or a ROS domain: the same program works as either robot.

# What to submit

A folder, or a ZIP of it, with

```
my_robot/
  robot.yaml      who you are, and which file to start
  main.py         your ROS 2 node (any name)
  ...             everything it needs: more code, model files
```

Your program starts inside its own folder. Load your files from there:
`Path(__file__).parent / "model.onnx"`. Any folder structure is fine.

## robot.yaml

```yaml
standard: v1                  # required: the version you built for
robot_name: Shovel            # required: shown in the match, up to 24 characters
competitor: Player A          # required: your name or nickname, up to 32 characters
program: main.py              # required: the file to start
team: Team A                  # optional, up to 32 characters
color: "#e07b00"              # optional: colour of your robot; the quotes are needed
description: "Stays low."     # optional, up to 200 characters
```

- `standard: rc2`, the earlier name of v1, is accepted too.
- Only these fields, one `field: value` per line. Letters of any alphabet are fine.
- A `.py` program is started with the platform's Python. Any other file is run directly and must be executable, for example a compiled C++ node.
  See [examples/cpp](../challenges/01-robot-sumo/examples/cpp): `build.sh` in that folder builds it, and it has played full matches. Build on Ubuntu 24.04 with ROS 2 Jazzy, and
  send the built program, not only its source: nothing is compiled for you. Libraries that are not part of the software below must be in your folder.
- If both robots have the same name, the match shows "(A)" and "(B)". If the colours are too similar, the second robot gets another one.

## Software you can rely on

Ubuntu 24.04, ROS 2 Jazzy with Cyclone DDS, Python 3.12, and exactly the versions in [requirements.txt](../requirements.txt):
NumPy, ONNX, ONNX Runtime, OpenCV and PyYAML. PyTorch is **not** part of it: export your model to ONNX, as the example does.
You may put other pure-Python packages into your folder. Models run on the processor, not on the graphics card.

## Limits

The ZIP may have up to 300 MB, 1000 MB unpacked, and 2000 files. No links and no password.

## Check and pack

```bash
./play check my_robot
```

starts your program exactly as a match does, lets it act for a moment from all five starts and prints what it listens to, how fast it
answers and what is wrong. If your program crashes, its output is in the file that the check names.

```bash
./play pack my_robot
```

writes `<robot name>.zip`, checks that ZIP and never overwrites an older one. Send that file. In WhatsApp choose **Document**.
Your code and model are readable for whoever receives the ZIP, so agree on when to send it.

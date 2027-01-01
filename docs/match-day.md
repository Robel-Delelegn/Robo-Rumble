# Match day

How to run a match once you have both entries. The first time on a computer, [install it](setup.md).
The computer that runs the match should have the [latest version](versions.md): `git pull`, then `./setup.sh`.

**An entry is a normal program with your rights. Only run entries from people you trust.**

## 1. Open a terminal and go to the folder of Robo-Rumble

```bash
cd Robo-Rumble
```

## 2. Put both entries into `entries_in`

Make the folder, and copy the two ZIP files (or the two folders) into it. ZIPs don't need to be unpacked. Git ignores this folder.

```bash
mkdir -p entries_in
```

Then look at the exact names:

```bash
ls entries_in
```

## 3. Check both entries

Use your own file names. **Keep the quotes**: WhatsApp likes names such as `player_b (1).zip`.

```bash
./play check "entries_in/player_a.zip" "entries_in/player_b (1).zip"
```

Both should say `OK`.

## 4. Start the match

```bash
./play fight "entries_in/player_a.zip" "entries_in/player_b (1).zip"
```

**The first file is robot 1, the second is robot 2.** For folders, write the folder instead: `"entries_in/player_a"`.

A window opens. It shows both robots with their names, and one line for each:
`Robot 1 (orange): <robot> by <competitor>: connected`. When both are connected, press **Start**.

- There are five rounds of up to 2 minutes. You win a round by pushing the other robot out of the ring or knocking it over. When time runs out, the robot nearer the centre wins.
- Whoever wins more rounds wins the match. If it is level, up to three extra rounds follow.

Close the window when you are done. To stop a match completely, press `Ctrl+C` in the terminal; an unfinished match is not saved.
If you only close the window, the match is still computed to the end and saved.

## 5. Watch it again, or make a video

The terminal prints a line such as `replay: matches/20270101-200000-000_player-a_vs_player-b/match.sumo`. Everything from that match is in that folder.
Use your own path in these commands:

```bash
./play watch "matches/20270101-200000-000_player-a_vs_player-b/match.sumo"
```

```bash
./play video "matches/20270101-200000-000_player-a_vs_player-b/match.sumo"
```

The video is saved as `match.mp4` in the same folder. Making it can take about twice as long as the match.

## If something goes wrong

| You see | What to do |
|---|---|
| `NOT connected. ...` or `NOT OK ...` | The rest of the line says what is wrong. The competitor fixes it and sends a new ZIP |
| `there is no such file or folder`, perhaps with only a piece of the name such as `(1).zip` | The quotes are missing or the name is wrong. Look again with `ls entries_in` |
| `there is no robot.yaml` | It isn't an entry, or the folder was packed wrongly. The competitor should make the ZIP with `./play pack` |
| `robot.yaml: ... is missing` or `robot.yaml: unknown field ...` | The competitor corrects that field. All fields are in [What to submit](submit.md) |
| `No module named '...'` | The program needs a Python package that isn't part of the standard. The competitor puts it into the entry folder, or does without it |
| Anything else the program printed | It is in `log_A.txt` (robot 1) or `log_B.txt` (robot 2) in the match folder |
| No window | Open the match with `./play watch ...` as in step 5. If there is none, add `--no-window` to the fight command to get at least the result |
| No sound | Click "Sound" in the window's bar (move the mouse to see it), or press `M`. Then check the PC's volume |

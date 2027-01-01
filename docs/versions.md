# Versions

Each challenge has a **standard**: the robot, the arena, the topics, the rules and all exact numbers, in the folder `standard/` of the challenge.

- **A published version never changes.** The platform compares its own code with the standard before every match, and refuses to play if they differ.
- **Every change to it gets a new version number**, such as v2, and a line in the challenge's change log that says what changed and why. Nothing changes silently.
- `robot.yaml` names the version an entry was made for. If that version doesn't fit, the match says so and doesn't start.
- **The computer that runs the match should have the latest version.** An older download may refuse an entry made for a newer one. To update: `git pull`, then `./setup.sh`.

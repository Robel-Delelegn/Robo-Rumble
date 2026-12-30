"""Circles to the opponent's side, then pushes it sideways, where it is weakest."""
import math
import sumokit as kit


class Controller:
    def reset(self, info):
        self.gait = kit.Trot(height=0.20)
        self.way = 0

    def act(self, obs):
        if kit.is_down(obs):
            return kit.get_up(obs)
        ox, oy = kit.opponent_in_ring(obs)
        heading = obs["yaw"] + obs["opp_yaw"]
        # Where am I, seen from the opponent? 0 = in front of it, +-pi/2 = at its side.
        seen = kit.wrap(math.atan2(obs["pos"][1] - oy, obs["pos"][0] - ox) - heading)
        if not self.way:
            # Go round on the side nearer to the ring centre.
            self.way = 1 if math.sin(math.atan2(-oy, -ox) - heading) > 0 else -1
        turn = kit.face(obs, ox, oy)
        dist = math.hypot(*obs["opp_rel"])
        if abs(seen) > 0.9 or dist < 0.55 or obs["time"] > 6:
            return self.gait.step(obs, 1.0, kit.inside_line(obs), turn, pitch=0.0, shift=0.03)
        goal = heading + kit.wrap(seen + self.way * 0.7)
        vx, vy = kit.drive_to(obs, ox + 0.85 * math.cos(goal), oy + 0.85 * math.sin(goal), 0.8)
        return self.gait.step(obs, vx, vy, turn)

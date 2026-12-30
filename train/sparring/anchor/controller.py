"""Takes the centre, stays low and wide, and lets the shrinking ring do the work."""
import math
import sumokit as kit


class Controller:
    def reset(self, info):
        self.gait = kit.Trot(height=0.18, freq=2.5, swing=0.06, width=0.06)

    def act(self, obs):
        if kit.is_down(obs):
            return kit.get_up(obs)
        ox, oy = kit.opponent_in_ring(obs)
        turn = kit.face(obs, ox, oy)
        vx, vy = kit.drive_to(obs, 0.0, 0.0, 0.6)
        if math.hypot(*obs["opp_rel"]) < 0.8:
            vx = max(vx, 0.5) if abs(turn) < 1.2 else vx  # lean into anyone who comes close
        return self.gait.step(obs, vx, vy, turn, pitch=0.0, shift=0.03)

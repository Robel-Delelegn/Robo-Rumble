"""Crouches very low, gets its nose under the opponent and drives it out.

The numbers came from a short random search against Bulldozer and Anchor.
"""
import math
import sumokit as kit


class Controller:
    def reset(self, info):
        self.gait = kit.Trot(height=0.16, freq=2.2, swing=0.056, stance=0.555, width=0.05, level=0.85)

    def act(self, obs):
        if kit.is_down(obs):
            return kit.get_up(obs)
        ox, oy = kit.opponent_in_ring(obs)
        near = math.hypot(*obs["opp_rel"]) < 0.85
        sideways = kit.inside_line(obs, 1.4) if near else 0.0
        turn = kit.face(obs, ox, oy)
        return self.gait.step(obs, 1.1 if abs(turn) < 1.2 else 0.1, sideways, turn,
                              pitch=-0.07 if near else 0.05, shift=0.05)

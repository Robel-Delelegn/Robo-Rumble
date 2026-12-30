"""Walks straight at the opponent and keeps pushing. The simplest useful entry."""
import sumokit as kit


class Controller:
    def reset(self, info):
        self.gait = kit.Trot(height=0.22)

    def act(self, obs):
        if kit.is_down(obs):
            return kit.get_up(obs)
        ox, oy = kit.opponent_in_ring(obs)
        turn = kit.face(obs, ox, oy)
        vx = 0.9 if abs(turn) < 1.2 else 0.1
        return self.gait.step(obs, vx, 0.0, turn, pitch=0.08, shift=0.03)

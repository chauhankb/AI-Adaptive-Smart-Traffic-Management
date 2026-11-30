"""Tabular Q-learning agent for the four-way SUMO traffic intersection."""
from __future__ import annotations

import json
import random
from pathlib import Path

DIRECTIONS = ("N", "S", "E", "W")
GREEN_ACTIONS = (10, 20, 30)  # seconds
ACTIONS = tuple((direction, green) for direction in DIRECTIONS for green in GREEN_ACTIONS)


def discretize_queue(queue: int) -> int:
    """Map queue length into a compact state bucket."""
    if queue <= 0:
        return 0
    if queue <= 5:
        return 1
    return 2


def encode_state(queues: dict[str, int]) -> str:
    """State is four queue buckets, ordered N,S,E,W."""
    return "".join(str(discretize_queue(int(queues.get(d, 0)))) for d in DIRECTIONS)


class QLearningAgent:
    def __init__(
        self,
        learning_rate: float = 0.15,
        discount_factor: float = 0.90,
        epsilon: float = 0.20,
        epsilon_min: float = 0.03,
        epsilon_decay: float = 0.97,
        seed: int | None = None,
    ):
        self.alpha = learning_rate
        self.gamma = discount_factor
        self.epsilon = epsilon
        self.epsilon_min = epsilon_min
        self.epsilon_decay = epsilon_decay
        self.random = random.Random(seed)
        self.q: dict[str, list[float]] = {}

    def _values(self, state: str) -> list[float]:
        if state not in self.q:
            self.q[state] = [0.0] * len(ACTIONS)
        return self.q[state]

    def choose_action(self, state: str, explore: bool = True) -> int:
        values = self._values(state)
        if explore and self.random.random() < self.epsilon:
            return self.random.randrange(len(ACTIONS))
        best = max(values)
        candidates = [i for i, value in enumerate(values) if value == best]
        return self.random.choice(candidates)

    def learn(self, state: str, action: int, reward: float, next_state: str, done: bool = False):
        current = self._values(state)
        next_values = self._values(next_state)
        target = reward if done else reward + self.gamma * max(next_values)
        current[action] += self.alpha * (target - current[action])

    def end_episode(self):
        self.epsilon = max(self.epsilon_min, self.epsilon * self.epsilon_decay)

    def save(self, path: str | Path):
        path = Path(path)
        path.write_text(json.dumps({
            "algorithm": "tabular_q_learning",
            "alpha": self.alpha,
            "gamma": self.gamma,
            "epsilon": self.epsilon,
            "q_table": self.q,
            "actions": [{"direction": d, "green_seconds": g} for d, g in ACTIONS],
        }, indent=2), encoding="utf-8")

    def load(self, path: str | Path):
        path = Path(path)
        if not path.exists():
            return False
        data = json.loads(path.read_text(encoding="utf-8"))
        self.q = {str(k): [float(x) for x in v] for k, v in data.get("q_table", {}).items()}
        self.epsilon = float(data.get("epsilon", self.epsilon))
        return True

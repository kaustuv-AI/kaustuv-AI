"""3-D RRT* path planner (Karaman & Frazzoli, IJRR 2011).

Algorithm per iteration:
  1. sample x_rand (goal-biased, uniform inside the flight envelope)
  2. x_nearest = nearest tree node; x_new = steer(x_nearest -> x_rand, step)
  3. reject x_new if it or the edge violates the safety margin
  4. choose parent: among nodes within radius r_n, pick the one giving the
     lowest cost-to-come with a collision-free edge
  5. rewire: neighbours that become cheaper through x_new get x_new as parent
     (and their sub-trees inherit the lower cost)
  6. keep the best node connected to the goal; continue for `max_iter`
     iterations so the path keeps improving (anytime behaviour).

Neighbour radius: r_n = min(gamma * (log n / n)^(1/3), step * eta), the 3-D
shrinking-ball rule that gives asymptotic optimality.
"""
import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class RRTResult:
    path: np.ndarray                 # (K,3) waypoints start..goal
    cost: float                      # path length [m]
    first_solution_iter: int
    first_solution_cost: float
    iterations: int
    nodes: np.ndarray                # tree vertices (for plots)
    parents: np.ndarray              # parent index per vertex (-1 = root)
    cost_history: list = field(default_factory=list)   # (iteration, best cost)


class RRTStar:
    def __init__(self, collision_model, step=2.5, goal_bias=0.08, max_iter=3000,
                 gamma=40.0, goal_tol=1.0, edge_check_step=0.25, seed=0):
        self.cm = collision_model
        self.step, self.goal_bias, self.max_iter = step, goal_bias, max_iter
        self.gamma, self.goal_tol, self.edge_step = gamma, goal_tol, edge_check_step
        self.rng = np.random.default_rng(seed)
        lim = collision_model.xy_limit
        self.lo = np.array([-lim, -lim, collision_model.z_min])
        self.hi = np.array([lim, lim, collision_model.z_max])

    # ------------------------------------------------------------------
    def _sample(self, goal):
        if self.rng.random() < self.goal_bias:
            return goal.copy()
        return self.lo + self.rng.random(3) * (self.hi - self.lo)

    def _steer(self, a, b):
        d = b - a
        n = np.linalg.norm(d)
        return b.copy() if n <= self.step else a + d * (self.step / n)

    def _edge_free(self, a, b):
        return self.cm.segment_free(a, b, self.edge_step)

    # ------------------------------------------------------------------
    def plan(self, start, goal):
        start, goal = np.asarray(start, float), np.asarray(goal, float)
        if not self.cm.is_free(start):
            raise ValueError(f"start {start} violates the safety margin")
        if not self.cm.is_free(goal):
            raise ValueError(f"goal {goal} violates the safety margin")

        cap = self.max_iter + 2
        V = np.zeros((cap, 3))
        parent = -np.ones(cap, dtype=int)
        cost = np.zeros(cap)
        V[0], n = start, 1
        best_goal_node, best_cost = -1, math.inf
        first_iter, first_cost, history = -1, math.inf, []

        # Direct connection: if the straight line is free it is optimal.
        if self._edge_free(start, goal):
            V[1], parent[1], cost[1] = goal, 0, np.linalg.norm(goal - start)
            path = np.array([start, goal])
            return RRTResult(path, float(cost[1]), 0, float(cost[1]), 0, V[:2], parent[:2],
                             [(0, float(cost[1]))])

        it = 0
        for it in range(1, self.max_iter + 1):
            x_rand = self._sample(goal)
            d2 = np.sum((V[:n] - x_rand) ** 2, axis=1)
            i_near = int(np.argmin(d2))
            x_new = self._steer(V[i_near], x_rand)
            if not self.cm.is_free(x_new) or not self._edge_free(V[i_near], x_new):
                continue

            # --- choose parent among neighbours ---------------------------
            r = min(self.gamma * (math.log(n + 1) / (n + 1)) ** (1 / 3), self.step * 3.0)
            dist = np.linalg.norm(V[:n] - x_new, axis=1)
            near = np.flatnonzero(dist <= r)
            best_p, best_c = i_near, cost[i_near] + dist[i_near]
            for j in near[np.argsort(cost[near] + dist[near])]:
                c = cost[j] + dist[j]
                if c >= best_c:
                    break
                if self._edge_free(V[j], x_new):
                    best_p, best_c = j, c
                    break
            k = n
            V[k], parent[k], cost[k] = x_new, best_p, best_c
            n += 1

            # --- rewire ----------------------------------------------------
            for j in near:
                c_through = best_c + dist[j]
                if c_through + 1e-9 < cost[j] and self._edge_free(x_new, V[j]):
                    delta = cost[j] - c_through
                    parent[j] = k
                    self._propagate(j, delta, parent, cost, n)

            # --- try to connect to the goal ---------------------------------
            dg = np.linalg.norm(goal - x_new)
            if dg <= self.step * 2 and self._edge_free(x_new, goal):
                c_goal = best_c + dg
                if c_goal < best_cost:
                    best_cost, best_goal_node = c_goal, k
                    if first_iter < 0:
                        first_iter, first_cost = it, c_goal
            # re-evaluate (rewiring may have reduced the goal node's cost)
            if best_goal_node >= 0:
                best_cost = min(best_cost, cost[best_goal_node] + np.linalg.norm(goal - V[best_goal_node]))
                if it % 25 == 0:
                    history.append((it, float(best_cost)))

        if best_goal_node < 0:
            raise RuntimeError(f"RRT* found no path in {self.max_iter} iterations")

        # Pick the cheapest of all goal-connectable nodes at the end.
        dg = np.linalg.norm(V[:n] - goal, axis=1)
        cand = np.flatnonzero(dg <= self.step * 2)
        cand = cand[np.argsort(cost[cand] + dg[cand])]
        for j in cand:
            if cost[j] + dg[j] <= best_cost + 1e-9 and self._edge_free(V[j], goal):
                best_goal_node, best_cost = j, cost[j] + dg[j]
                break
        path = [goal]
        j = best_goal_node
        while j >= 0:
            path.append(V[j])
            j = parent[j]
        path = np.array(path[::-1])
        history.append((it, float(best_cost)))
        return RRTResult(path, float(best_cost), first_iter, float(first_cost), it,
                         V[:n].copy(), parent[:n].copy(), history)

    @staticmethod
    def _propagate(root, delta, parent, cost, n):
        """Lower the cost of `root` and all its descendants by delta."""
        stack = [root]
        par = parent[:n]
        while stack:
            j = stack.pop()
            cost[j] -= delta
            stack.extend(np.flatnonzero(par == j).tolist())


def path_length(path):
    return float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))


def shortcut(path, cm, iterations=200, seed=0, step=0.25):
    """Random shortcutting: replace sub-paths by straight free segments."""
    rng = np.random.default_rng(seed)
    pts = [np.asarray(p, float) for p in path]
    for _ in range(iterations):
        if len(pts) <= 2:
            break
        i, j = sorted(rng.choice(len(pts), 2, replace=False))
        if j - i < 2:
            continue
        if cm.segment_free(pts[i], pts[j], step):
            pts = pts[:i + 1] + pts[j:]
    # final greedy pass
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not cm.segment_free(pts[i], pts[j], step):
            j -= 1
        out.append(pts[j])
        i = j
    return np.array(out)

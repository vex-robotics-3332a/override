"""Hairpin: turn the chassis while its direction of travel flips through a stop.

Time-optimal control of the first-order drive model. Each side's command is free in
[-1, 1]; the linear and turning channels are their mean and half-difference:

    dv/dt = (v_max·u_lin − v) / τ_lin,   τ_lin = v_max / a0,   u_lin = (u_R + u_L) / 2
    dω/dt = (ω_max·u_rot − ω) / τ_rot,   τ_rot = ω_max / α0,   u_rot = (u_R − u_L) / 2

The commands are held over ``STEPS`` equal steps, which makes the dynamics exact
linear recurrences, so "can this be done in T seconds?" is a linear program. The
shortest feasible T is found by bisection. Entry and exit turn rates are tied to the
curvature of the neighbouring curves (ω = κ·speed), which keeps ω continuous at the
joins. Optimal mode also chooses the entry and exit speeds, trading hairpin time
against the time the neighbouring runs lose braking for or relaunching from them.

Problems are solved in a canonical frame (entering forwards, turning left) and
mirrored back. Speeds are in in/s, angles in radians, times in seconds unless a name
says otherwise.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from functools import lru_cache
from math import atan2, ceil, cos, exp, hypot, log, pi, sin

import numpy as np
import scipy.sparse as sparse
from scipy.optimize import linprog, minimize

from motionProfiler import Robot, wrap_angle

STEPS = 64
SAMPLE_PERIOD_S = 0.01
INTEGRATION_SUBSTEPS = 10
MIN_TURN_RAD = 1e-3
MAX_DURATION_S = 4.0
TIME_TOLERANCE_S = 5e-4
HINT_MARGIN = 0.03
HINT_WINDOW_S = 0.08
# Boundary states stay this far inside the speed limits so they're reachable in finite time.
EDGE_MARGIN = 0.98
PENALTY_TANGENTS = 12
CRUISE_FRACTION_MAX = 0.95
LIMIT_TOLERANCE = 1e-3
GOLDEN = (5 ** 0.5 - 1) / 2


@dataclass(frozen=True)
class HairpinLimits:
    robot: Robot

    @classmethod
    def from_robot(cls, robot: Robot) -> "HairpinLimits":
        return cls(robot)

    @property
    def max_speed(self) -> float:
        return float(self.robot.max_speed)

    @property
    def max_accel(self) -> float:
        return float(self.robot.max_acceleration)

    @property
    def spin_rate(self) -> float:
        return float(self.robot.max_angular_speed)

    @property
    def full_angular_accel(self) -> float:
        return float(self.robot.max_angular_accel)

    @property
    def linear_time_constant(self) -> float:
        return self.max_speed / self.max_accel

    @property
    def turn_time_constant(self) -> float:
        return self.spin_rate / self.full_angular_accel

    def key(self) -> tuple[float, float, float, float]:
        return (self.max_speed, self.max_accel, self.spin_rate, self.full_angular_accel)


@dataclass(frozen=True)
class HairpinRequest:
    """One hairpin. ``entry_speed`` / ``exit_speed`` of None are chosen by the optimiser.

    Curvatures are the signed path curvatures (1/in) where the previous curve ends and
    the next one starts; a curve driven at speed s turns at κ·s.
    """

    start_pose: tuple[float, float, float]
    entry_sign: float
    turn: float
    speed_cap: float
    rate_cap: float
    entry_speed: float | None = None
    exit_speed: float | None = None
    entry_curvature: float = 0.0
    exit_curvature: float = 0.0
    # Field pose the hairpin must finish on. None lets the solver choose the end.
    end_pose: tuple[float, float, float] | None = None

    @property
    def side(self) -> float:
        return 1.0 if self.turn >= 0 else -1.0


@dataclass(frozen=True)
class CanonicalProblem:
    """Hairpin entering forwards and turning left by ``turn`` > 0; ω ties are κ·speed."""

    limits_key: tuple[float, float, float, float]
    turn: float
    speed_cap: float
    rate_cap: float
    entry_speed: float | None
    exit_speed: float | None
    entry_curvature: float
    exit_curvature: float
    # End position in the canonical frame (entering forward, turning left). None if unpinned.
    end_xy: tuple[float, float] | None = None

    @property
    def limits(self) -> HairpinLimits:
        return HairpinLimits(Robot(*self.limits_key))

    def boundary_cap(self, curvature: float) -> float:
        """Fastest boundary speed on curvature κ: inside the speed diamond and both caps."""
        limits = self.limits
        top = limits.max_speed / (1.0 + abs(curvature) * limits.max_speed / limits.spin_rate)
        if abs(curvature) > 1e-12:
            top = min(top, self.rate_cap / abs(curvature))
        return EDGE_MARGIN * min(top, self.speed_cap)


@dataclass(frozen=True)
class Solution:
    duration_s: float
    entry_speed: float
    exit_speed: float
    left: tuple[float, ...]
    right: tuple[float, ...]
    feasible: bool


@dataclass(frozen=True)
class HairpinPlan:
    samples: list[dict]
    entry_speed: float
    exit_speed: float
    duration_s: float
    within_limits: bool
    peak_decel: float
    along_extent: float
    lateral_extent: float
    reversal_fraction: float | None
    left_commands: tuple[float, ...]
    right_commands: tuple[float, ...]

    @property
    def end_pose(self) -> tuple[float, float, float]:
        return tuple(self.samples[-1]["p"]) if self.samples else (0.0, 0.0, 0.0)


def braking_penalty(speed: float, cruise: float, limits: HairpinLimits) -> float:
    """Seconds lost braking at full power from ``cruise`` down to ``speed`` versus holding ``cruise``."""
    if speed >= cruise or cruise <= 0:
        return 0.0
    top, tau = limits.max_speed, limits.linear_time_constant
    braking_s = tau * log((top + cruise) / (top + speed))
    distance = tau * (cruise - speed) - top * braking_s
    return braking_s - distance / cruise


def launch_penalty(speed: float, cruise: float, limits: HairpinLimits) -> float:
    """Seconds lost launching at full power from ``speed`` up to ``cruise`` versus holding ``cruise``."""
    if speed >= cruise or cruise <= 0:
        return 0.0
    top, tau = limits.max_speed, limits.linear_time_constant
    launch_s = tau * log((top - speed) / (top - cruise))
    distance = top * launch_s - tau * (cruise - speed)
    return launch_s - distance / cruise


def _tangents(penalty, upper: float, cruise: float, limits: HairpinLimits) -> list[tuple[float, float]]:
    """(slope, intercept) lines whose maximum under-approximates the convex ``penalty`` on [0, upper]."""
    lines = []
    h = 1e-4 * max(upper, 1.0)
    for i in range(PENALTY_TANGENTS):
        s = upper * i / (PENALTY_TANGENTS - 1)
        lo, hi = max(s - h, 0.0), min(s + h, upper)
        slope = (penalty(hi, cruise, limits) - penalty(lo, cruise, limits)) / (hi - lo) if hi > lo else 0.0
        lines.append((slope, penalty(s, cruise, limits) - slope * s))
    return lines


class _Program:
    """The linear program for one canonical problem at one duration.

    Variables: u_L[N], u_R[N], v[N+1], ω[N+1], θ[N+1], entry speed, exit speed, and the
    entry / exit time penalties.
    """

    def __init__(self, problem: CanonicalProblem):
        self.problem = problem
        limits = problem.limits
        n = STEPS
        self.n = n
        self.iL, self.iR = 0, n
        self.iv, self.iw, self.ith = 2 * n, 3 * n + 1, 4 * n + 2
        self.i_in, self.i_out = 5 * n + 3, 5 * n + 4
        self.iz_in, self.iz_out = 5 * n + 5, 5 * n + 6
        self.nvar = 5 * n + 7

        cruise = min(problem.speed_cap, CRUISE_FRACTION_MAX * limits.max_speed)
        entry_top = problem.boundary_cap(problem.entry_curvature)
        exit_top = problem.boundary_cap(problem.exit_curvature)
        bounds = (
            [(-1.0, 1.0)] * (2 * n)
            + [(-problem.speed_cap, problem.speed_cap)] * (n + 1)
            + [(-problem.rate_cap, problem.rate_cap)] * (n + 1)
            + [(None, None)] * (n + 1)
            + [(0.0, 0.0)] * 4
        )
        bounds[self.ith] = (0.0, 0.0)
        bounds[self.ith + n] = (problem.turn, problem.turn)
        cost = np.zeros(self.nvar)
        rows: list[np.ndarray] = []
        rhs: list[float] = []
        for index, z, speed, top, penalty in (
            (self.i_in, self.iz_in, problem.entry_speed, entry_top, braking_penalty),
            (self.i_out, self.iz_out, problem.exit_speed, exit_top, launch_penalty),
        ):
            if speed is None:
                bounds[index] = (0.0, top)
                bounds[z] = (0.0, None)
                cost[z] = 1.0
                for slope, intercept in _tangents(penalty, top, cruise, limits):
                    row = np.zeros(self.nvar)
                    row[index], row[z] = slope, -1.0
                    rows.append(row)
                    rhs.append(-intercept)
            else:
                fixed = min(max(speed, 0.0), top)
                bounds[index] = (fixed, fixed)
                bounds[z] = (0.0, 0.0)
        self.bounds = bounds
        self.cost = cost
        self.a_ub = sparse.csr_matrix(np.array(rows)) if rows else None
        self.b_ub = np.array(rhs) if rows else None
        self.free = problem.entry_speed is None or problem.exit_speed is None

    def equalities(self, duration_s: float) -> sparse.csr_matrix:
        problem, limits, n = self.problem, self.problem.limits, self.n
        dt = duration_s / n
        tau_lin, tau_rot = limits.linear_time_constant, limits.turn_time_constant
        top, spin = limits.max_speed, limits.spin_rate
        decay_lin, decay_rot = exp(-dt / tau_lin), exp(-dt / tau_rot)
        # θ over one step: ∫ω = τ_rot(1 − e)·ω_k + (dt − τ_rot(1 − e))·ω_max·u_rot.
        carry = tau_rot * (1.0 - decay_rot)
        drive = dt - carry
        k = np.arange(n)
        rows, cols, vals = [], [], []

        def put(row, col, value):
            rows.append(row)
            cols.append(col)
            vals.append(np.full(np.shape(row), value, dtype=float))

        gain_lin = (1.0 - decay_lin) * top / 2.0
        put(k, self.iv + k + 1, 1.0)
        put(k, self.iv + k, -decay_lin)
        put(k, self.iL + k, -gain_lin)
        put(k, self.iR + k, -gain_lin)
        gain_rot = (1.0 - decay_rot) * spin / 2.0
        put(n + k, self.iw + k + 1, 1.0)
        put(n + k, self.iw + k, -decay_rot)
        put(n + k, self.iR + k, -gain_rot)
        put(n + k, self.iL + k, gain_rot)
        put(2 * n + k, self.ith + k + 1, 1.0)
        put(2 * n + k, self.ith + k, -1.0)
        put(2 * n + k, self.iw + k, -carry)
        put(2 * n + k, self.iR + k, -drive * spin / 2.0)
        put(2 * n + k, self.iL + k, drive * spin / 2.0)
        b = 3 * n
        boundary = (
            (b, self.iv, 1.0, self.i_in, -1.0),
            (b + 1, self.iw, 1.0, self.i_in, -problem.entry_curvature),
            (b + 2, self.iv + n, 1.0, self.i_out, 1.0),
            (b + 3, self.iw + n, 1.0, self.i_out, -problem.exit_curvature),
        )
        for row, state, state_coef, speed, speed_coef in boundary:
            rows.append(np.array([row, row]))
            cols.append(np.array([state, speed]))
            vals.append(np.array([state_coef, speed_coef]))
        return sparse.csr_matrix(
            (np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(3 * n + 4, self.nvar)
        )

    def solve(self, duration_s: float):
        result = linprog(
            self.cost,
            A_ub=self.a_ub,
            b_ub=self.b_ub,
            A_eq=self.equalities(duration_s),
            b_eq=np.zeros(3 * self.n + 4),
            bounds=self.bounds,
            method="highs",
        )
        return result if result.status == 0 else None


def _shortest(program: _Program, hint: float | None):
    """Shortest feasible duration and its LP result, or None if even ``MAX_DURATION_S`` is too short.

    Feasibility is monotone in the duration, so bisect; a ``hint`` (the last answer for a
    nearby problem) narrows the starting bracket.
    """
    low, high, best = 0.0, MAX_DURATION_S, None
    if hint is not None:
        guess = min(hint * (1.0 + HINT_MARGIN), MAX_DURATION_S)
        best = program.solve(guess)
        if best is None:
            low = guess
        else:
            high = guess
            below = program.solve(hint * (1.0 - HINT_MARGIN))
            if below is None:
                low = hint * (1.0 - HINT_MARGIN)
            else:
                high, best = hint * (1.0 - HINT_MARGIN), below
    if best is None or high == MAX_DURATION_S:
        best = best or program.solve(MAX_DURATION_S)
        if best is None:
            return None
    while high - low > TIME_TOLERANCE_S:
        mid = 0.5 * (low + high)
        result = program.solve(mid)
        if result is None:
            low = mid
        else:
            high, best = mid, result
    return high, best


def _golden(program: _Program, low: float, high: float):
    """Golden-section search on [low, high] for the least duration + neighbour penalty.

    Durations too short to be feasible count as infinitely slow; the objective is unimodal
    over the rest, so when both probes are infeasible the minimum lies to the right.
    """
    def total(duration_s):
        result = program.solve(duration_s)
        return (float("inf"), None) if result is None else (duration_s + result.fun, result)

    a, b = high - GOLDEN * (high - low), low + GOLDEN * (high - low)
    (fa, ra), (fb, rb) = total(a), total(b)
    while high - low > TIME_TOLERANCE_S:
        if fa <= fb and fa < float("inf"):
            high, b, fb, rb = b, a, fa, ra
            a = high - GOLDEN * (high - low)
            fa, ra = total(a)
        else:
            low, a, fa, ra = a, b, fb, rb
            b = low + GOLDEN * (high - low)
            fb, rb = total(b)
    if fa <= fb:
        return fa, a, ra
    return fb, b, rb


def _best_tradeoff(program: _Program, hint: float | None):
    """Duration and LP result with the least hairpin time + neighbour penalty, or None if infeasible."""
    if hint is not None:
        low, high = max(hint - HINT_WINDOW_S, 0.0), min(hint + HINT_WINDOW_S, MAX_DURATION_S)
        value, duration_s, result = _golden(program, low, high)
        edge = min(duration_s - low, high - duration_s) < 2 * TIME_TOLERANCE_S
        if result is not None and (not edge or low == 0.0):
            return duration_s, result
    value, duration_s, result = _golden(program, 0.0, MAX_DURATION_S)
    return None if result is None else (duration_s, result)


_duration_hints: dict[tuple, float] = {}


def _hint_key(problem: CanonicalProblem) -> tuple:
    return (
        problem.limits_key,
        problem.turn,
        problem.speed_cap,
        problem.rate_cap,
        problem.entry_speed is None,
        problem.exit_speed is None,
    )


@lru_cache(maxsize=512)
def solve_canonical(problem: CanonicalProblem) -> Solution:
    """Fastest hairpin for ``problem``; with free speeds, the best time including neighbour penalties."""
    program = _Program(problem)
    hint = _duration_hints.get(_hint_key(problem))
    found = _best_tradeoff(program, hint) if program.free else _shortest(program, hint)
    if found is None:
        rest = replace(problem, entry_speed=0.0, exit_speed=0.0)
        fallback = solve_canonical(rest) if rest != problem else None
        if fallback is None or not fallback.feasible:
            return Solution(0.0, 0.0, 0.0, (), (), False)
        return Solution(fallback.duration_s, 0.0, 0.0, fallback.left, fallback.right, False)
    duration_s, result = found
    _duration_hints[_hint_key(problem)] = duration_s
    x = result.x
    n = program.n
    return Solution(
        duration_s=duration_s,
        entry_speed=float(x[program.i_in]),
        exit_speed=float(x[program.i_out]),
        left=tuple(float(u) for u in np.clip(x[:n], -1.0, 1.0)),
        right=tuple(float(u) for u in np.clip(x[n : 2 * n], -1.0, 1.0)),
        feasible=True,
    )


def _rounded(value: float | None, step: float) -> float | None:
    return None if value is None else round(value / step) * step


def canonical(request: HairpinRequest, limits: HairpinLimits) -> CanonicalProblem:
    """Mirror ``request`` into the canonical frame and round it so nearby requests share a solve."""
    side = request.side
    return CanonicalProblem(
        limits_key=limits.key(),
        turn=_rounded(abs(request.turn), 1e-4),
        speed_cap=_rounded(min(request.speed_cap, limits.max_speed), 1e-3),
        rate_cap=_rounded(min(request.rate_cap, limits.spin_rate), 1e-3),
        entry_speed=_rounded(request.entry_speed, 0.01),
        exit_speed=_rounded(request.exit_speed, 0.01),
        entry_curvature=_rounded(side * request.entry_curvature, 1e-3),
        exit_curvature=_rounded(side * request.exit_curvature, 1e-3),
        end_xy=_canonical_end(request),
    )


def _canonical_end(request: HairpinRequest) -> tuple[float, float] | None:
    """Target end position in the canonical frame, rounded to 0.05 in."""
    if request.end_pose is None:
        return None
    x0, y0, heading = request.start_pose
    dx = request.end_pose[0] - x0
    dy = request.end_pose[1] - y0
    along = dx * cos(heading) + dy * sin(heading)
    left = -dx * sin(heading) + dy * cos(heading)
    # Canonical travel is forward; a reversed entry flips both axes. A right turn mirrors y.
    return (_rounded(request.entry_sign * along, 0.05), _rounded(request.side * request.entry_sign * left, 0.05))


PINNED_STEPS = 48
PINNED_SUBSTEPS = 4
ENDPOINT_TOLERANCE_IN = 0.08
HEADING_TOLERANCE_RAD = 0.02


def _pinned_rollout(z, problem: CanonicalProblem, free: bool, want_jac: bool):
    """Integrate a pinned hairpin. Returns the end state and, optionally, its Jacobian."""
    limits = problem.limits
    n = PINNED_STEPS
    top, spin = limits.max_speed, limits.spin_rate
    tau_l, tau_r = limits.linear_time_constant, limits.turn_time_constant
    duration = float(z[0])
    left = z[1 : 1 + n]
    right = z[1 + n : 1 + 2 * n]
    nvar = len(z)
    entry = float(z[-2]) if free else float(problem.entry_speed)
    # v, w, th, x, y
    state = np.array([entry, problem.entry_curvature * entry, 0.0, 0.0, 0.0])
    jac = np.zeros((5, nvar)) if want_jac else None
    if want_jac and free:
        jac[0, -2] = 1.0
        jac[1, -2] = problem.entry_curvature
    h = duration / (n * PINNED_SUBSTEPS)
    dh = 1.0 / (n * PINNED_SUBSTEPS)
    peak_v = abs(state[0])
    peak_w = abs(state[1])
    peak_v_jac = None
    peak_w_jac = None
    if want_jac:
        peak_v_jac = jac[0] * (1.0 if state[0] >= 0.0 else -1.0)
        peak_w_jac = jac[1] * (1.0 if state[1] >= 0.0 else -1.0)
    for k in range(n):
        u_lin = 0.5 * (right[k] + left[k])
        u_rot = 0.5 * (right[k] - left[k])
        for _ in range(PINNED_SUBSTEPS):
            v, w, th = state[0], state[1], state[2]
            v_inf, w_inf = top * u_lin, spin * u_rot
            el, er = exp(-h / tau_l), exp(-h / tau_r)
            v2 = v_inf + (v - v_inf) * el
            w2 = w_inf + (w - w_inf) * er
            turned = w_inf * h + (w - w_inf) * tau_r * (1.0 - er)
            th2 = th + turned
            # Midpoint of the substep, so the position Jacobian stays smooth.
            half = 0.5 * h
            el2, er2 = exp(-half / tau_l), exp(-half / tau_r)
            vm = v_inf + (v - v_inf) * el2
            wm = w_inf + (w - w_inf) * er2
            thm = th + w_inf * half + (w - w_inf) * tau_r * (1.0 - er2)
            c, s = cos(thm), sin(thm)
            x2 = state[3] + vm * c * h
            y2 = state[4] + vm * s * h
            if want_jac:
                # Derivatives of the substep map, then chain through the incoming Jacobian.
                dv2_dv, dv2_dul = el, top * (1.0 - el)
                dw2_dw, dw2_dur = er, spin * (1.0 - er)
                dth_dw = tau_r * (1.0 - er)
                dth_dur = spin * (h - tau_r * (1.0 - er))
                dvm_dv, dvm_dul = el2, top * (1.0 - el2)
                dthm_dw = tau_r * (1.0 - er2)
                dthm_dur = spin * (half - tau_r * (1.0 - er2))
                # h depends on duration.
                del_dh = el / tau_l
                der_dh = er / tau_r
                dv2_dh = -(v - v_inf) * del_dh
                dw2_dh = -(w - w_inf) * der_dh
                dth_dh = w_inf + (w - w_inf) * er
                dvm_dh = -(v - v_inf) * (el2 / tau_l) * 0.5
                dthm_dh = 0.5 * (w_inf + (w - w_inf) * er2)
                dx_dh = vm * c + h * (dvm_dh * c - vm * s * dthm_dh)
                dy_dh = vm * s + h * (dvm_dh * s + vm * c * dthm_dh)
                local = np.zeros((5, 5))
                local[0, 0] = dv2_dv
                local[1, 1] = dw2_dw
                local[2, 1] = dth_dw
                local[2, 2] = 1.0
                local[3, 0] = h * dvm_dv * c
                local[3, 1] = -h * vm * s * dthm_dw
                local[3, 2] = -h * vm * s
                local[3, 3] = 1.0
                local[4, 0] = h * dvm_dv * s
                local[4, 1] = h * vm * c * dthm_dw
                local[4, 2] = h * vm * c
                local[4, 4] = 1.0
                nxt = local @ jac
                # duration column
                nxt[0, 0] += dv2_dh * dh
                nxt[1, 0] += dw2_dh * dh
                nxt[2, 0] += dth_dh * dh
                nxt[3, 0] += dx_dh * dh
                nxt[4, 0] += dy_dh * dh
                # command columns: u_lin and u_rot each take half of each side
                i_l, i_r = 1 + k, 1 + n + k
                for col, d_lin, d_rot in ((i_l, 0.5, -0.5), (i_r, 0.5, 0.5)):
                    nxt[0, col] += dv2_dul * d_lin
                    nxt[1, col] += dw2_dur * d_rot
                    nxt[2, col] += dth_dur * d_rot
                    nxt[3, col] += h * (dvm_dul * d_lin * c - vm * s * dthm_dur * d_rot)
                    nxt[4, col] += h * (dvm_dul * d_lin * s + vm * c * dthm_dur * d_rot)
                jac = nxt
            state = np.array([v2, w2, th2, x2, y2])
            if abs(v2) >= peak_v:
                peak_v = abs(v2)
                if want_jac:
                    peak_v_jac = jac[0] * (1.0 if v2 >= 0.0 else -1.0)
            if abs(w2) >= peak_w:
                peak_w = abs(w2)
                if want_jac:
                    peak_w_jac = jac[1] * (1.0 if w2 >= 0.0 else -1.0)
    return state, jac, peak_v, peak_w, peak_v_jac, peak_w_jac


@lru_cache(maxsize=256)
def solve_pinned(problem: CanonicalProblem) -> Solution:
    """Shortest pinned hairpin: one nonlinear solve, with the end position constrained."""
    free = problem.entry_speed is None or problem.exit_speed is None
    # The unpinned solution ignores position and is only a starting guess.
    guess_problem = replace(problem, end_xy=None)
    guess = solve_canonical(guess_problem)
    if not guess.feasible or not guess.left:
        return Solution(0.0, 0.0, 0.0, (), (), False)
    n = PINNED_STEPS
    src = np.linspace(0.0, len(guess.left) - 1, n)
    left = np.interp(src, np.arange(len(guess.left)), guess.left)
    right = np.interp(src, np.arange(len(guess.right)), guess.right)
    z0 = np.concatenate([[min(MAX_DURATION_S, guess.duration_s * 1.25)], left, right])
    bounds = [(max(0.05, guess.duration_s), MAX_DURATION_S)] + [(-1.0, 1.0)] * (2 * n)
    if free:
        z0 = np.concatenate([z0, [guess.entry_speed, guess.exit_speed]])
        bounds += [
            (0.0, problem.boundary_cap(problem.entry_curvature)),
            (0.0, problem.boundary_cap(problem.exit_curvature)),
        ]
    target = problem.end_xy

    def unpack_exit(z):
        return float(z[-1]) if free else float(problem.exit_speed)

    def equalities(z):
        state, _, _, _, _, _ = _pinned_rollout(z, problem, free, False)
        exit_speed = unpack_exit(z)
        return np.array([
            state[3] - target[0],
            state[4] - target[1],
            state[2] - problem.turn,
            state[0] + exit_speed,
            state[1] - problem.exit_curvature * exit_speed,
        ])

    def equalities_jac(z):
        _, jac, _, _, _, _ = _pinned_rollout(z, problem, free, True)
        out = np.zeros((5, len(z)))
        out[0] = jac[3]
        out[1] = jac[4]
        out[2] = jac[2]
        out[3] = jac[0]
        out[4] = jac[1]
        if free:
            out[3, -1] += 1.0
            out[4, -1] -= problem.exit_curvature
        return out

    def inequalities(z):
        _, _, peak_v, peak_w, _, _ = _pinned_rollout(z, problem, free, False)
        return np.array([problem.speed_cap - peak_v, problem.rate_cap - peak_w])

    def inequalities_jac(z):
        _, _, _, _, peak_v_jac, peak_w_jac = _pinned_rollout(z, problem, free, True)
        return np.vstack([-peak_v_jac, -peak_w_jac])

    result = minimize(
        lambda z: float(z[0]),
        z0,
        method="SLSQP",
        jac=lambda z: np.array([1.0] + [0.0] * (len(z) - 1)),
        bounds=bounds,
        constraints=[
            {"type": "eq", "fun": equalities, "jac": equalities_jac},
            {"type": "ineq", "fun": inequalities, "jac": inequalities_jac},
        ],
        options={"maxiter": 60, "ftol": 1e-8},
    )
    err = np.max(np.abs(equalities(result.x))) if result.x is not None else 1e9
    reached = err <= max(ENDPOINT_TOLERANCE_IN, HEADING_TOLERANCE_RAD)
    if not reached:
        return Solution(guess.duration_s, guess.entry_speed, guess.exit_speed, guess.left, guess.right, False)
    z = result.x
    entry = float(z[-2]) if free else float(problem.entry_speed)
    exit_speed = unpack_exit(z)
    return Solution(
        duration_s=float(z[0]),
        entry_speed=entry,
        exit_speed=exit_speed,
        left=tuple(float(u) for u in z[1 : 1 + n]),
        right=tuple(float(u) for u in z[1 + n : 1 + 2 * n]),
        feasible=True,
    )


class _Trajectory:
    """Exact canonical state between steps for piecewise-constant side commands."""

    def __init__(self, solution: Solution, problem: CanonicalProblem):
        limits = problem.limits
        self.top, self.spin = limits.max_speed, limits.spin_rate
        self.tau_lin, self.tau_rot = limits.linear_time_constant, limits.turn_time_constant
        self.dt = solution.duration_s / len(solution.left)
        self.u_lin = [(r + l) / 2.0 for l, r in zip(solution.left, solution.right)]
        self.u_rot = [(r - l) / 2.0 for l, r in zip(solution.left, solution.right)]
        self.starts = []
        v, w, th = solution.entry_speed, problem.entry_curvature * solution.entry_speed, 0.0
        for k in range(len(self.u_lin)):
            self.starts.append((v, w, th))
            v, w, th = self._advance(k, (v, w, th), self.dt)
        self.end = (v, w, th)

    def _advance(self, k: int, state, s: float):
        v, w, th = state
        v_inf, w_inf = self.top * self.u_lin[k], self.spin * self.u_rot[k]
        decay_lin, decay_rot = exp(-s / self.tau_lin), exp(-s / self.tau_rot)
        return (
            v_inf + (v - v_inf) * decay_lin,
            w_inf + (w - w_inf) * decay_rot,
            th + w_inf * s + (w - w_inf) * self.tau_rot * (1.0 - decay_rot),
        )

    def at(self, t: float):
        if t >= self.dt * len(self.u_lin):
            return self.end
        k = min(int(t / self.dt), len(self.u_lin) - 1)
        return self._advance(k, self.starts[k], t - k * self.dt)


def generate_samples(request: HairpinRequest, solution: Solution, problem: CanonicalProblem) -> list[dict]:
    """Profile-format samples ``{p, lv, av, t}`` with t in ms from the hairpin start."""
    duration = solution.duration_s
    if duration <= 0 or not solution.left:
        return []
    trajectory = _Trajectory(solution, problem)
    side, sign = request.side, request.entry_sign
    x, y, heading0 = request.start_pose
    steps = max(2, ceil(duration / SAMPLE_PERIOD_S))
    samples = []
    previous_t = 0.0
    for i in range(steps + 1):
        t = duration * i / steps
        if i > 0:
            dt = (t - previous_t) / INTEGRATION_SUBSTEPS
            for k in range(INTEGRATION_SUBSTEPS):
                v, _, th = trajectory.at(previous_t + (k + 0.5) * dt)
                h = heading0 + side * th
                x += sign * v * cos(h) * dt
                y += sign * v * sin(h) * dt
        v, w, th = trajectory.at(t)
        samples.append({
            "p": (x, y, wrap_angle(heading0 + side * th)),
            "lv": sign * v,
            "av": side * w,
            "t": 1000.0 * t,
        })
        previous_t = t
    return samples


def _commands_ok(speed: tuple[float, float], accel: tuple[float, float], limits: HairpinLimits) -> bool:
    """Both sides' first-order motor commands, |u_lin| + |u_rot|, stay within full power.

    Each channel's command is a/a0 + v/v_max (positive accelerating, negative braking);
    the two sides receive u_lin ± u_rot.
    """
    (linear_speed, angular_speed), (linear_accel, angular_accel) = speed, accel
    speed_use = abs(linear_speed) / limits.max_speed + abs(angular_speed) / limits.spin_rate
    if speed_use > 1.0 + LIMIT_TOLERANCE:
        return False
    u_lin = linear_accel / limits.max_accel + linear_speed / limits.max_speed
    u_rot = angular_accel / limits.full_angular_accel + angular_speed / limits.spin_rate
    return abs(u_lin) + abs(u_rot) <= 1.0 + LIMIT_TOLERANCE


def within_limits(samples: list[dict], limits: HairpinLimits) -> bool:
    """Every drive side stays inside the first-order motor model between consecutive samples."""
    for a, b in zip(samples, samples[1:]):
        dt = (b["t"] - a["t"]) / 1000.0
        if dt <= 0:
            continue
        linear_accel = (b["lv"] - a["lv"]) / dt
        angular_accel = (b["av"] - a["av"]) / dt
        linear_speed = 0.5 * (a["lv"] + b["lv"])
        angular_speed = 0.5 * (a["av"] + b["av"])
        if not _commands_ok((linear_speed, angular_speed), (linear_accel, angular_accel), limits):
            return False
    return True


def optimal_speeds(request: HairpinRequest, limits: HairpinLimits) -> tuple[float, float]:
    """Entry and exit speeds the optimiser picks; given speeds pass through unchanged."""
    if abs(request.turn) < MIN_TURN_RAD:
        return (request.entry_speed or 0.0, request.exit_speed or 0.0)
    solution = solve_request(request, limits)
    return solution.entry_speed, solution.exit_speed


def solve_request(request: HairpinRequest, limits: HairpinLimits) -> Solution:
    problem = canonical(request, limits)
    if problem.end_xy is None:
        return solve_canonical(problem)
    return solve_pinned(problem)


def plan_hairpin(request: HairpinRequest, limits: HairpinLimits) -> HairpinPlan:
    if abs(request.turn) < MIN_TURN_RAD:
        return HairpinPlan([], 0.0, 0.0, 0.0, True, 0.0, 0.0, 0.0, None, (), ())
    problem = canonical(request, limits)
    solution = solve_canonical(problem) if problem.end_xy is None else solve_pinned(problem)
    samples = generate_samples(request, solution, problem)
    return HairpinPlan(
        samples=samples,
        entry_speed=solution.entry_speed,
        exit_speed=solution.exit_speed,
        duration_s=solution.duration_s,
        within_limits=solution.feasible,
        peak_decel=_peak_decel(samples),
        along_extent=_extent(samples, request.start_pose, along=True),
        lateral_extent=_extent(samples, request.start_pose, along=False),
        reversal_fraction=_reversal_fraction(samples, request),
        left_commands=solution.left if request.side > 0 else solution.right,
        right_commands=solution.right if request.side > 0 else solution.left,
    )


def _reversal_fraction(samples: list[dict], request: HairpinRequest) -> float | None:
    """Share of the turn completed when the direction of travel flips (None if it never does)."""
    turned = 0.0
    for a, b in zip(samples, samples[1:]):
        turned += request.side * wrap_angle(b["p"][2] - a["p"][2])
        if request.entry_sign * a["lv"] > 0 >= request.entry_sign * b["lv"]:
            return min(max(turned / abs(request.turn), 0.0), 1.0)
    return None


def _peak_decel(samples: list[dict]) -> float:
    peak = 0.0
    for a, b in zip(samples, samples[1:]):
        dt = (b["t"] - a["t"]) / 1000.0
        if dt > 0 and abs(b["lv"]) < abs(a["lv"]):
            peak = max(peak, (abs(a["lv"]) - abs(b["lv"])) / dt)
    return peak


def _extent(samples: list[dict], start_pose: tuple[float, float, float], *, along: bool) -> float:
    x0, y0, heading = start_pose
    ux, uy = cos(heading), sin(heading)
    if not along:
        ux, uy = -uy, ux
    offsets = [(s["p"][0] - x0) * ux + (s["p"][1] - y0) * uy for s in samples]
    return max((abs(o) for o in offsets), default=0.0)


# --- Optimized motion: one SLSQP solve through a list of anchors ----------

OPT_STEP_IN = 2.0
OPT_MIN_STEPS = 24
OPT_MAX_STEPS = 96
OPT_SUBSTEPS = 4
OPT_CRUISE = 0.70
OPT_POS_TOL_IN = 0.35
OPT_HEADING_TOL_RAD = 0.08
OPT_SPEED_TOL = 1.5
OPT_MIN_GAP_S = 0.02


@dataclass(frozen=True)
class OptimizedAnchorSpec:
    """One anchor in field units: inches, degrees, inches/second."""

    x: float
    y: float
    heading_deg: float
    speed: float
    constrain_x: bool
    constrain_y: bool
    constrain_heading: bool
    constrain_speed: bool


@dataclass(frozen=True)
class OptimizedSolution:
    duration_s: float
    left: tuple[float, ...]
    right: tuple[float, ...]
    arrival_times: tuple[float, ...]
    samples: list[dict]
    feasible: bool
    message: str = ""


def optimized_step_count(length_in: float) -> int:
    steps = int(round(max(length_in, 0.0) / OPT_STEP_IN))
    return max(OPT_MIN_STEPS, min(OPT_MAX_STEPS, steps if steps > 0 else OPT_MIN_STEPS))


def _opt_limits(robot) -> tuple[float, float, float, float]:
    top = float(robot.max_speed)
    spin = float(robot.max_angular_speed)
    tau_l = top / float(robot.max_acceleration)
    tau_r = spin / float(robot.max_angular_accel)
    return top, spin, tau_l, tau_r


def _opt_advance(state, u_lin, u_rot, h, top, spin, tau_l, tau_r):
    v, w, th, x, y = state
    v_inf, w_inf = top * u_lin, spin * u_rot
    el, er = exp(-h / tau_l), exp(-h / tau_r)
    v2 = v_inf + (v - v_inf) * el
    w2 = w_inf + (w - w_inf) * er
    th2 = th + w_inf * h + (w - w_inf) * tau_r * (1.0 - er)
    half = 0.5 * h
    el2, er2 = exp(-half / tau_l), exp(-half / tau_r)
    vm = v_inf + (v - v_inf) * el2
    thm = th + w_inf * half + (w - w_inf) * tau_r * (1.0 - er2)
    return (v2, w2, th2, x + vm * cos(thm) * h, y + vm * sin(thm) * h)


def _opt_unpack(z, n: int, n_interior: int):
    duration = float(z[0])
    left = z[1 : 1 + n]
    right = z[1 + n : 1 + 2 * n]
    times = z[1 + 2 * n : 1 + 2 * n + n_interior]
    return duration, left, right, times


def _opt_rollout(z, anchors: list[OptimizedAnchorSpec], robot, n: int, start_speed: float):
    """Simulate the command sequence and return end state, anchor states, and peaks."""
    top, spin, tau_l, tau_r = _opt_limits(robot)
    n_interior = max(0, len(anchors) - 2)
    duration, left, right, times = _opt_unpack(z, n, n_interior)
    duration = max(duration, 1e-3)
    start = anchors[0]
    state = (
        float(start_speed),
        0.0,
        radians_heading(start.heading_deg),
        float(start.x),
        float(start.y),
    )
    query = [float(t) for t in times] + [duration]
    query_i = 0
    hits: list[tuple[float, float, float, float, float]] = []
    peak_v = abs(state[0])
    peak_w = abs(state[1])
    t = 0.0
    step_dt = duration / n
    for k in range(n):
        u_lin = 0.5 * (float(right[k]) + float(left[k]))
        u_rot = 0.5 * (float(right[k]) - float(left[k]))
        step_end = duration if k == n - 1 else (k + 1) * step_dt
        sub = step_dt / OPT_SUBSTEPS
        for _ in range(OPT_SUBSTEPS):
            target = min(step_end, t + sub)
            while query_i < len(query) and query[query_i] <= target + 1e-12:
                remain = max(0.0, query[query_i] - t)
                if remain > 1e-12:
                    state = _opt_advance(state, u_lin, u_rot, remain, top, spin, tau_l, tau_r)
                    t = query[query_i]
                    peak_v = max(peak_v, abs(state[0]))
                    peak_w = max(peak_w, abs(state[1]))
                hits.append(state)
                query_i += 1
            if t < target - 1e-12:
                state = _opt_advance(state, u_lin, u_rot, target - t, top, spin, tau_l, tau_r)
                t = target
                peak_v = max(peak_v, abs(state[0]))
                peak_w = max(peak_w, abs(state[1]))
    while query_i < len(query):
        hits.append(state)
        query_i += 1
    interior = hits[:-1]
    end = hits[-1] if hits else state
    return end, interior, peak_v, peak_w


def radians_heading(heading_deg: float) -> float:
    return float(heading_deg) * pi / 180.0


def _opt_command(left, right, k: int) -> tuple[float, float]:
    return 0.5 * (float(right[k]) + float(left[k])), 0.5 * (float(right[k]) - float(left[k]))


def _opt_samples(z, anchors, robot, n: int, start_speed: float) -> list[dict]:
    top, spin, tau_l, tau_r = _opt_limits(robot)
    n_interior = max(0, len(anchors) - 2)
    duration, left, right, _ = _opt_unpack(z, n, n_interior)
    if duration <= 0 or n <= 0:
        return []
    start = anchors[0]
    state = (
        float(start_speed),
        0.0,
        radians_heading(start.heading_deg),
        float(start.x),
        float(start.y),
    )
    steps = max(2, ceil(duration / SAMPLE_PERIOD_S))
    samples = [{
        "p": (state[3], state[4], wrap_angle(state[2])),
        "lv": state[0],
        "av": state[1],
        "t": 0.0,
    }]
    t = 0.0
    step_dt = duration / n
    sample_i = 1
    for k in range(n):
        u_lin, u_rot = _opt_command(left, right, k)
        step_end = duration if k == n - 1 else (k + 1) * step_dt
        while sample_i <= steps and duration * sample_i / steps <= step_end + 1e-12:
            target_t = duration if sample_i == steps else duration * sample_i / steps
            h = target_t - t
            if h > 1e-12:
                state = _opt_advance(state, u_lin, u_rot, h, top, spin, tau_l, tau_r)
                t = target_t
            samples.append({
                "p": (state[3], state[4], wrap_angle(state[2])),
                "lv": state[0],
                "av": state[1],
                "t": 1000.0 * target_t,
            })
            sample_i += 1
        if t < step_end - 1e-12:
            state = _opt_advance(state, u_lin, u_rot, step_end - t, top, spin, tau_l, tau_r)
            t = step_end
    return samples


def _polyline_length(anchors: list[OptimizedAnchorSpec]) -> float:
    total = 0.0
    for a, b in zip(anchors, anchors[1:]):
        total += hypot(b.x - a.x, b.y - a.y)
    return total


def _polyline_goal(anchors: list[OptimizedAnchorSpec], x: float, y: float, target_i: int):
    """Next polyline point to chase, advancing once the current anchor is close."""
    while target_i < len(anchors) - 1 and hypot(anchors[target_i].x - x, anchors[target_i].y - y) <= 3.5:
        target_i += 1
    goal = anchors[min(target_i, len(anchors) - 1)]
    return target_i, goal


def _pursuit_command(desired: float, heading: float, cruise: float, top: float) -> tuple[float, float]:
    """Heading-controller command. Reverse aims the tail at the goal."""
    err_f = wrap_angle(desired - heading)
    err_r = wrap_angle(desired + pi - heading)
    if abs(err_r) + 0.15 < abs(err_f):
        err, sign = err_r, -1.0
    else:
        err, sign = err_f, 1.0
    u_rot = max(-1.0, min(1.0, 3.2 * err))
    # Keep driving while turning; ease off only for a large heading error.
    pace = 1.0 if abs(err) < 0.35 else max(0.35, cos(min(abs(err), 0.5 * pi)))
    u_lin = sign * max(0.0, min(1.0, (cruise * pace) / max(top, 1e-6)))
    return u_lin, u_rot


def _guess_commands(
    anchors: list[OptimizedAnchorSpec],
    robot,
    n: int,
    duration: float,
    start_speed: float,
):
    """Follow the anchor polyline with a heading controller, turning while driving."""
    top, spin, tau_l, tau_r = _opt_limits(robot)
    cruise = OPT_CRUISE * top
    start = anchors[0]
    state = (
        float(start_speed),
        0.0,
        radians_heading(start.heading_deg),
        float(start.x),
        float(start.y),
    )
    left = np.zeros(n)
    right = np.zeros(n)
    target_i = 1
    dt = max(duration, 1e-3) / n
    closest = [float("inf")] * max(0, len(anchors) - 2)
    arrival = [duration * (i + 1) / max(1, len(anchors) - 1) for i in range(len(anchors) - 2)]
    t = 0.0
    for k in range(n):
        _, _, th, x, y = state
        target_i, goal = _polyline_goal(anchors, x, y, target_i)
        desired = atan2(goal.y - y, goal.x - x)
        u_lin, u_rot = _pursuit_command(desired, th, cruise, top)
        left[k] = max(-1.0, min(1.0, u_lin - u_rot))
        right[k] = max(-1.0, min(1.0, u_lin + u_rot))
        u_lin, u_rot = _opt_command(left, right, k)
        sub = dt / OPT_SUBSTEPS
        for _ in range(OPT_SUBSTEPS):
            state = _opt_advance(state, u_lin, u_rot, sub, top, spin, tau_l, tau_r)
            t += sub
            for i, anchor in enumerate(anchors[1:-1]):
                d = hypot(state[3] - anchor.x, state[4] - anchor.y)
                if d < closest[i]:
                    closest[i] = d
                    arrival[i] = t
    gap = OPT_MIN_GAP_S
    for i in range(len(arrival)):
        lo = gap * (i + 1)
        hi = duration - gap * (len(arrival) - i)
        arrival[i] = min(max(arrival[i], lo), max(lo, hi))
        if i > 0:
            arrival[i] = max(arrival[i], arrival[i - 1] + gap)
    return left, right, arrival, state


def _controller_duration(
    anchors: list[OptimizedAnchorSpec],
    robot,
    start_speed: float,
    fallback: float,
) -> float:
    """How long the heading controller needs to finish the polyline."""
    top, spin, tau_l, tau_r = _opt_limits(robot)
    cruise = max(8.0, OPT_CRUISE * top)
    state = (
        float(start_speed),
        0.0,
        radians_heading(anchors[0].heading_deg),
        float(anchors[0].x),
        float(anchors[0].y),
    )
    target_i = 1
    t = 0.0
    dt = 0.02
    limit = max(fallback * 3.0, fallback + 2.0, 4.0)
    while t < limit:
        _, _, th, x, y = state
        if target_i >= len(anchors) - 1 and hypot(anchors[-1].x - x, anchors[-1].y - y) <= 2.5:
            return max(fallback, t)
        target_i, goal = _polyline_goal(anchors, x, y, target_i)
        u_lin, u_rot = _pursuit_command(atan2(goal.y - y, goal.x - x), th, cruise, top)
        left = max(-1.0, min(1.0, u_lin - u_rot))
        right = max(-1.0, min(1.0, u_lin + u_rot))
        state = _opt_advance(state, 0.5 * (right + left), 0.5 * (right - left), dt, top, spin, tau_l, tau_r)
        t += dt
    return max(fallback, t)


def _segment_heading(anchor: OptimizedAnchorSpec, fallback: float) -> float:
    return radians_heading(anchor.heading_deg) if anchor.constrain_heading else fallback


def _segment_entry_sign(
    start: OptimizedAnchorSpec,
    end: OptimizedAnchorSpec,
    heading: float,
    signed_speed: float,
) -> float:
    """+1 to enter forwards, -1 to enter backwards."""
    if abs(signed_speed) > 1.0:
        return 1.0 if signed_speed >= 0.0 else -1.0
    desired = atan2(end.y - start.y, end.x - start.x)
    err_f = abs(wrap_angle(desired - heading))
    err_r = abs(wrap_angle(desired + pi - heading))
    return -1.0 if err_r + 0.15 < err_f else 1.0


def _field_commands(left, right, side: float, sign: float):
    """Map canonical hairpin commands into the field frame."""
    left = np.asarray(left, dtype=float)
    right = np.asarray(right, dtype=float)
    u_lin = 0.5 * (right + left) * sign
    u_rot = 0.5 * (right - left) * side
    return u_lin - u_rot, u_lin + u_rot


def _hairpin_segment_guess(
    start: OptimizedAnchorSpec,
    end: OptimizedAnchorSpec,
    signed_speed: float,
    robot,
):
    """Unpinned hairpin HiGHS commands for one anchor-to-anchor segment."""
    heading = _segment_heading(start, atan2(end.y - start.y, end.x - start.x))
    sign = _segment_entry_sign(start, end, heading, signed_speed)
    if end.constrain_heading:
        target = radians_heading(end.heading_deg)
    else:
        travel = atan2(end.y - start.y, end.x - start.x)
        target = travel if sign > 0.0 else travel + pi
    turn = wrap_angle(target - heading)
    if abs(turn) < MIN_TURN_RAD:
        return None
    request = HairpinRequest(
        start_pose=(start.x, start.y, heading),
        entry_sign=sign,
        turn=turn,
        speed_cap=float(robot.max_speed),
        rate_cap=float(robot.max_angular_speed),
        entry_speed=abs(float(signed_speed)),
        exit_speed=abs(float(end.speed)) if end.constrain_speed else None,
    )
    solution = solve_canonical(canonical(request, HairpinLimits(robot)))
    if not solution.feasible or not solution.left:
        return None
    left, right = _field_commands(solution.left, solution.right, request.side, sign)
    # A hairpin reverses travel, so the signed exit speed flips with the entry sign.
    signed_exit = -sign * solution.exit_speed
    return left, right, solution.duration_s, signed_exit


def _allocate_steps(durations: list[float], n: int) -> list[int]:
    total = sum(durations)
    steps = [max(1, int(round(n * duration / total))) for duration in durations]
    while sum(steps) > n:
        steps[steps.index(max(steps))] -= 1
    while sum(steps) < n:
        steps[steps.index(min(steps))] += 1
    return steps


def _straight_segment_guess(
    start: OptimizedAnchorSpec,
    end: OptimizedAnchorSpec,
    signed_speed: float,
    robot,
):
    """Constant drive for a segment that does not turn enough to be a hairpin."""
    heading = _segment_heading(start, atan2(end.y - start.y, end.x - start.x))
    sign = _segment_entry_sign(start, end, heading, signed_speed)
    top = float(robot.max_speed)
    cruise = max(8.0, OPT_CRUISE * top)
    distance = hypot(end.x - start.x, end.y - start.y)
    duration = max(0.25, distance / cruise)
    command = sign * min(1.0, cruise / max(top, 1e-6))
    left = np.full(8, command)
    right = np.full(8, command)
    exit_speed = float(end.speed) if end.constrain_speed else sign * cruise
    return left, right, duration, exit_speed


def _hairpin_chain_guess(anchors: list[OptimizedAnchorSpec], robot, n: int):
    """Hairpin HiGHS start on each anchor interval, stitched into one SLSQP guess."""
    pieces = []
    signed_speed = _start_speed(anchors)
    for start, end in zip(anchors, anchors[1:]):
        piece = _hairpin_segment_guess(start, end, signed_speed, robot)
        if piece is None:
            piece = _straight_segment_guess(start, end, signed_speed, robot)
        left, right, duration, signed_speed = piece
        pieces.append((left, right, duration))
    durations = [duration for _, _, duration in pieces]
    total = sum(durations)
    if total <= 1e-6:
        return None
    steps = _allocate_steps(durations, n)
    left_parts = []
    right_parts = []
    for (left, right, _), count in zip(pieces, steps):
        src = np.linspace(0.0, len(left) - 1, count)
        index = np.arange(len(left))
        left_parts.append(np.interp(src, index, left))
        right_parts.append(np.interp(src, index, right))
    arrival = []
    elapsed = 0.0
    for duration in durations[:-1]:
        elapsed += duration
        arrival.append(elapsed)
    duration = total
    if duration < 0.2:
        scale = 0.35 / duration
        duration = 0.35
        arrival = [time * scale for time in arrival]
    return np.concatenate(left_parts), np.concatenate(right_parts), arrival, duration


def _start_speed(anchors: list[OptimizedAnchorSpec]) -> float:
    start = anchors[0]
    return float(start.speed) if start.constrain_speed else 0.0


def _constraint_residuals(end, interior, anchors: list[OptimizedAnchorSpec]) -> list[float]:
    residuals = []
    for state, anchor in zip(interior, anchors[1:-1]):
        if anchor.constrain_x:
            residuals.append(state[3] - anchor.x)
        if anchor.constrain_y:
            residuals.append(state[4] - anchor.y)
        if anchor.constrain_heading:
            residuals.append(wrap_angle(state[2] - radians_heading(anchor.heading_deg)))
        if anchor.constrain_speed:
            residuals.append(state[0] - anchor.speed)
    end_anchor = anchors[-1]
    residuals.append(end[3] - end_anchor.x)
    residuals.append(end[4] - end_anchor.y)
    if end_anchor.constrain_heading:
        residuals.append(wrap_angle(end[2] - radians_heading(end_anchor.heading_deg)))
    if end_anchor.constrain_speed:
        residuals.append(end[0] - end_anchor.speed)
    return residuals


def _residuals_ok(residuals: list[float], anchors: list[OptimizedAnchorSpec]) -> bool:
    i = 0
    for anchor in anchors[1:-1]:
        if anchor.constrain_x:
            if abs(residuals[i]) > OPT_POS_TOL_IN:
                return False
            i += 1
        if anchor.constrain_y:
            if abs(residuals[i]) > OPT_POS_TOL_IN:
                return False
            i += 1
        if anchor.constrain_heading:
            if abs(residuals[i]) > OPT_HEADING_TOL_RAD:
                return False
            i += 1
        if anchor.constrain_speed:
            if abs(residuals[i]) > OPT_SPEED_TOL:
                return False
            i += 1
    if abs(residuals[i]) > OPT_POS_TOL_IN or abs(residuals[i + 1]) > OPT_POS_TOL_IN:
        return False
    i += 2
    end = anchors[-1]
    if end.constrain_heading:
        if abs(residuals[i]) > OPT_HEADING_TOL_RAD:
            return False
        i += 1
    if end.constrain_speed:
        if abs(residuals[i]) > OPT_SPEED_TOL:
            return False
    return True


def _solve_optimized_once(
    anchors: list[OptimizedAnchorSpec],
    robot,
    n: int,
    start_speed: float,
    duration_guess: float,
    max_duration: float,
    left,
    right,
    arrival,
) -> OptimizedSolution:
    """One SLSQP solve from a command guess."""
    n_interior = len(anchors) - 2
    duration_guess = min(max(float(duration_guess), 0.2), max_duration)
    z0 = np.concatenate([[duration_guess], left, right, arrival])
    bounds = [(0.2, max_duration)] + [(-1.0, 1.0)] * (2 * n)
    for _ in range(n_interior):
        bounds.append((OPT_MIN_GAP_S, max_duration - OPT_MIN_GAP_S))

    def equalities(z):
        end, interior, _, _ = _opt_rollout(z, anchors, robot, n, start_speed)
        values = []
        for state, anchor in zip(interior, anchors[1:-1]):
            if anchor.constrain_x:
                values.append(state[3] - anchor.x)
            if anchor.constrain_y:
                values.append(state[4] - anchor.y)
            if anchor.constrain_heading:
                values.append(wrap_angle(state[2] - radians_heading(anchor.heading_deg)))
            if anchor.constrain_speed:
                values.append(state[0] - anchor.speed)
        end_anchor = anchors[-1]
        values.append(end[3] - end_anchor.x)
        values.append(end[4] - end_anchor.y)
        if end_anchor.constrain_heading:
            values.append(wrap_angle(end[2] - radians_heading(end_anchor.heading_deg)))
        if end_anchor.constrain_speed:
            values.append(end[0] - end_anchor.speed)
        return np.array(values, dtype=float)

    def inequalities(z):
        duration, _, _, times = _opt_unpack(z, n, n_interior)
        _, _, peak_v, peak_w = _opt_rollout(z, anchors, robot, n, start_speed)
        gaps = [duration - 0.15]
        if n_interior:
            gaps.append(float(times[0]) - OPT_MIN_GAP_S)
            for a, b in zip(times, times[1:]):
                gaps.append(float(b) - float(a) - OPT_MIN_GAP_S)
            gaps.append(duration - float(times[-1]) - OPT_MIN_GAP_S)
        gaps.append(float(robot.max_speed) - peak_v)
        gaps.append(float(robot.max_angular_speed) - peak_w)
        return np.array(gaps, dtype=float)

    result = minimize(
        lambda z: float(z[0]),
        z0,
        method="SLSQP",
        bounds=bounds,
        constraints=[
            {"type": "eq", "fun": equalities},
            {"type": "ineq", "fun": inequalities},
        ],
        options={"maxiter": 120, "ftol": 1e-8},
    )
    z = result.x if result.x is not None else z0
    end, interior, _, _ = _opt_rollout(z, anchors, robot, n, start_speed)
    residuals = _constraint_residuals(end, interior, anchors)
    reached = _residuals_ok(residuals, anchors)
    duration, left_z, right_z, times = _opt_unpack(z, n, n_interior)
    samples = _opt_samples(z, anchors, robot, n, start_speed) if reached else []
    message = "" if reached else "The solve did not reach every constrained anchor."
    return OptimizedSolution(
        duration_s=float(duration),
        left=tuple(float(u) for u in left_z),
        right=tuple(float(u) for u in right_z),
        arrival_times=tuple(float(t) for t in times),
        samples=samples,
        feasible=reached,
        message=message,
    )


def solve_optimized(anchors: list[OptimizedAnchorSpec], robot) -> OptimizedSolution:
    """Shortest command sequence that meets the enabled anchor constraints.

    Each interval between anchors is started with the unpinned hairpin HiGHS solve.
    One SLSQP solve then pins the constrained positions.
    """
    if len(anchors) < 2:
        return OptimizedSolution(0.0, (), (), (), [], False, "Need a start and an end.")
    length = _polyline_length(anchors)
    n = optimized_step_count(length)
    start_speed = _start_speed(anchors)
    top = float(robot.max_speed)
    cruise = max(8.0, OPT_CRUISE * top)
    cruise_duration = max(0.35, length / cruise)
    guess = _hairpin_chain_guess(anchors, robot, n)
    if guess is None:
        duration_guess = _controller_duration(anchors, robot, start_speed, cruise_duration)
        left, right, arrival, _ = _guess_commands(anchors, robot, n, duration_guess, start_speed)
    else:
        left, right, arrival, duration_guess = guess
    max_duration = max(duration_guess * 2.5, length / 6.0 + 4.0, 2.0)
    return _solve_optimized_once(
        anchors, robot, n, start_speed, duration_guess, max_duration, left, right, arrival
    )

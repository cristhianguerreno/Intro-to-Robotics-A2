"""Unit tests of the models (run with:  python -m pytest -q)."""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import arm as A  # noqa: E402
import agv as V  # noqa: E402

rng = np.random.default_rng(0)
QS = [rng.uniform(A.Q_MIN, A.Q_MAX) for _ in range(50)]


@pytest.mark.parametrize("q", QS)
def test_fk_representations_agree(q):
    T = A.fk(q)
    assert np.allclose(T, A.fk_direct(q), atol=1e-12)
    assert A.is_rotation(T[:3, :3])


@pytest.mark.parametrize("q", QS)
def test_ik_roundtrip(q):
    x = A.task_x(q)
    sol = A.ik(x[:3], x[3], symmetry=1)
    assert sol is not None
    assert np.allclose(A.task_x(sol)[:3], x[:3], atol=1e-12)
    assert abs(A.wrap(A.task_x(sol)[3] - x[3])) < 1e-12


def test_unreachable_target_has_no_solution():
    assert A.ik(np.array([2.0, 0.0, 0.5]), 0.0) is None


@pytest.mark.parametrize("q", QS[:10])
def test_jacobian_matches_finite_differences(q):
    assert np.allclose(A.jacobian_task(q), A.jacobian_numeric(q), atol=1e-6)


@pytest.mark.parametrize("q", QS[:10])
def test_dynamics_properties(q):
    M, _, g = A.dynamics_closed_form(q, np.zeros(4), A.PAYLOAD)
    assert np.allclose(M, M.T) and np.all(np.linalg.eigvalsh(M) > 0)
    h = 1e-6
    g_num = [(A.potential_energy(q + h * e, A.PAYLOAD) - A.potential_energy(q - h * e, A.PAYLOAD)) / (2 * h)
             for e in np.eye(4)]
    assert np.allclose(g, g_num, atol=1e-5)


def test_inverse_forward_dynamics_consistent():
    q, qd, qdd = QS[0], np.array([0.5, 0.2, -0.1, 0.3]), np.array([1.0, -0.5, 0.3, 0.2])
    tau = A.inverse_dynamics(q, qd, qdd, A.PAYLOAD)
    assert np.allclose(A.forward_dynamics(q, qd, tau, A.PAYLOAD), qdd)


def test_quintic_boundary_conditions():
    s, sd, sdd = A.quintic(np.array([0.0, 2.0]), 2.0)
    assert np.allclose(s, [0, 1]) and np.allclose(sd, 0) and np.allclose(sdd, 0)


def test_cycle_respects_limits():
    c = A.plan_cycle(5)
    assert np.all(np.abs(c["qd"]).max(axis=0) <= A.QD_MAX + 1e-9)
    assert np.all(np.abs(c["qdd"]).max(axis=0) <= A.QDD_MAX + 1e-9)
    assert all(A.in_limits(q) for q in c["q"][::10])


def test_agv_wheel_inverse_kinematics():
    wr, wl = V.wheel_speeds(0.5, 0.4)
    v = V.WHEEL_R * (wr + wl) / 2
    w = V.WHEEL_R * (wr - wl) / V.TRACK_W
    assert np.isclose(v, 0.5) and np.isclose(w, 0.4)


def test_dock_pose_puts_box_on_pick_point():
    d = V.dock_pose()
    p_B = (A.T_inv(V.T_WB) @ np.r_[d[:2], 0, 1])[:2]
    assert np.allclose(p_B, A.PICK_CENTER[:2])


def test_distance_transform_path_reaches_goal():
    occ = V.grow_obstacles(V.make_map())
    D = V.distance_transform(occ, V.approach_pose()[:2])
    P = V.dt_path(D, V.START[:2])
    assert np.allclose(P[-1], V.approach_pose()[:2], atol=V.CELL)
    assert not any(occ[V.to_cell(p)] for p in P)

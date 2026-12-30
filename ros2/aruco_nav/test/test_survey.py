"""Survey checks, no robot:  python3 -m pytest test"""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..')]
from aruco_nav.planner import Planner                     # noqa: E402
from aruco_nav.survey_map import CamView, SurveyMap       # noqa: E402

IN = 25.4


def test_camera_view_matches_the_old_numbers():
    v = CamView(SurveyMap(1187, 2365))
    f = np.nonzero(v.mask.any(1))[0] * 10
    assert 150 <= f[0] <= 250 and 520 <= f[-1] <= 560       # ahead of the wheel centre, mm


def test_planner_goes_round_a_wall():
    m = SurveyMap(46.75 * IN, 93.12 * IN)
    m.hit[(m.Y > 35 * IN - 7) & (m.Y < 35 * IN + 7) & (m.X < 35 * IN)] = 50   # the y35 wall
    m.free[:] = 1
    p = Planner(m, CamView(m))
    todo = (m.Y > 62 * IN) & (m.Y < 70 * IN) & (m.X < 14 * IN)
    plan = p.next_view(m.walls(), m.known(), todo, (171.5, 184.2, 1))
    assert plan is not None and plan.time < 60
    assert any(q[0] > 35 * IN for q in plan.path)          # past the wall's end


def test_whole_survey_in_simulation():
    pytest.importorskip('cv2')
    import survey_sim as S
    # at half speed: 20 Dec 2026 it parked short of HOME at speed:=0.5
    r = S.simulate(S.World(S.TABLE), S.TAGS[1], seed=1, limit=250.0, v_fwd=80.0, v_side=42.5, v_rev=47.5,
                   plan_lag=2.0)     # and plans arriving 2 s late, as on the Pi
    assert r['found'] == 4 and r['hits'] == 0 and r['t_all'] < 150
    assert r['tag_err'] < 25 and r['home'] < 40
    assert r['unvisited'] == [] and len(r['legs']) >= 4      # stood on every tag (30 Dec)
    assert math.isfinite(r['gap'])


def test_camera_reads_a_tag_on_the_floor():
    cv2 = pytest.importorskip('cv2')
    from aruco_nav.camera import TagFinder
    from aruco_nav.survey_map import WIDE
    f = TagFinder(dict(WIDE, dictionary='DICT_4X4_50'))
    a = cv2.aruco
    tag = (a.generateImageMarker if hasattr(a, 'generateImageMarker') else a.drawMarker)(f.dict, 3, 600)
    h, w = WIDE['h'], WIDE['w']
    u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
    q = cv2.undistortPoints(np.stack([u.ravel(), v.ravel()], 1)[:, None, :], f.K, f.D).reshape(h, w, 2)
    d = np.concatenate([q, np.ones((h, w, 1))], 2) @ f.R.T
    s = np.where(d[..., 2] < -1e-3, -f.t[2] / np.minimum(d[..., 2], -1e-3), np.nan)
    a_, b_ = f.t[0] + s * d[..., 0] - 380.0, f.t[1] + s * d[..., 1] - 120.0   # tag 380 ahead, 120 left
    g = np.full((h, w), 40, np.uint8)
    g[(abs(a_) < 40) & (abs(b_) < 40)] = 225
    t = (abs(a_) < 25) & (abs(b_) < 25)
    g[t] = np.where(tag[((25 - a_[t]) * 12).astype(int).clip(0, 599), ((25 - b_[t]) * 12).astype(int).clip(0, 599)],
                    225, 25)
    got = f.tags(cv2.GaussianBlur(g, (5, 5), 0))
    assert len(got) == 1 and got[0][0] == 3
    assert math.hypot(got[0][1] - 380.0, got[0][2] - 120.0) < 5.0

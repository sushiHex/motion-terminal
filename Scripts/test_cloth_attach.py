"""cloth_attach: the attach line from the art's paint, and the attach / hang measures over recorded particles."""
import math

import pytest

import cloth_attach as ca
import cloth_repaint as cr

PELVIS = [0.0, 0.0, 100.0, 0.0, 0.0, 0.0, 1.0]
THIGH = {'bone': 'thigh_l', 'role': 'thigh_l', 'elements': [{
    'type': 'tapered', 'center': [0.0, 0.0, -20.0], 'rotation_xyzw': [0.0, 0.0, 0.0, 1.0], 'length_cm': 40.0,
    'radius_cm': 5.0, 'radius_end_cm': 5.0}]}


def _grid(y, cols, rows, top=0.0, dx=5.0, dz=8.0):
    """A panel at forward offset y: rows top-down, each `cols` particles dx apart, rows dz apart (pelvis frame)."""
    return [[(c - (cols - 1) / 2.0) * dx, y, top - r * dz] for r in range(rows) for c in range(cols)]


def _panels():
    front = _grid(20.0, 4, 5, top=-10.0)      # 20 particles: 0-3 the top row
    back = _grid(-25.0, 4, 5, top=15.0)       # 20 particles: 20-23 the top row
    md = [80.0] * 40
    for i in (0, 1, 2, 3):
        md[i] = 1.0                           # the front's top row held within 1 cm (Grux's tabs)
    md[9] = 0.0                               # a pinned seam particle lower down: held, but not the top edge
    for i in range(20, 28):
        md[i] = 0.0                           # the back: two pinned rows
    return front + back, md


def test_the_attach_line_is_each_panels_top_edge_of_held_particles():
    pts, md = _panels()
    assert [len(p) for p in ca.panels(pts)] == [20, 20]
    assert ca.attach_line(pts, md, [0.0, 0.0, 1.0]) == [0, 1, 2, 3, 20, 21, 22, 23]


def test_the_art_paint_undoes_the_repaint_record():
    prof = {'secondary': {'cloth_paint': {'assets': {'Flap': {'particles': {'1': [1.0, 15.0], '9': [0.0, 20.0]}}}}}}
    assert ca.art_paint('Flap', [80.0, 15.0, 3.0] + [80.0] * 6 + [20.0], prof)[1] == 1.0
    assert ca.art_paint('Flap', [80.0] * 9 + [20.0], prof)[9] == 0.0
    assert ca.art_paint('Other', [5.0], prof) == [5.0]


def _sample(k, local_pts, md, sim=None, pelvis=PELVIS, thigh=None):
    wp = [[p[0] + pelvis[0], p[1] + pelvis[1], p[2] + pelvis[2]] for p in local_pts]
    flat = [c for p in wp for c in p]
    a = {'name': 'Flap', 'xyz': flat, 'max_distance': md}
    if sim is not None:
        a['sim_xyz'] = [c for p in sim(wp) for c in p]
    tm = {'pelvis': pelvis, 'thigh_l': thigh or [50.0, 0.0, 100.0, 0.0, 0.0, 0.0, 1.0]}
    return {'k': k, 'dt': 1.0 / 30.0, 'tm': tm, 'cloth_state': {'assets': [a]}}


def test_a_pinned_attach_line_reads_no_slide_and_a_straight_hang_no_lift():
    pts, md = _panels()
    ss = [_sample(k, pts, md, sim=lambda wp: wp) for k in range(6)]
    rep = ca.report(ss, [THIGH], {})['Flap']
    assert rep['attach']['sim'] and rep['attach']['slide_cm']['max'] == 0.0
    assert rep['attach']['inside_frames'] == 0          # the thigh body is 50 cm off to the side
    assert len(rep['panels']) == 2
    for p in rep['panels']:
        assert abs(p['lift_cm']['max']) < 1e-6
        assert p['pendulum_deg']['max'] < 1e-6           # the attach line does not accelerate


def test_a_free_end_floating_up_reads_as_lift_and_a_slid_attach_as_slide():
    pts, md = _panels()

    def sim(wp):
        out = [list(p) for p in wp]
        out[0][0] += 3.0                                  # an attach particle 3 cm off its skinned spot
        for i in range(16, 20):                           # the front's bottom row floats 10 cm up
            out[i][2] += 10.0
        return out
    ss = [_sample(k, pts, md, sim=sim) for k in range(6)]
    rep = ca.report(ss, [THIGH], {})['Flap']
    assert rep['attach']['slide_cm']['max'] == pytest.approx(3.0)
    front = rep['panels'][0]
    assert front['free'] == 4 and front['lift_cm']['mean'] == pytest.approx(10.0, abs=0.01)


def test_an_attach_line_inside_a_body_counts_its_particle_frames():
    pts, md = _panels()
    # the thigh body's axis through the front's top row (z 90 world, the body hangs 0..-40 below its bone)
    # a 10 cm body: the four top particles (7.5 and 2.5 cm off its axis) 2.5 / 7.5 cm inside it
    thick = dict(THIGH, elements=[dict(THIGH['elements'][0], radius_cm=10.0, radius_end_cm=10.0)])
    thigh = [0.0, 20.0, 95.0, 0.0, 0.0, 0.0, 1.0]
    ss = [_sample(k, pts, md, thigh=thigh) for k in range(3)]
    rep = ca.report(ss, [thick], {})['Flap']
    assert not rep['attach']['sim'] and rep['attach']['slide_cm'] is None
    assert rep['attach']['inside_frames'] == 3 * 4 and rep['attach']['inside_by_body'] == {'thigh_l': 12}
    assert rep['attach']['clear_cm']['min'] == pytest.approx(-7.5)
    assert rep['panels'] == []                            # no simulation recorded: no hang


def test_a_pendulum_leans_against_the_attach_lines_acceleration():
    pts, md = _panels()
    # the pelvis accelerates along +Y at 200 cm/s^2; the cloth hangs straight down (no lean): off the pendulum by
    # atan(200 / g)
    frames = []
    for k in range(8):
        t = k / 30.0
        frames.append(_sample(k, pts, md, sim=lambda wp: wp, pelvis=[0.0, 100.0 * t * t, 100.0, 0.0, 0.0, 0.0, 1.0]))
    front = ca.report(frames, [THIGH], {})['Flap']['panels'][0]
    want = math.degrees(math.atan(200.0 / ca.GRAVITY_CM_S2))
    assert front['pendulum_deg']['mean'] == pytest.approx(want, abs=0.01)
    assert front['excess_deg']['mean'] == pytest.approx(want, abs=0.01)


def test_the_attach_plan_pins_only_what_is_not_kinematic_now():
    pts, md = _panels()
    lay = ca.layout([_sample(0, pts, md)], 'Flap', {})
    assert ca.plan_attach(lay, md) == {i: {'before': 1.0, 'after': 0.0} for i in (0, 1, 2, 3)}


def test_the_repaint_never_frees_the_attach_line_and_records_the_art_value():
    pts, md = _panels()
    # a thigh through the front's top row: without the attach line kept, the plan would free it
    thigh = {'bone': 'thigh_l', 'role': 'thigh_l', 'elements': [{
        'type': 'tapered', 'center': [0.0, 0.0, 0.0], 'rotation_xyzw': [0.0, 0.0, 0.0, 1.0], 'length_cm': 4.0,
        'radius_cm': 8.0, 'radius_end_cm': 8.0}]}
    ss = [_sample(0, pts, md, thigh=[0.0, 20.0, 90.0, 0.0, 0.0, 0.0, 1.0])]
    free = cr.plan([('walk', ss)], [thigh])
    assert set(free['Flap']) >= {0, 1, 2, 3}
    keep, pins = cr.attach_plan([('walk', ss)], {})
    assert keep == {'Flap': [0, 1, 2, 3, 20, 21, 22, 23]}
    kept = cr.plan([('walk', ss)], [thigh], keep=keep)
    assert not set(kept.get('Flap', {})) & {0, 1, 2, 3}
    assert set(pins['Flap']) == {0, 1, 2, 3} and all(p['after'] == 0.0 for p in pins['Flap'].values())
    # a run older than the last repaint: an attach particle kinematic in the run but freed since (the record's after)
    # is pinned again, judged on the paint as it is now
    md0 = list(md)
    md0[0] = 0.0
    prof = {'secondary': {'cloth_paint': {'assets': {'Flap': {'particles': {'0': [0.0, 15.0]}}}}}}
    _keep, again = cr.attach_plan([('walk', [_sample(0, pts, md0)])], prof)
    assert again['Flap'][0]['before'] == 15.0 and again['Flap'][0]['after'] == 0.0
    # merged over an older record: the art's value stays the 'before'; one painted back to the art leaves the record
    old = {'assets': {'Flap': {'particles': {'0': [1.0, 15.0], '9': [0.0, 20.0], '5': [80.0, 3.0]}}}, 'from': ['r9']}
    got = cr.merge_entry(old, {'Flap': {0: {'before': 15.0, 'after': 0.0}, 9: {'before': 20.0, 'after': 0.0}}},
                         ['r12'], 'why')
    assert got['assets'] == {'Flap': {'particles': {'0': [1.0, 0.0], '5': [80.0, 3.0]}}}
    assert got['from'] == ['r12', 'r9']

def _shift_free_ends(front_dy, back_dy):
    def sim(wp):
        out = [list(p) for p in wp]
        for i in range(16, 20):                           # the front's bottom row
            out[i][1] += front_dy
        for i in range(36, 40):                           # the back's bottom row
            out[i][1] += back_dy
        return out
    return sim


@pytest.mark.parametrize('front_dy, back_dy, front_sign, back_sign', [
    (10.0, -10.0, 1, 1),      # a splay: both away from the body
    (-10.0, -10.0, -1, 1),    # a trail (the body travelling +Y): the front drawn in, the back out
])
def test_the_lean_away_from_the_body_is_signed_per_panel(front_dy, back_dy, front_sign, back_sign):
    pts, md = _panels()
    ss = [_sample(k, pts, md, sim=_shift_free_ends(front_dy, back_dy)) for k in range(6)]
    front, back = ca.report(ss, [THIGH], {})['Flap']['panels']
    want = math.degrees(math.atan2(10.0, 32.0))           # 10 cm over the 32 cm from the top row to the bottom one
    assert front['out_deg']['mean'] == pytest.approx(front_sign * want, abs=0.01)
    assert back['out_deg']['mean'] == pytest.approx(back_sign * want, abs=0.01)
    assert front['out_rest_deg']['mean'] == pytest.approx(0.0, abs=1e-6)
    # unsigned, the two read the same either way
    assert front['lean_deg']['mean'] == pytest.approx(want, abs=0.01)
    assert any('away from the body' in line for line in ca.format_report('X', {'Flap': {
        'attach': ca.report(ss, [THIGH], {})['Flap']['attach'], 'panels': [front, back]}}))


def test_below_the_lowest_contact_a_draped_piece_hangs_down_and_reads_its_bend():
    pts, md = _panels()

    def sim(wp):
        out = [list(p) for p in wp]
        for i in range(4, 20):                            # the front's rows 1-4 held 4 cm out, hanging straight down
            out[i][1] += 4.0
        return out
    # a short body against the front's row 1 (z 82 world, now y 24): it touches that row and no other
    knob = {'bone': 'thigh_l', 'role': 'thigh_l', 'elements': [dict(THIGH['elements'][0], radius_cm=4.0,
                                                                     radius_end_cm=4.0, length_cm=2.0,
                                                                     center=[0.0, 0.0, 0.0])]}
    ss = [_sample(k, pts, md, sim=sim, thigh=[0.0, 28.0, 82.0, 0.0, 0.0, 0.0, 1.0]) for k in range(6)]
    front = ca.report(ss, [knob], {})['Flap']['panels'][0]
    assert front['below_frames'] == 6                                     # every frame touches
    assert front['below_deg']['mean'] == pytest.approx(0.0, abs=1e-6)       # straight down below the support
    assert front['bend_deg']['mean'] == pytest.approx(math.degrees(math.atan2(4.0, 8.0)), abs=0.005)


def test_the_hang_is_split_by_whether_the_piece_rests_on_a_body():
    # a body under the front piece's lower rows (z 70-78 world, y 20): every frame is a contact frame for that piece
    pts, md = _panels()
    leg = {'bone': 'thigh_l', 'role': 'thigh_l', 'elements': [dict(THIGH['elements'][0], radius_cm=3.0,
                                                                    radius_end_cm=3.0, length_cm=20.0,
                                                                    center=[0.0, 0.0, 0.0])]}
    ss = [_sample(k, pts, md, sim=lambda wp: wp, thigh=[0.0, 20.0, 76.0, 0.0, 0.0, 0.0, 1.0]) for k in range(6)]
    front = ca.report(ss, [leg], {})['Flap']['panels'][0]
    assert front['contact_frames'] > 0 and front['free_frames'] == 0 and front['contact_by_body'] == {'thigh_l': 4}
    assert front['free_speed_cm_s']['max'] == 0.0                     # it does not move against its skinned spot
    assert any('touching no body' in line for line in ca.format_report('X', ca.report(ss, [leg], {})))

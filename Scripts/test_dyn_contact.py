"""dyn_contact: the cloth penetration verdict passes only measured, shallow cloth on every pawn that simulates it."""
import dyn_contact as dc


def _m(max_cm, ok=True, bone='thigh_r'):
    return {'ok': ok, 'tested': 900, 'clear': 40, 'over_tol': int(max_cm > dc.TOL_CM), 'max_cm': max_cm,
            'worst': {'body_bone': bone}} if ok else {'ok': False, 'error': 'no cloth simulation data'}


def _frames(*per_frame):
    return [{'f': i, 'penetration': {'0': m}} for i, m in enumerate(per_frame)]


def test_shallow_measured_cloth_passes():
    ok, detail = dc.verdict(dc.summary(_frames(_m(0.1), _m(0.3), _m(0.0))), ['0'])
    assert ok and 'max 0.30' in detail


def test_the_raw_depth_is_kept_beside_the_added_and_the_gate_says_which_it_gates():
    # 10 cm skinned inside, 10 cm simulated inside: 0 added. The gate keeps its added measure (the stored baselines
    # were recorded on it) and names it; the raw depth is reported beside it, frame and vertex included
    deep = dict(_m(0.0), max_raw_cm=10.0, over_tol_raw=12, worst_raw={'body_bone': 'calf_l', 'vertex': 3})
    s = dc.summary(_frames(dict(_m(0.0), max_raw_cm=2.0, over_tol_raw=1), deep, dict(_m(0.0), max_raw_cm=0.1,
                                                                                       over_tol_raw=0)))['0']
    assert s['max_cm'] == 0.0 and s['raw']['max_cm'] == 10.0 and s['raw']['over_tol_frames'] == 2
    assert s['raw']['worst'] == {'body_bone': 'calf_l', 'vertex': 3, 'f': 1}
    ok, detail = dc.verdict({'0': s}, ['0'])
    assert ok and 'added over the skinned pose max 0.00' in detail
    assert 'raw (as seen, not gated) max 10.00 cm at frame 1, calf_l, 2 frames over' in detail
    assert dc.summary(_frames(_m(0.3)))['0']['raw'] is None            # a binary without raw depth: unmeasured


def test_cloth_deep_in_the_thigh_fails_and_says_where():
    ok, detail = dc.verdict(dc.summary(_frames(_m(0.1), _m(2.4), _m(0.2))), ['0'])
    assert not ok and 'max 2.40' in detail and 'frame 1, thigh_r' in detail


def test_frames_before_the_cloth_first_simulates_are_warming_and_later_failures_fail():
    ok, detail = dc.verdict(dc.summary(_frames(_m(0.0, ok=False), _m(0.1), _m(0.2))), ['0'])
    assert ok and '1 warming of 3' in detail
    assert not dc.verdict(dc.summary(_frames(_m(0.1), _m(0.0, ok=False))), ['0'])[0]
    assert not dc.verdict(dc.summary(_frames(_m(0.0, ok=False), _m(0.0, ok=False))), ['0'])[0]   # never simulated


def test_a_frame_that_tested_no_vertex_is_no_measurement():
    empty = dict(_m(0.0), tested=0)
    assert not dc.verdict(dc.summary(_frames(_m(0.1), empty)), ['0'])[0]
    assert not dc.verdict(dc.summary(_frames(empty, empty)), ['0'])[0]


def _sec(section, max_cm, asset='dress', tested=100, pinned=20, bone='thigh_r'):
    return {'section': section, 'asset': asset, 'tested': tested, 'pinned': pinned, 'clear': tested,
            'over_tol': int(max_cm > dc.TOL_CM), 'max_cm': max_cm, 'max_raw_cm': max_cm,
            'worst': {'body_bone': bone, 'asset': asset, 'section': section}}


def _with_sections(*secs):
    top = max(secs, key=lambda s: s['max_cm'])
    return dict(_m(top['max_cm']), tested=sum(s['tested'] for s in secs), pinned=sum(s['pinned'] for s in secs),
                over_tol=sum(s['over_tol'] for s in secs), worst=top['worst'], sections=list(secs))


def test_each_section_keeps_its_own_maximum_frames_over_and_worst_frame():
    s = dc.summary(_frames(
        _with_sections(_sec(3, 0.1), _sec(7, 0.4, 'cape', bone='calf_l')),
        _with_sections(_sec(3, 0.9), _sec(7, 0.1, 'cape')),
        _with_sections(_sec(3, 0.0), _sec(7, 0.3, 'cape', bone='calf_r'))))['0']
    assert s['max_cm'] == 0.9 and s['worst']['f'] == 1 and s['worst']['section'] == 3      # the headline: the maximum
    dress, cape = s['sections'][3], s['sections'][7]
    assert dress['max_cm'] == 0.9 and dress['worst']['f'] == 1 and dress['over_tol_frames'] == 1
    assert cape['max_cm'] == 0.4 and cape['worst']['f'] == 0 and cape['worst']['body_bone'] == 'calf_l'
    assert cape['over_tol_frames'] == 2 and cape['asset'] == 'cape' and cape['pinned'] == 20
    ok, detail = dc.verdict({'0': s}, ['0'])
    assert ok and 'section 7 cape: 0.40' in detail and 'section 3 dress: 0.90' in detail


def test_a_frame_that_tested_nothing_but_pinned_vertices_fails_with_its_own_message():
    allpinned = dict(_m(0.0), tested=0, pinned=300, sections=[_sec(3, 0.0, tested=0, pinned=300)])
    ok, detail = dc.verdict(dc.summary(_frames(_m(0.1), allpinned)), ['0'])
    assert not ok and '1 frames tested nothing (every cloth vertex pinned)' in detail and '0 failed' in detail
    ok, detail = dc.verdict(dc.summary(_frames(allpinned, allpinned)), ['0'])      # not excused as warming, either
    assert not ok and '2 frames tested nothing' in detail and '0 warming' in detail


def test_frames_from_an_older_binary_without_sections_still_summarise():
    s = dc.summary(_frames(_m(0.1), _m(0.3)))['0']
    assert s['sections'] == {} and s['max_cm'] == 0.3 and s['all_pinned'] == 0
    ok, detail = dc.verdict({'0': s}, ['0'])
    assert ok and '[' not in detail


def test_the_first_measured_frame_is_reported_alone_and_stays_in_the_headline():
    s = dc.summary(_frames(_m(0.0, ok=False), _m(3.1), _m(0.4), _m(0.2)))['0']
    assert s['warmup']['f'] == 1 and s['warmup']['max_cm'] == 3.1 and s['warming'] == 1
    assert s['max_cm'] == 3.1 and s['worst']['f'] == 1                         # not dropped from the headline
    assert dc.summary(_frames(_m(0.0, ok=False)))['0']['warmup'] is None


def test_a_simulating_pawn_left_unmeasured_fails():
    assert not dc.verdict(dc.summary(_frames(_m(0.1))), ['0', '1'])[0]
    assert not dc.verdict({}, ['0'])[0]
    assert dc.verdict({}, []) == (True, 'no cloth simulating')


def test_the_limit_is_the_cloths_own_thickness():
    cloth = [{'arm': 'on', 'collision': {'assets': {'a': {'thickness': 1.0}, 'b': {'thickness': 0.6}}}},
             {'arm': 'off'}]
    assert dc.thickness(cloth) == 0.6 and dc.thickness([{'arm': 'off'}]) == dc.MAX_CM
    s = dc.summary(_frames(_m(0.1), _m(0.8)))
    assert dc.verdict(s, ['0'], 1.0)[0] and not dc.verdict(s, ['0'], dc.thickness(cloth))[0]


def test_the_body_is_the_collision_limbs_and_never_a_chain():
    profile = {'roles': {'pelvis': 'pelvis', 'thigh_l': 'thigh_l', 'thigh_r': 'thigh_r', 'calf_l': 'calf_l',
                         'calf_r': 'calf_r', 'spine': ['spine_01'], 'foot_l': 'foot_l', 'foot_r': 'foot_r'}}
    assert dc.limbs(profile) == [('pelvis', 'spine_01'), ('thigh_l', 'calf_l'), ('thigh_r', 'calf_r'), ('calf_l', 'foot_l'),
                                 ('calf_r', 'foot_r')]
    parts = [{'bones': ['hair_01', 'hair_02']}, {'bones': ['breast_l']}, {'bones': ['hair_02']}]
    assert dc.excluded(parts) == ['breast_l', 'hair_01', 'hair_02']

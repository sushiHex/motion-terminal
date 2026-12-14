"""dense_link_radii on a small synthetic mesh, against hand-computed radii."""
import pytest

import dense_link_radii as dl

ID = [0.0, 0.0, 0.0, 1.0]
# a two-bone strand hanging down -z: h_01 at the origin, h_02 20 cm below, its tail's end 20 cm further
MESH = {'bones': ['h_01', 'h_02'], 'ref_cs': [[0.0, 0.0, 0.0] + ID, [0.0, 0.0, -20.0] + ID],
        'sections': [
            # h_01's own: 1..10 cm out from its link at mid-length; nearest rank 80 % of 10 is the 8th (index 7): 8 cm
            {'pos': [[float(d), 0.0, -10.0] for d in range(1, 11)], 'w': [{'h_01': 1.0}] * 10},
            # h_02's: 3 cm out (one of them blended, but h_02 carries most of its weight), and one past the tail's
            # end, 5 cm beyond it: the distance is to the segment, so 5
            {'pos': [[0.0, 3.0, -25.0], [0.0, -3.0, -30.0], [3.0, 0.0, -35.0], [0.0, 0.0, -45.0]],
             'w': [{'h_02': 1.0}, {'h_02': 0.7, 'h_01': 0.3}, {'h_02': 1.0}, {'h_02': 1.0}]}]}
FIT = {'chains': {'h_01': {'tails': [{'bone': 'h_02', 'end_cs': [0.0, 0.0, -40.0]}]}}}


def test_each_link_takes_the_80th_percentile_distance_of_its_bones_vertices_from_the_link():
    got = dl.measure(MESH, FIT, ['h_01', 'h_02'])
    assert [l['bone'] for l in got] == ['h_01', 'h_02']
    assert got[0]['radius_cm'] == pytest.approx(8.0) and got[0]['samples'] == 10
    # h_02: distances 3, 3, 3, 5; nearest rank 80 % of 4 is index round(2.4) = 2: 3 cm
    assert got[1]['radius_cm'] == pytest.approx(3.0) and got[1]['samples'] == 4


def test_a_chain_without_a_kept_tail_measures_its_bones_links_only():
    got = dl.measure(MESH, {'chains': {}}, ['h_01', 'h_02'])
    assert [l['bone'] for l in got] == ['h_01']

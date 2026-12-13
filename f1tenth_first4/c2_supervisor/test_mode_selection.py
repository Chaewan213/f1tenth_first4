from mode_selection import ModeSelection
from relay_core import Plan


def selector():
    return ModeSelection('AUTO', .3, .55, .30, 5)


def feed(selection, now, lane_score, gap_score, lane_ready=True, v4_ready=True, started=True):
    return selection.select(now, Plan(now, lane_score, True), Plan(now, gap_score, True),
                            lane_ready, v4_ready, started)


def test_gap_start_and_camera_handoff_require_a_usable_incoming_controller():
    selection = selector()
    assert selection.select(0.0, None, None, False, True, False) == 'GAP'
    for tick in range(7):
        assert feed(selection, tick * .05, .8, .0, started=False) == 'GAP'
    for tick in range(7):
        assert feed(selection, 1 + tick * .05, .8, .0, lane_ready=False) == 'GAP'
    for tick in range(4):
        assert feed(selection, 2 + tick * .05, .8, .0) == 'GAP'
    assert feed(selection, 2.2, .8, .0) == 'LANE'


def test_return_to_gap_counts_new_pairs_and_rejects_an_unusable_v4_command():
    selection = selector()
    for tick in range(5):
        assert feed(selection, tick * .05, .8, .0) == ('GAP' if tick < 4 else 'LANE')
    for tick in range(7):
        assert feed(selection, 1 + tick * .05, .2, .95, v4_ready=False) == 'LANE'
    lane = Plan(2.0, .20, True)
    gap = Plan(2.0, .95, True)
    for tick in range(5):
        assert selection.select(2 + tick * .05, lane, gap, True, True, True) == 'LANE'
    for tick in range(1, 5):
        assert feed(selection, 2.2 + tick * .05, .2, .95) == ('LANE' if tick < 4 else 'GAP')
    assert selection.select(2.5, None, None, False, True, True) == 'GAP'


def test_gap_to_lane_requires_fresh_corridor_and_camera_evidence():
    selection = selector()
    for tick in range(6):
        now = 1.0 + tick * .05
        assert selection.select(now, Plan(now, .8, True), Plan(0.0, .4, True),
                                True, True, True) == 'GAP'


def test_recorded_false_entry_pattern_keeps_gap_even_with_high_lane_score():
    selection = selector()
    for tick in range(20):
        assert feed(selection, tick * .05, .90, .50) == 'GAP'


def test_three_laps_switch_back_and_forth_with_one_side_clearance_check():
    selection = selector()
    for lap in range(3):
        now = lap * 2.
        for frame in range(5):
            assert feed(selection, now + frame * .05, .90, 0.) == ('LANE' if frame == 4 else 'GAP')
        for frame in range(5):
            assert feed(selection, now + .5 + frame * .05, .25, .50) == ('GAP' if frame == 4 else 'LANE')


def test_invalid_gap_with_zero_confidence_does_not_mean_open_space():
    selection = selector()
    for tick in range(10):
        now = 1.0 + tick * .05
        assert selection.select(now, Plan(now, .8, True), Plan(now, 0., False),
                                True, True, True) == 'GAP'

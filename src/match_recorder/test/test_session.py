"""Phase 4: match lifecycle, folders, rotation, statistics and report."""

from datetime import datetime
import json
import math

import pytest

from match_recorder.report import format_report, main as report_main, read_events
from match_recorder.session import (
    COMPLETED, IDLE, Lifecycle, LineLog, MARKER, MatchStats, NOT_STARTED, RUNNING, STOPPED_EARLY,
    TIMEOUT, clean_json, clean_tag, find_repo, folder_name, git_version, list_matches, next_index,
    rotate_matches, write_json_atomic,
)


def names(transitions):
    return [t[0] for t in transitions]


def test_full_match_records_from_arming_to_after_100_s():
    life = Lifecycle()
    assert names(life.update(0.0, True, False)) == ['start']
    assert names(life.update(10.0, True, True)) == ['match_start']
    assert life.update(94.0, True, True) == []
    assert life.update(95.0, True, False) == [('match_end', COMPLETED)]
    assert life.update(112.9, True, False) == []         # 10 + 100 + 3 = 113
    assert life.update(113.0, True, False) == [('stop', COMPLETED)]


def test_still_armed_after_a_match_does_not_start_a_new_folder():
    life = Lifecycle(tail_s=0.0, match_total_s=85.0)
    life.update(0.0, True, True)
    life.update(85.0, True, False)
    assert names(life.update(85.1, True, False)) == ['stop']
    assert life.update(90.0, True, False) == []
    assert life.update(91.0, False, False) == [] and life.state == IDLE
    assert names(life.update(92.0, True, False)) == ['start']


def test_early_stop_ends_after_the_tail():
    life = Lifecycle()
    life.update(0.0, True, True)
    assert life.update(20.0, True, False) == [('match_end', STOPPED_EARLY)]
    assert life.update(22.9, True, False) == []
    assert life.update(23.0, True, False) == [('stop', STOPPED_EARLY)]


def test_disarm_before_start_is_marked_not_started():
    life = Lifecycle()
    life.update(0.0, True, False)
    assert life.update(5.0, False, False) == [('stop', NOT_STARTED)]


def test_robot_left_armed_stops_recording():
    life = Lifecycle(max_recording_s=60.0)
    life.update(0.0, True, False)
    assert life.update(60.0, True, False) == [('stop', TIMEOUT)]


def test_sim_without_arming_records_from_match_start():
    life = Lifecycle()
    assert names(life.update(1.0, False, True)) == ['start', 'match_start']
    assert life.state == RUNNING


def test_new_match_during_tail_gets_its_own_folder():
    life = Lifecycle()
    life.update(0.0, True, True)
    life.update(90.0, True, False)
    assert names(life.update(95.0, True, True)) == ['stop', 'start', 'match_start']


def _match(root, name, status=COMPLETED):
    folder = root / name
    folder.mkdir()
    (folder / MARKER).touch()
    (folder / 'summary.json').write_text(json.dumps({'status': status}))
    return folder


def test_folder_names_and_index(tmp_path):
    when = datetime(2027, 5, 21, 14, 32, 8)
    assert folder_name(when, 'Blue', 7) == '2027-05-21_14-32-08_blue_m07'
    assert folder_name(when, '', 12, 'door y5!') == '2027-05-21_14-32-08_unknown_m12_door-y5'
    assert clean_tag('../../etc') == 'etc'
    assert next_index(tmp_path) == 1
    _match(tmp_path, '2027-05-21_14-32-08_blue_m07_door')
    assert next_index(tmp_path) == 8


def test_rotation_never_touches_unmarked_folders(tmp_path):
    keep = tmp_path / 'my_notes'
    keep.mkdir()
    old = _match(tmp_path, '2027-01-01_00-00-00_blue_m01')
    free = iter([0, 0, 100])
    removed = rotate_matches(tmp_path, 50, 0, free_bytes=lambda _p: next(free))
    assert removed == [old.name] and keep.is_dir() and not old.exists()


def test_rotation_keeps_the_newest_matches_and_drops_empty_armings_first(tmp_path):
    first = _match(tmp_path, '2027-01-01_00-00-00_blue_m01')
    empty = _match(tmp_path, '2027-01-02_00-00-00_blue_m02', NOT_STARTED)
    second = _match(tmp_path, '2027-01-03_00-00-00_blue_m03')
    third = _match(tmp_path, '2027-01-04_00-00-00_blue_m04')
    removed = rotate_matches(tmp_path, 50, 2, free_bytes=lambda _p: 0)
    assert removed == [empty.name, first.name]
    assert second.exists() and third.exists()


def test_rotation_does_nothing_with_enough_space(tmp_path):
    folder = _match(tmp_path, '2027-01-01_00-00-00_blue_m01')
    assert rotate_matches(tmp_path, 50, 0, free_bytes=lambda _p: 100) == [] and folder.exists()


def test_symlinked_folder_is_not_a_match(tmp_path):
    outside = tmp_path / 'outside'
    outside.mkdir()
    (outside / MARKER).touch()
    root = tmp_path / 'root'
    root.mkdir()
    (root / 'link').symlink_to(outside)
    assert list_matches(root) == []


def test_clean_json_removes_nan():
    assert clean_json({'a': math.nan, 'b': [math.inf, 1.5]}) == {'a': None, 'b': [None, 1.5]}


def test_line_log_writes_valid_json(tmp_path):
    log = LineLog(tmp_path / 'events.jsonl', lambda: 0.0)
    log.write_json({'x': math.nan, 'y': 1})
    log.close()
    log.write('ignored after close')
    assert json.loads((tmp_path / 'events.jsonl').read_text()) == {'x': None, 'y': 1}


def test_atomic_summary_replaces_the_file(tmp_path):
    path = tmp_path / 'summary.json'
    write_json_atomic(path, {'a': 1})
    write_json_atomic(path, {'a': math.nan})
    assert json.loads(path.read_text()) == {'a': None}
    assert list(tmp_path.iterdir()) == [path]


def test_stats_summarize_jobs_and_faults():
    stats = MatchStats()
    for outcome, duration in (('succeeded', 1.0), ('failed', 3.0)):
        stats.on_actuator_event({'kind': 'job_done', 'action': 'pick_side', 'duration_s': duration,
                                 'message': f'{outcome} (x)'})
    stats.on_actuator_event({'kind': 'step_failed', 'action': 'pick_side', 'step': 'check',
                             'message': 'empty: 0 mA', 't_match': 4.0})
    data = stats.to_dict()
    assert data['actions']['pick_side'] == {'runs': 2, 'outcomes': {'succeeded': 1, 'failed': 1},
                                            'mean_s': 2.0, 'max_s': 3.0}
    assert data['fault_count'] == 1 and data['faults'][0]['message'] == 'empty: 0 mA'


def test_report_survives_a_torn_last_line(tmp_path, capsys):
    folder = _match(tmp_path, '2027-01-01_00-00-00_blue_m01')
    (folder / 'events.jsonl').write_text(
        '{"t_match":1.5,"source":"actuators","kind":"step_failed","action":"pick_side",'
        '"step":"check","message":"empty: 0 mA"}\n{"t_match":2.0,"kind":')
    assert len(read_events(folder)) == 1
    text = format_report(folder, timeline=True)
    assert 'empty: 0 mA' in text and 'Timeline:' in text
    assert report_main(['--last', '--root', str(tmp_path), '--faults']) == 0
    assert 'pick_side' in capsys.readouterr().out
    assert report_main([str(tmp_path / 'missing')]) == 1


def test_interrupted_match_and_its_cut_bag_are_found(tmp_path):
    from match_recorder.session import bags_without_metadata, interrupted_matches
    done = _match(tmp_path, '2027-01-01_00-00-00_blue_m01')
    cut = _match(tmp_path, '2027-01-02_00-00-00_blue_m02', 'recording')
    for folder in (done, cut):
        (folder / 'bag').mkdir()
        (folder / 'bag' / 'bag_0.mcap').write_bytes(b'x')
    (done / 'bag' / 'metadata.yaml').write_text('x')
    assert interrupted_matches(tmp_path) == [cut]
    assert bags_without_metadata(cut) == [cut / 'bag'] and bags_without_metadata(done) == []


def test_find_repo_and_version_without_git(tmp_path):
    assert find_repo([tmp_path]) is None or (find_repo([tmp_path]) / '.git').exists()
    assert 'no git' in git_version(None)

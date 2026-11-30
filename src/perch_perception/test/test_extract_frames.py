"""Tests for training/extract_frames.py, which turns .bag clips into PNG frames and label batches.

Most tests use fake .bag files (a few bytes each, so their size and MD5 are real) and an open_bag
that returns an in-memory ListSource, so they need no camera and no pyrealsense2. The last test
replays a real synthetic .bag.
"""

import hashlib
import json
import zipfile
from pathlib import Path

import numpy as np
import pytest

# extract_frames writes PNGs with OpenCV, so the whole file is skipped without it.
cv2 = pytest.importorskip('cv2')

from fake_source import ListSource, make_frame  # noqa: E402
from perch_perception.training.dataset import (  # noqa: E402
    ClipRow, Dataset, DatasetError, frame_id)
from perch_perception.training.extract_frames import (  # noqa: E402
    extract_clip, extract_folder, main, pack_batches)


def numbered_frames(count):
    """Frames whose image is filled with the frame's index, so a PNG shows which frame it is."""
    return [make_frame(i / 30)._replace(image=np.full((2, 4), i, dtype=np.uint8))
            for i in range(count)]


def write_bag(folder, clip, content=None):
    """Write a fake .bag file. Only its bytes matter, for the size and MD5 in clips.csv."""
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f'{clip}.bag'
    path.write_bytes(content if content is not None else f'recording {clip}'.encode())
    return path


def write_details(folder, clip, **details):
    """Write the .json the recorder saves next to a clip's .bag."""
    path = folder / f'{clip}.json'
    path.write_text(json.dumps({'clip': clip, 'bad': False, **details}))
    return path


def open_fake_bags(frame_counts):
    """Return an open_bag that gives frame_counts[clip] numbered frames for each clip."""
    def open_bag(path):
        return ListSource(numbered_frames(frame_counts[path.stem]))
    return open_bag


def zip_names(path):
    with zipfile.ZipFile(path) as archive:
        return archive.namelist()


def test_every_tenth_frame_is_kept_starting_with_the_first(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')

    rows = extract_clip(dataset, ListSource(numbered_frames(25)), 'a', 'indoor', every=10)

    assert [row.frame_index for row in rows] == [0, 10, 20]
    assert [row.frame_id for row in rows] == ['a_000000', 'a_000010', 'a_000020']
    assert all(row.clip == 'a' and row.domain == 'indoor' and row.batch == '' for row in rows)
    assert rows[1].timestamp == pytest.approx(10 / 30)
    image = cv2.imread(str(dataset.image_path(frame_id('a', 10))), cv2.IMREAD_UNCHANGED)
    assert image.ndim == 2
    assert image.dtype == np.uint8
    assert (image == 10).all()


def test_extraction_records_clips_with_size_and_md5(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    content = b'the bytes of clip a'
    write_bag(tmp_path / 'bags', 'a', content)

    extract_folder(dataset, tmp_path / 'bags', 'indoor', open_bag=open_fake_bags({'a': 25}))

    assert dataset.read_clips() == [
        ClipRow('a', 'indoor', len(content), hashlib.md5(content).hexdigest())]
    assert [row.frame_id for row in dataset.read_frames()] == [
        'a_000000', 'a_000010', 'a_000020']


def test_a_second_run_extracts_only_new_clips(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    open_bag = open_fake_bags({'a': 25, 'b': 15})
    write_bag(folder, 'a')
    extract_folder(dataset, folder, 'indoor', open_bag=open_bag)
    first_batch = dataset.to_label_dir / 'batch_001.zip'
    first_batch_bytes = first_batch.read_bytes()

    write_bag(folder, 'b')
    summary = extract_folder(dataset, folder, 'indoor', open_bag=open_bag)

    assert summary.skipped == ['a']
    assert summary.extracted == ['b']
    assert summary.frames == 2
    assert summary.batches == [dataset.to_label_dir / 'batch_002.zip']
    assert first_batch.read_bytes() == first_batch_bytes
    batches = {row.frame_id: row.batch for row in dataset.read_frames()}
    assert batches == {
        'a_000000': 'batch_001', 'a_000010': 'batch_001', 'a_000020': 'batch_001',
        'b_000000': 'batch_002', 'b_000010': 'batch_002',
    }
    assert sorted(zip_names(summary.batches[0])) == ['b_000000.png', 'b_000010.png']


def test_a_clip_with_a_known_name_but_different_content_is_refused(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    open_bag = open_fake_bags({'a': 25})
    write_bag(folder, 'a', b'first recording')
    extract_folder(dataset, folder, 'indoor', open_bag=open_bag)
    frames_before = dataset.read_frames()

    write_bag(folder, 'a', b'a different recording with the same name')
    with pytest.raises(DatasetError, match='a.bag'):
        extract_folder(dataset, folder, 'indoor', open_bag=open_bag)

    assert dataset.read_frames() == frames_before
    assert len(dataset.read_clips()) == 1


def test_held_clips_are_written_to_splits_as_hold(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_bag(folder, 'b')

    extract_folder(dataset, folder, 'outdoor', hold=['b'],
                   open_bag=open_fake_bags({'a': 25, 'b': 25}))

    assert dataset.read_splits() == {'b': 'hold'}


def test_holding_a_clip_that_is_not_in_the_folder_is_an_error(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')

    with pytest.raises(DatasetError, match='missing'):
        extract_folder(dataset, folder, 'indoor', hold=['missing'],
                       open_bag=open_fake_bags({'a': 25}))

    assert dataset.read_frames() == []
    assert dataset.read_clips() == []


def test_holding_a_clip_that_was_already_extracted_is_an_error(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    open_bag = open_fake_bags({'a': 25, 'b': 25})
    write_bag(folder, 'a')
    extract_folder(dataset, folder, 'indoor', open_bag=open_bag)
    write_bag(folder, 'b')

    # The clip is not labeled, so it has no row in splits.csv yet: the message says add or change.
    with pytest.raises(DatasetError, match='Add or change its row in splits.csv'):
        extract_folder(dataset, folder, 'indoor', hold=['a'], open_bag=open_bag)

    assert dataset.read_splits() == {}
    assert [row.clip for row in dataset.read_clips()] == ['a']


def test_a_clip_marked_bad_is_not_extracted(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_bag(folder, 'b')
    write_details(folder, 'a', bad=True)

    summary = extract_folder(dataset, folder, 'outdoor',
                             open_bag=open_fake_bags({'a': 25, 'b': 25}))

    assert summary.bad == ['a']
    assert summary.extracted == ['b']
    assert [row.clip for row in dataset.read_clips()] == ['b']
    assert {row.clip for row in dataset.read_frames()} == {'b'}


def test_a_clip_marked_bad_after_it_was_extracted_is_reported_and_kept(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    open_bag = open_fake_bags({'a': 25})
    write_bag(folder, 'a')
    extract_folder(dataset, folder, 'outdoor', open_bag=open_bag)
    write_details(folder, 'a', bad=True)

    summary = extract_folder(dataset, folder, 'outdoor', open_bag=open_bag)

    assert summary.bad_extracted == ['a']
    assert [row.clip for row in dataset.read_clips()] == ['a']


def test_bad_clips_are_listed_by_main(tmp_path, capsys):
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_details(folder, 'a', bad=True)

    main([str(folder), '--domain', 'outdoor', '--dataset', str(tmp_path / 'dataset')])

    assert 'skipped 1 clips marked bad: a' in capsys.readouterr().out


@pytest.mark.parametrize('site, branch, group', [
    (' Big  Oak ', '7', 'big oak/7'),  # trimmed, spaces squeezed, lower case
    ('', 'B7', 'b7'),
    ('park', '', ''),  # a site alone names no branch
])
def test_the_branch_in_the_details_goes_into_clips_csv(tmp_path, site, branch, group):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_details(folder, 'a', domain='outdoor', site=site, branch=branch)

    extract_folder(dataset, folder, 'outdoor', open_bag=open_fake_bags({'a': 25}))

    assert dataset.read_clips()[0].group == group


def test_a_clip_without_details_has_no_branch(tmp_path):
    # Clips recorded before the recorder wrote a .json have only the .bag and .mp4.
    dataset = Dataset(tmp_path / 'dataset')
    write_bag(tmp_path / 'bags', 'a')

    extract_folder(dataset, tmp_path / 'bags', 'outdoor', open_bag=open_fake_bags({'a': 25}))

    assert dataset.read_clips()[0].group == ''


@pytest.mark.parametrize('text', ['{"bad": tru', '["not", "an", "object"]', '{"bad": "yes"}',
                                  '{"branch": 7}', '{"keep": [1]}', '{"keep": [2, 1]}',
                                  '{"keep": [-1, 2]}', '{"keep": "0-5"}', '{"keep": [true, 2]}'])
def test_a_details_file_that_cannot_be_read_is_an_error_naming_it(tmp_path, text):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    (folder / 'a.json').write_text(text)

    with pytest.raises(DatasetError, match='a.json'):
        extract_folder(dataset, folder, 'outdoor', open_bag=open_fake_bags({'a': 25}))

    assert dataset.read_clips() == []


def test_a_clip_recorded_for_the_other_domain_is_refused(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_details(folder, 'a', domain='indoor')

    with pytest.raises(DatasetError, match='indoor'):
        extract_folder(dataset, folder, 'outdoor', open_bag=open_fake_bags({'a': 25}))

    assert dataset.read_clips() == []


def test_holding_a_clip_marked_bad_is_an_error(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_details(folder, 'a', bad=True)

    with pytest.raises(DatasetError, match='marked bad'):
        extract_folder(dataset, folder, 'outdoor', hold=['a'],
                       open_bag=open_fake_bags({'a': 25}))


def test_holding_a_clip_whose_branch_already_has_another_split_is_an_error(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    open_bag = open_fake_bags({'a': 25, 'b': 25})
    write_bag(folder, 'a')
    write_details(folder, 'a', site='park', branch='7')
    extract_folder(dataset, folder, 'outdoor', open_bag=open_bag)
    dataset.write_splits({'a': 'train'})  # as an import would, once a is labeled
    write_bag(folder, 'b')
    write_details(folder, 'b', site='park', branch='7')

    with pytest.raises(DatasetError, match='park/7'):
        extract_folder(dataset, folder, 'outdoor', hold=['b'], open_bag=open_bag)

    assert [row.clip for row in dataset.read_clips()] == ['a']


def test_holding_one_clip_of_a_new_branch_is_allowed(tmp_path):
    # The branch's other clips join hold when their labels are imported.
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    for clip in ('a', 'b'):
        write_bag(folder, clip)
        write_details(folder, clip, site='park', branch='7')

    extract_folder(dataset, folder, 'outdoor', hold=['a'],
                   open_bag=open_fake_bags({'a': 25, 'b': 25}))

    assert dataset.read_splits() == {'a': 'hold'}


def frames_from(start_time, count):
    """Numbered frames at 30 fps whose timestamps start at start_time, as a camera's do."""
    return [frame._replace(timestamp=start_time + frame.timestamp)
            for frame in numbered_frames(count)]


def test_only_frames_inside_the_kept_range_are_extracted(tmp_path):
    # The range is in seconds from the clip's first frame, whatever the camera's clock says.
    dataset = Dataset(tmp_path / 'dataset')
    frames = ListSource(frames_from(1234.5, 25))

    rows = extract_clip(dataset, frames, 'a', 'outdoor', every=1, keep=[0.18, 0.52])

    assert [row.frame_index for row in rows] == list(range(6, 16))


def test_every_nth_frame_counts_from_the_start_of_the_clip_not_of_the_range(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')

    rows = extract_clip(dataset, ListSource(numbered_frames(25)), 'a', 'outdoor', every=5,
                        keep=[0.18, 0.52])

    assert [row.frame_index for row in rows] == [10, 15]


def test_reading_stops_after_the_kept_range(tmp_path):
    # The frames after the range are never read: an error there is never reached. (This does
    # not save a truncated .bag: librealsense refuses to open one at all.)
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_details(folder, 'a', keep=[0, 0.2])

    def ten_frames_then_an_error():
        yield from numbered_frames(10)
        raise RuntimeError('Frame didn\'t arrive within 1000')

    summary = extract_folder(dataset, folder, 'outdoor',
                             open_bag=lambda path: ListSource(ten_frames_then_an_error()))

    assert summary.extracted == ['a']
    assert [row.frame_index for row in dataset.read_frames()] == [0]


def test_a_frame_exactly_at_either_end_of_the_range_is_kept(tmp_path):
    # 5.1 - 5.0 is 0.0999... in floating point, which must still count as 0.1 s.
    dataset = Dataset(tmp_path / 'dataset')
    frames = [frame._replace(timestamp=5.0 + index / 10)
              for index, frame in enumerate(numbered_frames(6))]

    rows = extract_clip(dataset, ListSource(frames), 'a', 'outdoor', every=1, keep=[0.1, 0.3])

    assert [row.frame_index for row in rows] == [1, 2, 3]


def test_a_kept_range_with_no_extracted_frame_is_warned_about(tmp_path, capsys):
    # Every 10th frame of a 0.1 s range at 30 fps can be none at all.
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_details(folder, 'a', keep=[0.05, 0.2])

    main([str(folder), '--domain', 'outdoor', '--dataset', str(tmp_path / 'dataset')],
         open_bag=open_fake_bags({'a': 25}))

    assert 'warning: a gave no frames' in capsys.readouterr().out


def test_a_kept_range_that_gave_no_frames_is_tried_again_once_widened(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    open_bag = open_fake_bags({'a': 25})
    write_bag(folder, 'a')
    write_details(folder, 'a', keep=[0.05, 0.2])
    extract_folder(dataset, folder, 'outdoor', open_bag=open_bag)
    assert dataset.read_clips() == []  # no row, so the clip still counts as new

    write_details(folder, 'a', keep=[0, 0.5])
    summary = extract_folder(dataset, folder, 'outdoor', open_bag=open_bag)

    assert summary.extracted == ['a']
    assert [row.frame_index for row in dataset.read_frames()] == [0, 10]


def test_the_kept_range_goes_into_clips_csv(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_bag(folder, 'b')
    write_details(folder, 'a', keep=[0, 12.5])

    extract_folder(dataset, folder, 'outdoor', open_bag=open_fake_bags({'a': 25, 'b': 25}))

    assert [(row.clip, row.keep) for row in dataset.read_clips()] == [('a', '0-12.5'),
                                                                       ('b', '')]


def test_a_range_changed_after_extraction_is_reported(tmp_path, capsys):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_details(folder, 'a', keep=[0, 12.5])
    extract_folder(dataset, folder, 'outdoor', open_bag=open_fake_bags({'a': 25}))
    write_details(folder, 'a', keep=[2, 12.5])

    main([str(folder), '--domain', 'outdoor', '--dataset', str(dataset.root)])

    assert 'warning: the range to keep of a changed' in capsys.readouterr().out
    assert dataset.read_clips()[0].keep == '0-12.5'


def test_frames_near_either_end_of_the_clip_are_left_out(tmp_path):
    # 91 frames at 30 fps run from 0 to 3 s, whatever the camera's clock says. Frames exactly
    # 1 s from an end are kept.
    dataset = Dataset(tmp_path / 'dataset')

    rows = extract_clip(dataset, ListSource(frames_from(1234.5, 91)), 'a', 'indoor', every=10,
                        skip_ends=1.0)

    assert [row.frame_index for row in rows] == [30, 40, 50, 60]
    # No PNG is left behind for a frame that was held back and then dropped.
    assert sorted(path.name for path in dataset.images_dir.iterdir()) == [
        f'a_{index:06d}.png' for index in (30, 40, 50, 60)]
    image = cv2.imread(str(dataset.image_path(frame_id('a', 40))), cv2.IMREAD_UNCHANGED)
    assert (image == 40).all()


@pytest.mark.parametrize('keep, kept', [
    ([0, 2.9], [30, 40, 50, 60]),  # the range ends inside the last second, which still goes
    ([0, 1.5], [30, 40]),  # the range ends first
    ([1.5, 3], [50, 60]),  # the range starts last
])
def test_a_frame_must_pass_both_the_range_and_the_ends(tmp_path, keep, kept):
    dataset = Dataset(tmp_path / 'dataset')

    rows = extract_clip(dataset, ListSource(numbered_frames(91)), 'a', 'indoor', every=10,
                        keep=keep, skip_ends=1.0)

    assert [row.frame_index for row in rows] == kept


def test_the_end_of_a_clip_is_its_last_frame_not_its_last_sampled_frame(tmp_path):
    # 96 frames end at 95/30 s, so frame 60 is 35/30 s from the end and frame 70 is 25/30 s.
    dataset = Dataset(tmp_path / 'dataset')

    rows = extract_clip(dataset, ListSource(numbered_frames(96)), 'a', 'indoor', every=10,
                        skip_ends=1.0)

    assert rows[-1].frame_index == 60


def test_the_command_skips_a_second_at_each_end_by_default(tmp_path):
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    dataset = Dataset(tmp_path / 'dataset')

    main([str(folder), '--domain', 'indoor', '--dataset', str(dataset.root)],
         open_bag=open_fake_bags({'a': 91}))

    assert [row.frame_index for row in dataset.read_frames()] == [30, 40, 50, 60]
    assert dataset.read_clips()[0].skip_ends == 1.0


def test_skip_ends_0_keeps_the_whole_clip(tmp_path):
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    dataset = Dataset(tmp_path / 'dataset')

    main([str(folder), '--domain', 'indoor', '--dataset', str(dataset.root), '--skip-ends', '0'],
         open_bag=open_fake_bags({'a': 25}))

    assert [row.frame_index for row in dataset.read_frames()] == [0, 10, 20]


def test_a_clip_too_short_for_its_ends_is_not_added_and_is_tried_again(tmp_path, capsys):
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    dataset = Dataset(tmp_path / 'dataset')
    open_bag = open_fake_bags({'a': 45})  # 1.5 s
    command = [str(folder), '--domain', 'indoor', '--dataset', str(dataset.root)]

    main(command, open_bag=open_bag)

    assert 'warning: a gave no frames' in capsys.readouterr().out
    assert dataset.read_clips() == []
    assert dataset.read_frames() == []
    main([*command, '--skip-ends', '0.5'], open_bag=open_bag)
    assert [row.frame_index for row in dataset.read_frames()] == [20]


def test_a_changed_skip_ends_is_reported_for_clips_already_extracted(tmp_path, capsys):
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    dataset = Dataset(tmp_path / 'dataset')
    command = [str(folder), '--domain', 'indoor', '--dataset', str(dataset.root)]
    main(command, open_bag=open_fake_bags({'a': 91}))
    main(command)
    assert 'warning' not in capsys.readouterr().out

    main([*command, '--skip-ends', '0.5'])

    assert 'warning: 1 clips were extracted earlier with a --skip-ends other than 0.5' in (
        capsys.readouterr().out)
    assert dataset.read_clips()[0].skip_ends == 1.0


@pytest.mark.parametrize('skip_ends', [-1.0, float('nan'), float('inf')])
def test_a_skip_ends_that_is_not_0_or_more_seconds_is_refused(tmp_path, skip_ends):
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')

    with pytest.raises(DatasetError, match='skip_ends'):
        extract_folder(Dataset(tmp_path / 'dataset'), folder, 'indoor', skip_ends=skip_ends,
                       open_bag=open_fake_bags({'a': 25}))


def test_a_bag_that_fails_partway_leaves_earlier_clips_and_no_rows_for_itself(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    write_bag(folder, 'a')
    write_bag(folder, 'b')

    def five_frames_then_an_error():
        yield from numbered_frames(5)
        raise RuntimeError('Frame didn\'t arrive within 1000')

    def open_bag(path):
        if path.stem == 'b':
            return ListSource(five_frames_then_an_error())
        return ListSource(numbered_frames(25))

    with pytest.raises(DatasetError, match='b.bag'):
        extract_folder(dataset, folder, 'indoor', open_bag=open_bag)

    assert {row.clip for row in dataset.read_frames()} == {'a'}
    assert [row.clip for row in dataset.read_clips()] == ['a']


def test_a_clip_left_in_the_manifest_by_a_crash_is_extracted_again_without_duplicates(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    open_bag = open_fake_bags({'a': 25, 'b': 25})
    write_bag(folder, 'a')
    extract_folder(dataset, folder, 'indoor', open_bag=open_bag)
    # A crash between writing manifest.csv and clips.csv leaves b's frames with no clips.csv row.
    write_bag(folder, 'b')
    rows = extract_clip(dataset, open_bag(folder / 'b.bag'), 'b', 'indoor', every=10)
    dataset.write_frames(dataset.read_frames() + rows)

    extract_folder(dataset, folder, 'indoor', open_bag=open_bag)

    assert [row.frame_id for row in dataset.read_frames() if row.clip == 'b'] == [
        frame_id('b', 0), frame_id('b', 10), frame_id('b', 20)]
    assert [row.clip for row in dataset.read_clips()] == ['a', 'b']


def test_batches_hold_at_most_batch_size_frames(tmp_path):
    dataset = Dataset(tmp_path / 'dataset')
    rows = extract_clip(dataset, ListSource(numbered_frames(250)), 'a', 'indoor', every=1)
    dataset.write_frames(rows)

    batches = pack_batches(dataset, batch_size=100)

    assert [path.name for path in batches] == [
        'batch_001.zip', 'batch_002.zip', 'batch_003.zip']
    assert [len(zip_names(path)) for path in batches] == [100, 100, 50]
    # The PNGs sit at the top of each zip, with no folders, named after their frame.
    assert zip_names(batches[0])[0] == 'a_000000.png'
    assert all('/' not in name for path in batches for name in zip_names(path))
    assert [row.batch for row in dataset.read_frames()] == (
        ['batch_001'] * 100 + ['batch_002'] * 100 + ['batch_003'] * 50)


def test_extracting_the_synthetic_bag_end_to_end(tmp_path):
    pytest.importorskip('pyrealsense2')
    import synthetic_bag

    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    folder.mkdir()
    synthetic_bag.write_synthetic_bag(folder / 'synthetic.bag')

    summary = extract_folder(dataset, folder, 'indoor', every=10)

    assert summary.extracted == ['synthetic']
    assert summary.frames == synthetic_bag.FRAME_COUNT // 10
    assert [row.frame_index for row in dataset.read_frames()] == [0, 10, 20, 30]
    image = cv2.imread(str(dataset.image_path(frame_id('synthetic', 10))), cv2.IMREAD_UNCHANGED)
    assert image.shape == (synthetic_bag.HEIGHT, synthetic_bag.WIDTH)
    assert (image == 10).all()
    assert summary.batches == [dataset.to_label_dir / 'batch_001.zip']


def test_the_ends_of_the_synthetic_bag_are_left_out(tmp_path):
    # A real .bag's timestamps: 40 frames at 30 fps, so frames 9 to 30 are 0.3 s from both ends.
    pytest.importorskip('pyrealsense2')
    import synthetic_bag

    dataset = Dataset(tmp_path / 'dataset')
    folder = tmp_path / 'bags'
    folder.mkdir()
    synthetic_bag.write_synthetic_bag(folder / 'synthetic.bag')

    extract_folder(dataset, folder, 'indoor', every=10, skip_ends=0.3)

    assert [row.frame_index for row in dataset.read_frames()] == [10, 20, 30]
    image = cv2.imread(str(dataset.image_path(frame_id('synthetic', 30))), cv2.IMREAD_UNCHANGED)
    assert (image == 30).all()  # held back while later frames were read, and still its own


def test_the_details_the_recorder_writes_are_read_by_extraction(tmp_path):
    # Pins the .json format the two sides share: the recorder writes it, extraction reads it.
    from datetime import datetime

    from perch_perception.data_collection import record

    class Camera(ListSource):
        fps = 10

    def open_camera(record_to):
        if record_to is not None:
            write_bag(tmp_path / 'bags', Path(record_to).stem)  # stands in for librealsense
        return Camera([make_frame(0.0, shape=(48, 64))])

    folder = tmp_path / 'bags'
    recorder = record.Recorder(open_camera, folder, tmp_path / 'next_clip_id',
                               clock=lambda: datetime(2026, 10, 23, 14, 2, 11), domain='outdoor')
    for branch in ('7', '8'):
        recorder.start({'branch': branch})
        recorder.run_session()
    recorder.mark_last_clip_bad(True)
    dataset = Dataset(tmp_path / 'dataset')

    summary = extract_folder(dataset, folder, 'outdoor',
                             open_bag=lambda path: ListSource(numbered_frames(25)))

    assert summary.extracted == ['0001_2026-10-23T14-02-11_branch-7']
    assert summary.bad == ['0002_2026-10-23T14-02-11_branch-8']
    assert dataset.read_clips()[0].group == '7'

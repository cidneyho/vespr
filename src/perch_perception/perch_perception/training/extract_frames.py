"""Extract frames from recorded .bag clips and pack the new ones into batches for labeling.

    python -m perch_perception.training.extract_frames --domain outdoor ~/vespr_recordings/outdoor

Every .bag in the folder whose clip is not in the dataset yet is replayed, and every Nth frame
(default 10, about 3 frames per second at 30 fps) is saved as a lossless 8-bit PNG of the left
infrared image. The first and last second of each clip (--skip-ends) are left out. Clips already
extracted are skipped, so the same folder can be run again as more clips arrive. At the end, the
frames not yet in a batch are zipped into to_label/batch_<nnn>.zip, ready to upload to the
labeling tool.

The recorder saves a .json next to each .bag. A clip it marks bad is not extracted, and the
branch it names goes into clips.csv, so every clip of a branch gets the same split. The branch is
its branch field, after its site field if it has one, as clips from before 2026-10-29 do. A clip
trimmed with data_collection.trim has "keep": [start, end] in its .json, and only its frames in
that range are extracted.

pyrealsense2 is imported only when a real .bag is opened, so this module imports without it.
"""

import argparse
import json
import math
import sys
import zipfile
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import cv2

from perch_perception.training.dataset import (
    DEFAULT_DATASET,
    DOMAINS,
    ClipRow,
    Dataset,
    DatasetError,
    FrameRow,
    check_splits,
    file_md5,
    frame_id,
    group_split,
    split_group,
)


DEFAULT_SKIP_ENDS = 1.0  # seconds the command leaves out at each end of every clip
TIME_SLACK = 1e-6  # seconds; 5.1 - 5.0 is 0.0999... in floating point, which must count as 0.1


@dataclass
class ExtractSummary:
    """What one extract_folder run did."""

    extracted: list  # clip names extracted this run
    skipped: list  # clip names already in the dataset
    frames: int  # frames written this run
    batches: list  # paths of the batch zips written this run
    bad: list  # clip names marked bad in their .json, so not extracted
    bad_extracted: list  # clip names marked bad, but extracted before they were marked
    keep_changed: list  # clip names whose range to keep changed after they were extracted
    no_frames: list  # clip names that gave no frame, so they were not added
    skip_ends_changed: list  # clip names extracted earlier with a different skip_ends


def open_bag_source(path):
    """Open a .bag for replay. The default open_bag of extract_folder."""
    # Imported here, not at the top, so this module works on a machine without pyrealsense2.
    from perch_perception.realsense_source import BagSource

    return BagSource(path)


def read_details(bag_path):
    """Return the details the recorder saved for a clip, from <clip>.json beside its .bag.

    A clip recorded before the recorder wrote details has no .json, and gets {}. Raises
    DatasetError naming the file if it is not a JSON object, if bad is not true or false, if
    domain, site or branch is not text, or if keep is not [start, end] with 0 <= start < end.
    """
    path = bag_path.with_suffix('.json')
    if not path.exists():
        return {}
    try:
        details = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError) as error:  # a JSON syntax error is a ValueError
        raise DatasetError(f'{path} cannot be read: {error}') from None
    if not isinstance(details, dict):
        raise DatasetError(f'{path} must hold a JSON object, the clip\'s details')
    if not isinstance(details.get('bad', False), bool):
        raise DatasetError(f'{path}: bad must be true or false')
    for field in ('domain', 'site', 'branch'):
        value = details.get(field)
        if value is not None and not isinstance(value, str):
            raise DatasetError(f'{path}: {field} must be text')
    keep = details.get('keep')
    if keep is not None and not _is_range(keep):
        raise DatasetError(f'{path}: keep must be [start, end] in seconds, with '
                           f'0 <= start < end, not {keep!r}')
    return details


def _is_range(keep):
    """Return True if keep is [start, end]: two numbers, not true or false, 0 <= start < end."""
    return (isinstance(keep, list) and len(keep) == 2
            and all(isinstance(value, (int, float)) and not isinstance(value, bool)
                    and math.isfinite(value) for value in keep)
            and 0 <= keep[0] < keep[1])


def format_keep(keep):
    """Return a range to keep as clips.csv stores it, such as '0-12.5', or '' for none."""
    return '' if keep is None else f'{keep[0]:g}-{keep[1]:g}'


def branch_group(details):
    """Return the branch a clip shows, as clips.csv stores it: 'site/branch', or '' for none.

    Only clips from before 2026-10-29 have a site; the recorder no longer writes one. Without a
    site it is the branch alone, and without a branch it is '' whatever the site, because a site
    holds many branches. Spaces are trimmed and squeezed and letters made lower case, so 'Oak 7 '
    typed once and 'oak 7' typed later are the same branch.
    """
    site, branch = (' '.join((details.get(field) or '').split()).lower()
                    for field in ('site', 'branch'))
    if not branch:
        return ''
    return f'{site}/{branch}' if site else branch


def extract_clip(dataset, frames, clip, domain, every, keep=None, skip_ends=0.0):
    """Save every Nth frame of a clip as a PNG and return their FrameRows, not yet batched.

    Frames are counted from 0 in the order they arrive, and a frame is kept when its index is a
    multiple of every, so the clip's first frame is kept unless a range leaves it out. keep,
    [start, end] in seconds from the clip's first frame, keeps only the frames in that range,
    ends included, and reading stops soon after its end. skip_ends leaves out the frames less than
    that many seconds from the clip's first or last frame; a frame must pass both rules. Nothing
    is written to the CSV files.
    """
    dataset.images_dir.mkdir(parents=True, exist_ok=True)
    rows = []
    first_timestamp = None
    # Where the clip ends is only known once it has been read, so a frame waits here until one
    # at least skip_ends later proves it is not in the last skip_ends seconds. Frames still
    # waiting when the clip ends are in them, and are dropped.
    waiting = deque()  # (index, frame), oldest first
    for index, frame in enumerate(frames):
        if first_timestamp is None:
            first_timestamp = frame.timestamp
        since_start = frame.timestamp - first_timestamp
        past_range = keep is not None and since_start > keep[1] + TIME_SLACK
        before_range = keep is not None and since_start < keep[0] - TIME_SLACK
        # index is counted from the clip's first frame, not the range's, so frame ids stay the
        # same whatever is left out.
        if (index % every == 0 and not past_range and not before_range
                and since_start >= skip_ends - TIME_SLACK):
            waiting.append((index, frame))
        while waiting and frame.timestamp - waiting[0][1].timestamp >= skip_ends - TIME_SLACK:
            rows.append(_save_frame(dataset, clip, domain, *waiting.popleft()))
        if past_range and not waiting:
            break
    return rows


def _save_frame(dataset, clip, domain, index, frame):
    """Save one frame's image as a PNG and return its FrameRow, not yet batched."""
    name = frame_id(clip, index)
    path = dataset.image_path(name)
    # PNG is lossless, and a 2-D uint8 image is written as 8-bit grayscale.
    if not cv2.imwrite(str(path), frame.image):
        raise DatasetError(f'could not write {path}')
    return FrameRow(name, clip, domain, index, frame.timestamp, '')


def _batch_number(batch):
    """Return the number in a batch name, for example 3 for 'batch_003'."""
    return int(batch.removeprefix('batch_'))


def pack_batches(dataset, batch_size=100):
    """Zip the frames that are in no batch yet into to_label/batch_<nnn>.zip. Return the paths.

    Frames are packed in manifest order, at most batch_size per zip, with the PNGs at the top of
    the zip and no folders. Numbering carries on from the highest batch in the manifest. Each
    packed frame's batch column is then set to its batch name.
    """
    rows = dataset.read_frames()
    unbatched = [index for index, row in enumerate(rows) if row.batch == '']
    numbers = [_batch_number(row.batch) for row in rows if row.batch != '']
    next_number = max(numbers, default=0) + 1

    dataset.to_label_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    # Take the unbatched frames batch_size at a time; the last batch holds what is left.
    for start in range(0, len(unbatched), batch_size):
        batch = f'batch_{next_number:03d}'
        next_number += 1
        path = dataset.to_label_dir / f'{batch}.zip'
        with zipfile.ZipFile(path, 'w') as archive:
            for index in unbatched[start:start + batch_size]:
                image = dataset.image_path(rows[index].frame_id)
                archive.write(image, arcname=image.name)
                rows[index] = replace(rows[index], batch=batch)
        paths.append(path)

    # The manifest is written once, after every zip exists, so a crash while zipping leaves
    # the frames unbatched and the next run packs them again.
    dataset.write_frames(rows)
    return paths


def extract_folder(dataset, folder, domain, every=10, hold=(), batch_size=100, open_bag=None,
                   skip_ends=0.0):
    """Extract every new .bag clip in a folder, then pack the new frames into batches.

    The clip name is the .bag file's name without .bag. A clip marked bad in its .json is
    skipped. A clip already in clips.csv with the same MD5 is skipped; one with the same name but
    a different MD5 is refused, and so is one whose .json names the other domain. Clips named in
    hold are written to splits.csv as hold; each must be a new clip in the folder, not marked
    bad, and its branch must have no other split already. skip_ends is the seconds to leave out at
    each end of every new clip: nothing here, DEFAULT_SKIP_ENDS from the command line.

    Every check runs before anything is extracted. Then each clip's rows are written only after
    the clip has been read to the end, so a clip that fails partway leaves no rows and the next
    run tries it again. open_bag(path) returns a FrameSource to use in a with block.
    """
    if open_bag is None:
        open_bag = open_bag_source
    folder = Path(folder).expanduser()
    hold = list(hold)  # read more than once below
    if domain not in DOMAINS:
        raise DatasetError(f'domain {domain!r} is not one of {", ".join(DOMAINS)}')
    if every < 1 or batch_size < 1:
        raise DatasetError('every and batch_size must be at least 1')
    if not (math.isfinite(skip_ends) and skip_ends >= 0):
        raise DatasetError(f'skip_ends must be 0 seconds or more, not {skip_ends:g}')
    if not folder.is_dir():
        raise DatasetError(f'{folder} is not a folder')
    check_splits(dataset)

    # Sort out which clips are new and which were extracted before.
    known = {row.clip: row for row in dataset.read_clips()}
    new_clips = []  # (clip, path, ClipRow) for each clip to extract
    keeps = {}  # {clip: [start, end]} for the new clips that keep only part of themselves
    skipped = []
    bad = []
    bad_extracted = []
    keep_changed = []
    no_frames = []
    skip_ends_changed = []
    for path in sorted(folder.glob('*.bag')):
        clip = path.stem
        details = read_details(path)
        if details.get('bad', False):
            (bad_extracted if clip in known else bad).append(clip)
            continue
        recorded_domain = details.get('domain')
        if recorded_domain is not None and recorded_domain != domain:
            raise DatasetError(
                f'{path.name} was recorded as {recorded_domain}, its .json says, but --domain '
                f'is {domain}. Extract it from the folder of its own domain.')
        md5 = file_md5(path)
        keep = details.get('keep')
        if clip not in known:
            new_clips.append((clip, path, ClipRow(clip, domain, path.stat().st_size, md5,
                                                  branch_group(details), format_keep(keep),
                                                  skip_ends)))
            if keep is not None:
                keeps[clip] = keep
        elif known[clip].md5 == md5:
            skipped.append(clip)
            if format_keep(keep) != known[clip].keep:
                keep_changed.append(clip)
            if skip_ends != known[clip].skip_ends:
                skip_ends_changed.append(clip)
        else:
            raise DatasetError(
                f'{path.name} has the name of clip {clip}, which was already extracted, but '
                'different content. Rename the file if it is a different recording.')

    new_names = [clip for clip, _, _ in new_clips]
    for clip in hold:
        if clip in bad or clip in bad_extracted:
            raise DatasetError(f'--hold names clip {clip}, but it is marked bad in its .json')
        if clip in skipped:
            raise DatasetError(
                f'clip {clip} was already extracted, so --hold cannot mark it. '
                'Add or change its row in splits.csv by hand instead.')
        if clip not in new_names:
            raise DatasetError(f'--hold names clip {clip}, but there is no {clip}.bag in {folder}')
    # A held clip's branch must not have clips in another split already: hold every clip of a
    # branch, or none. Its new clips join hold when their labels are imported.
    splits = dataset.read_splits()
    all_clips = {**known, **{clip: row for clip, _, row in new_clips}}
    for clip in hold:
        existing = group_split(clip, splits, all_clips)
        if existing not in (None, 'hold'):
            raise DatasetError(
                f'--hold names clip {clip} of branch {split_group(all_clips[clip])}, but other '
                f'clips of that branch are already {existing}. Hold every clip of a branch or '
                'none: change their rows in splits.csv by hand instead.')

    frame_count = 0
    for clip, path, clip_row in new_clips:
        print(f'extracting {path.name}')
        try:
            with open_bag(path) as source:
                rows = extract_clip(dataset, source, clip, domain, every, keeps.get(clip),
                                    skip_ends)
        except Exception as error:
            raise DatasetError(f'{path.name} could not be read to the end: {error}') from error

        # The clip has been read to the end, so its rows are written now: frames, then the clip,
        # then its hold split, because splits.csv may only name clips that are in clips.csv.
        # Any frames of this clip already in the manifest are dropped first: a crash between
        # writing the frames and the clip leaves them behind, and a retry must not add them twice.
        if (clip in keeps or skip_ends > 0) and not rows:
            # No row is written, so the clip stays new and is tried again once its range is
            # widened, or --every or --skip-ends lowered.
            no_frames.append(clip)
            continue
        kept = [row for row in dataset.read_frames() if row.clip != clip]
        dataset.write_frames(kept + rows)
        dataset.write_clips(dataset.read_clips() + [clip_row])
        if clip in hold:
            splits = dataset.read_splits()
            splits[clip] = 'hold'
            dataset.write_splits(splits)
        frame_count += len(rows)

    batches = pack_batches(dataset, batch_size)
    extracted = [clip for clip in new_names if clip not in no_frames]
    return ExtractSummary(extracted, skipped, frame_count, batches, bad, bad_extracted,
                          keep_changed, no_frames, skip_ends_changed)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('folder', type=Path, help='folder of recorded .bag clips')
    parser.add_argument('--domain', required=True, choices=DOMAINS,
                        help='where every clip in the folder was recorded')
    parser.add_argument('--dataset', type=Path, default=DEFAULT_DATASET,
                        help=f'dataset folder (default {DEFAULT_DATASET})')
    parser.add_argument('--every', type=int, default=10,
                        help='keep every Nth frame (default 10)')
    parser.add_argument('--skip-ends', type=float, default=DEFAULT_SKIP_ENDS, metavar='SECONDS',
                        help='leave out this much of each end of every clip '
                             f'(default {DEFAULT_SKIP_ENDS:g}; 0 for nothing)')
    parser.add_argument('--hold', action='append', default=[], metavar='CLIP',
                        help='mark this new clip hold in splits.csv; repeat for more clips')
    parser.add_argument('--batch-size', type=int, default=100,
                        help='most frames per labeling batch (default 100)')
    return parser.parse_args(argv)


def main(argv=None, open_bag=None):
    """Run the command. open_bag stands in for opening a real .bag, as in extract_folder."""
    args = parse_args(argv)
    dataset = Dataset(args.dataset)
    try:
        summary = extract_folder(dataset, args.folder, args.domain, args.every, args.hold,
                                 args.batch_size, open_bag, args.skip_ends)
    except DatasetError as error:
        print(f'error: {error}', file=sys.stderr)
        return 1

    print(f'extracted {len(summary.extracted)} clips, {summary.frames} frames: '
          f'{", ".join(summary.extracted) or "none"}')
    print(f'skipped {len(summary.skipped)} clips already extracted')
    if summary.bad:
        print(f'skipped {len(summary.bad)} clips marked bad: {", ".join(summary.bad)}')
    for clip in summary.bad_extracted:
        print(f'warning: {clip} is marked bad, but it was extracted before it was marked, so its '
              'frames are still in the dataset. Nothing removes them by itself.')
    for clip in summary.no_frames:
        print(f'warning: {clip} gave no frames, so it was not added: what is left of it after '
              f'leaving out {args.skip_ends:g} s at each end, and everything outside its range to '
              f'keep if it has one, holds no frame that is one in {args.every}. Widen the range '
              'with trim, or lower --skip-ends or --every.')
    for clip in summary.keep_changed:
        print(f'warning: the range to keep of {clip} changed after it was extracted, so its '
              'frames in the dataset are still those of the old range. Nothing changes them by '
              'itself.')
    if summary.skip_ends_changed:
        print(f'warning: {len(summary.skip_ends_changed)} clips were extracted earlier with a '
              f'--skip-ends other than {args.skip_ends:g}, and keep the frames they have: '
              f'{", ".join(summary.skip_ends_changed)}')
    for path in summary.batches:
        print(f'to label: {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

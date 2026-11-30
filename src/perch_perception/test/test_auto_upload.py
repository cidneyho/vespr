"""Tests for auto_upload.py, which uploads clips as the recorder saves them.

FakeRclone (fake_rclone.py) stands in for rclone, so nothing leaves the machine.
"""

import os

from fake_rclone import FakeRclone
from perch_perception.data_collection.auto_upload import AutoUploader
from perch_perception.data_collection.clip_storage import RcloneError

REMOTE = 'vespr-drive:VESPR Recordings/Indoors'
CLIP = '2026-10-28T11-18-37'
LATER = '2026-10-28T11-25-02'


def write_clip(folder, name):
    """Write a just-finished clip: modified now, as the recorder leaves it."""
    (folder / (name + '.bag')).write_bytes(b'bag ' + name.encode())
    (folder / (name + '.mp4')).write_bytes(b'mp4')


def upload(folder, rclone, *names, delete_after=True):
    """Save names one after another, as the recorder would, and wait for the uploads."""
    uploader = AutoUploader(folder, REMOTE, rclone, delete_after=delete_after)
    for name in names:
        write_clip(folder, name)
        uploader.clip_saved(name)
    uploader.wait()
    return uploader


def is_local(folder, name):
    return (folder / (name + '.bag')).exists()


def test_the_newest_clip_is_held_back_so_it_can_still_be_marked_bad(tmp_path):
    rclone = FakeRclone(REMOTE)

    uploader = upload(tmp_path, rclone, CLIP)

    assert rclone.files == {}
    assert is_local(tmp_path, CLIP)
    assert uploader.status() == f'{CLIP} uploads when the next clip starts'
    assert uploader.unsent() == [CLIP]


def test_the_next_clip_sends_the_one_before_and_deletes_it_here(tmp_path):
    rclone = FakeRclone(REMOTE)

    uploader = upload(tmp_path, rclone, CLIP, LATER)

    assert set(rclone.files) == {CLIP + '.bag', CLIP + '.mp4'}
    assert not is_local(tmp_path, CLIP) and not (tmp_path / (CLIP + '.mp4')).exists()
    assert is_local(tmp_path, LATER)
    assert uploader.status() == f'Uploaded {CLIP} to the Drive and deleted it here'
    assert uploader.unsent() == [LATER]


def test_the_held_clip_is_left_alone_even_once_a_minute_old(tmp_path):
    rclone = FakeRclone(REMOTE)
    write_clip(tmp_path, CLIP)
    write_clip(tmp_path, LATER)
    for suffix in ('.bag', '.mp4'):  # LATER finished long ago, so only holding keeps it back
        os.utime(tmp_path / (LATER + suffix), (0, 0))
    uploader = AutoUploader(tmp_path, REMOTE, rclone)

    uploader.clip_saved(CLIP)
    uploader.clip_saved(LATER)  # sends CLIP, holds LATER
    uploader.wait()

    assert set(rclone.files) == {CLIP + '.bag', CLIP + '.mp4'}
    assert is_local(tmp_path, LATER)


def test_with_delete_after_off_the_uploaded_clip_stays_here(tmp_path):
    rclone = FakeRclone(REMOTE)

    uploader = upload(tmp_path, rclone, CLIP, LATER, delete_after=False)

    assert CLIP + '.bag' in rclone.files
    assert is_local(tmp_path, CLIP)
    assert uploader.status() == f'Uploaded {CLIP} to the Drive'


def test_before_any_clip_there_is_no_upload_line(tmp_path):
    uploader = AutoUploader(tmp_path, REMOTE, FakeRclone(REMOTE))

    assert uploader.status() is None


def test_without_rclone_set_up_the_clip_stays_unsent_and_here(tmp_path):
    rclone = FakeRclone(REMOTE, problem='rclone is not installed')

    uploader = upload(tmp_path, rclone, CLIP, LATER)

    assert rclone.files == {}
    assert uploader.status() == 'Not uploaded: rclone is not installed'
    assert uploader.unsent() == [CLIP, LATER]
    assert is_local(tmp_path, CLIP)


def test_a_failed_upload_is_reported_and_the_clip_stays_unsent_and_here(tmp_path):
    rclone = FakeRclone(REMOTE, fail_on={CLIP + '.bag'})

    uploader = upload(tmp_path, rclone, CLIP, LATER)

    assert uploader.status() == f'Upload of {CLIP} had problems; see the terminal'
    assert uploader.unsent() == [CLIP, LATER]
    assert is_local(tmp_path, CLIP)


def test_a_later_upload_also_sends_an_earlier_clip_that_failed(tmp_path):
    rclone = FakeRclone(REMOTE, fail_on={CLIP + '.bag'})
    uploader = upload(tmp_path, rclone, CLIP, LATER)

    rclone.fail_on.clear()  # the connection is back
    third = '2026-10-28T11-30-00'
    write_clip(tmp_path, third)  # a minute has not passed since the first clip
    uploader.clip_saved(third)
    uploader.wait()

    assert CLIP + '.bag' in rclone.files and LATER + '.bag' in rclone.files
    assert not is_local(tmp_path, CLIP) and not is_local(tmp_path, LATER)
    assert third + '.bag' not in rclone.files and is_local(tmp_path, third)
    assert uploader.unsent() == [third]


class ExpiredLogin(FakeRclone):
    def list_files(self, remote):
        raise RcloneError('oauth2: token expired', 1)


def test_an_expired_login_says_how_to_reconnect(tmp_path):
    uploader = upload(tmp_path, ExpiredLogin(REMOTE), CLIP, LATER)

    assert 'rclone config reconnect vespr-drive:' in uploader.status()
    assert uploader.unsent() == [CLIP, LATER]
    assert is_local(tmp_path, CLIP)

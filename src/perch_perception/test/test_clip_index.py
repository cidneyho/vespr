"""Tests for clip_index.py, the Clip index sheet that lists every clip on the Drive.

FakeRclone (fake_rclone.py) stands in for rclone, so nothing leaves the machine.
"""

import csv
import io
import json

from fake_rclone import FakeRclone
from perch_perception.data_collection import clip_index, clip_storage
from perch_perception.data_collection.auto_upload import AutoUploader
from perch_perception.data_collection.clip_storage import RcloneError

ROOT = 'vespr-drive:VESPR Recordings'
INDOORS = ROOT + '/Indoors'
SHEET = ROOT + '/Clip index.csv'
CLIP = '0042_2026-11-08T11-50-02_branch-rig-pos1_mount-cart'
LATER = '0043_2026-11-08T11-52-00'


def details(**fields):
    return json.dumps({'clip': CLIP, 'number': 42, 'domain': 'indoor',
                       'started': '2026-11-08T11:50:02', 'seconds': 12.5, 'branch': 'rig-pos1',
                       'mount': 'cart', 'light': 'dim', 'notes': 'head-on', 'bad': False,
                       **fields}).encode()


def sheet_rows(rclone):
    return list(csv.DictReader(io.StringIO(rclone.sheets[SHEET])))


def refresh(rclone, cache):
    return clip_index.refresh(rclone, ROOT, clip_storage.DOMAINS, clip_storage.clip_of,
                              cache=str(cache))


def test_a_clip_on_the_drive_gets_a_row_with_its_details_and_video(tmp_path):
    rclone = FakeRclone(INDOORS, files={CLIP + '.bag': b'bag', CLIP + '.mp4': b'mp4',
                                        CLIP + '.json': details()})

    assert refresh(rclone, tmp_path) == 1

    [row] = sheet_rows(rclone)
    assert row['number'] == '42'
    assert row['domain'] == 'indoor'
    assert row['started'] == '2026-11-08 11:50:02'  # a date to Sheets
    assert row['seconds'] == '12.5'
    assert (row['branch'], row['mount'], row['light']) == ('rig-pos1', 'cart', 'dim')
    assert row['notes'] == 'head-on'
    assert row['bad'] == 'FALSE'
    assert row['tilt'] == ''  # not in the .json
    assert row['video'] == f'https://drive.google.com/file/d/id-{CLIP}.mp4/view'
    assert row['clip'] == CLIP


def test_bad_clips_and_kept_ranges_are_shown(tmp_path):
    rclone = FakeRclone(INDOORS, files={
        CLIP + '.json': details(bad=True, error='the recording did not finish', keep=[1.5, 8])})

    refresh(rclone, tmp_path)

    [row] = sheet_rows(rclone)
    assert row['bad'] == 'TRUE'
    assert row['error'] == 'the recording did not finish'
    assert row['keep'] == '1.5 to 8 s'


def test_a_clip_without_a_json_still_gets_a_row(tmp_path):
    old = '2026-10-28T11-18-37'
    rclone = FakeRclone(INDOORS, files={old + '.bag': b'bag', old + '.mp4': b'mp4'})

    refresh(rclone, tmp_path)

    [row] = sheet_rows(rclone)
    assert (row['clip'], row['domain'], row['number']) == (old, 'indoor', '')
    assert row['video'].endswith(f'id-{old}.mp4/view')


def test_rows_are_in_clip_number_order_and_other_files_are_left_out(tmp_path):
    rclone = FakeRclone(INDOORS, files={
        LATER + '.json': json.dumps({'number': 43}).encode(),
        CLIP + '.json': details(), 'notes.txt': b'not a clip', '.DS_Store': b''})

    assert refresh(rclone, tmp_path) == 2

    assert [row['number'] for row in sheet_rows(rclone)] == ['42', '43']


def test_a_broken_json_leaves_its_details_blank(tmp_path):
    rclone = FakeRclone(INDOORS, files={CLIP + '.json': b'{not json'})

    refresh(rclone, tmp_path)

    [row] = sheet_rows(rclone)
    assert (row['clip'], row['number'], row['domain']) == (CLIP, '', 'indoor')


def upload_one_clip(tmp_path, monkeypatch, rclone):
    folder = tmp_path / 'clips'
    folder.mkdir()
    (folder / (CLIP + '.bag')).write_bytes(b'bag')
    (folder / (CLIP + '.json')).write_bytes(details())
    monkeypatch.setattr(clip_storage.time, 'time', lambda: 2e9)  # the clip is long finished
    return clip_storage.main(['upload', '--domain', 'indoor', '--folder', str(folder)],
                             rclone=rclone)


def test_an_upload_to_the_default_drive_folder_rebuilds_the_sheet(tmp_path, monkeypatch):
    rclone = FakeRclone(INDOORS)

    assert upload_one_clip(tmp_path, monkeypatch, rclone) == 0

    assert [row['clip'] for row in sheet_rows(rclone)] == [CLIP]


class SheetFails(FakeRclone):
    def write_sheet(self, csv_path, destination):
        raise RcloneError('quota exceeded', 1)


def test_a_failed_sheet_update_does_not_fail_the_upload(tmp_path, capsys, monkeypatch):
    rclone = SheetFails(INDOORS)

    assert upload_one_clip(tmp_path, monkeypatch, rclone) == 0

    assert CLIP + '.bag' in rclone.files
    assert 'the Clip index sheet was not updated: quota exceeded' in capsys.readouterr().out


def test_the_index_command_rebuilds_the_sheet():
    rclone = FakeRclone(INDOORS, files={CLIP + '.json': details()})

    assert clip_storage.main(['index'], rclone=rclone) == 0

    assert len(sheet_rows(rclone)) == 1


def test_the_index_command_fails_when_the_sheet_cannot_be_written():
    assert clip_storage.main(['index'], rclone=SheetFails(INDOORS)) == 1


def save_two_clips(tmp_path, rclone, **options):
    uploader = AutoUploader(tmp_path, INDOORS, rclone, **options)
    for name in (CLIP, LATER):
        (tmp_path / (name + '.bag')).write_bytes(name.encode())
        uploader.clip_saved(name)
    uploader.wait()


def test_the_recorder_s_uploads_rebuild_the_sheet(tmp_path):
    rclone = FakeRclone(INDOORS)

    save_two_clips(tmp_path, rclone, index_root=ROOT)

    assert [row['clip'] for row in sheet_rows(rclone)] == [CLIP]  # the held clip is not up yet


def test_without_an_index_root_the_recorder_s_uploads_leave_the_sheet_alone(tmp_path):
    rclone = FakeRclone(INDOORS)

    save_two_clips(tmp_path, rclone)

    assert rclone.sheets == {}


def test_rclone_writes_the_sheet_as_a_google_sheet_it_can_find_again(monkeypatch):
    calls = []
    rclone = clip_storage.Rclone()
    monkeypatch.setattr(rclone, '_run', lambda arguments: calls.append(arguments) or '')

    rclone.write_sheet('index.csv', SHEET)

    [arguments] = calls
    assert arguments[0] == 'copyto' and arguments[-2:] == ['index.csv', SHEET]
    assert '--drive-import-formats' in arguments and '--drive-export-formats' in arguments
    assert '--ignore-existing' not in arguments  # the sheet is replaced, unlike clips

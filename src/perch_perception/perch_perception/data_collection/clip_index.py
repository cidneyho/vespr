"""Keep a spreadsheet on Google Drive that lists every clip, to sort and filter them.

    python -m perch_perception.data_collection.clip_storage index

The sheet is "Clip index" in the VESPR Recordings folder, next to Indoors and
Outdoors. It has one row per clip on the Drive, from both folders: its number,
domain, start time, length, the page's fields (branch, tilt, yaw, height,
support, mount, light, notes), whether it is marked bad, and a link to its
.mp4 to watch it.

It is rebuilt from the clips' .json files on the Drive, so it lists clips
that are no longer on this laptop too. The recorder and clip_storage upload
rebuild it after every upload; the index command rebuilds it by hand. The
.json files are copied into a cache folder first, so a rebuild only downloads
the ones it has not seen. Each rebuild replaces the whole sheet, so edits made
in the sheet are lost: use the .json files (or the recorder page) to change a
clip's details, and Data > Filter views in the sheet to sort and filter.

This is the one file on the Drive that clip_storage replaces. Clips are still
never overwritten or deleted.
"""

import csv
import json
import os

from perch_perception.data_collection.record import default_folder

SHEET_NAME = 'Clip index'
# The sheet's columns, in order: (heading, key in a clip's .json).
DETAIL_COLUMNS = (
    ('number', 'number'), ('domain', 'domain'), ('started', 'started'),
    ('seconds', 'seconds'), ('branch', 'branch'), ('tilt', 'tilt'), ('yaw', 'yaw'),
    ('height', 'height'), ('support', 'support'), ('mount', 'mount'), ('light', 'light'),
    ('notes', 'notes'), ('bad', 'bad'), ('error', 'error'), ('keep', 'keep'),
)
HEADINGS = [heading for heading, _ in DETAIL_COLUMNS] + ['video', 'clip']


def default_cache():
    """Return the folder the Drive's .json files are copied into, outside the clip folders."""
    return os.path.join(default_folder(), 'drive_index')


def video_link(file_id):
    """Return the Drive link that plays a file, for anyone the folder is shared with."""
    return f'https://drive.google.com/file/d/{file_id}/view'


def cell(key, value):
    """Format one .json value for the sheet, so Sheets reads it as a number, date or TRUE/FALSE."""
    if value is None:
        return ''
    if isinstance(value, bool):
        return 'TRUE' if value else 'FALSE'
    if key == 'started':
        return str(value).replace('T', ' ')  # 2026-10-23 14:02:11 is a date to Sheets
    if key == 'keep' and isinstance(value, list) and len(value) == 2:
        return f'{value[0]:g} to {value[1]:g} s'
    return str(value)


def read_details(path):
    """Return a clip's .json as a dict, or {} if it is missing or not valid JSON."""
    try:
        with open(path, encoding='utf-8') as file:
            details = json.load(file)
    except (OSError, ValueError):
        return {}
    return details if isinstance(details, dict) else {}


def clip_rows(domain, entries, details_folder, clip_of):
    """Return one row, {heading: text}, per clip in a Drive folder's listing.

    entries is rclone's listing of the folder, [{"Name": ..., "ID": ...}]. details_folder holds
    copies of the folder's .json files. clip_of turns a file name into its clip's name, or None
    for a file that is not part of a clip. A clip with no .json, as recorded before numbering,
    still gets a row, with only its domain, name and video.
    """
    clips = {}  # clip name: {extension: file ID}
    for entry in entries:
        clip = clip_of(entry['Name'])
        if clip is not None:
            extension = os.path.splitext(entry['Name'])[1]
            clips.setdefault(clip, {})[extension] = entry.get('ID')
    rows = []
    for clip, files in clips.items():
        details = {}
        if '.json' in files:
            details = read_details(os.path.join(details_folder, clip + '.json'))
        details = {**details, 'domain': domain}
        row = {heading: cell(key, details.get(key)) for heading, key in DETAIL_COLUMNS}
        row['video'] = video_link(files['.mp4']) if files.get('.mp4') else ''
        row['clip'] = clip
        rows.append(row)
    return rows


def sort_key(row):
    """Order rows by clip number, then start time; clips without a number come first."""
    number = int(row['number']) if row['number'].isdigit() else -1
    return (number, row['started'], row['clip'])


def write_csv(path, rows):
    """Write the rows as a CSV file with a heading row."""
    with open(path, 'w', newline='', encoding='utf-8') as file:
        writer = csv.DictWriter(file, fieldnames=HEADINGS)
        writer.writeheader()
        writer.writerows(sorted(rows, key=sort_key))


def refresh(rclone, root, domains, clip_of, cache=None):
    """Rebuild the sheet from the Drive's clips and return how many clips it lists.

    root is the Drive folder that holds a subfolder per domain and the sheet. domains maps each
    domain to its subfolder, such as {'indoor': 'Indoors'}. Raises RcloneError if rclone fails.
    """
    cache = default_cache() if cache is None else cache
    rows = []
    for domain, subfolder in domains.items():
        remote = root + '/' + subfolder
        local = os.path.join(cache, domain)
        os.makedirs(local, exist_ok=True)
        entries = rclone.list_entries(remote)
        if any(entry['Name'].endswith('.json') for entry in entries):
            rclone.copy_matching(remote, local, '*.json')
        rows += clip_rows(domain, entries, local, clip_of)
    path = os.path.join(cache, 'clip_index.csv')
    write_csv(path, rows)
    rclone.write_sheet(path, root + '/' + SHEET_NAME + '.csv')
    return len(rows)

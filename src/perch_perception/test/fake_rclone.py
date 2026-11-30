"""An in-memory stand-in for the rclone runner in clip_storage.py."""

import hashlib
import os

from perch_perception.data_collection.clip_storage import RcloneError, RemoteFile, clip_of


class FakeRclone:
    """Keeps the Drive's files in memory and records every copy it is asked for.

    remote is the Drive location the commands are given. files maps file
    names on the Drive to their contents. A copy of a file named in fail_on
    raises RcloneError, like a dropped connection. problem is what
    setup_problem reports.
    """

    def __init__(self, remote='vespr-drive:VESPR Recordings/Indoors', files=None, fail_on=(),
                 problem=None):
        self.remote = remote
        self.files = dict(files or {})
        self.fail_on = set(fail_on)
        self.problem = problem
        self.copies = []  # (source, destination) of every copy asked for
        self.sheets = {}  # destination: CSV text of every sheet written

    def setup_problem(self, remote):
        return self.problem

    def list_files(self, remote):
        assert remote == self.remote
        return {
            name: RemoteFile(name, len(data), hashlib.md5(data).hexdigest())
            for name, data in self.files.items()
            if clip_of(name) is not None
        }

    def list_entries(self, remote):
        """Like rclone lsjson: every file, with a made-up Drive ID. Other folders are empty."""
        if remote != self.remote:
            return []
        return [{'Name': name, 'ID': 'id-' + name} for name in self.files]

    def copy_matching(self, remote, folder, pattern):
        assert pattern == '*.json'
        if remote != self.remote:
            return
        for name, data in self.files.items():
            if name.endswith('.json'):
                with open(os.path.join(folder, name), 'wb') as file:
                    file.write(data)

    def write_sheet(self, csv_path, destination):
        with open(csv_path, encoding='utf-8') as file:
            self.sheets[destination] = file.read()

    def copy_file(self, source, destination):
        self.copies.append((source, destination))
        prefix = self.remote + '/'
        if destination.startswith(prefix):  # an upload
            name = destination[len(prefix):]
            if name in self.fail_on:
                raise RcloneError(f'failed to upload {name}', 1)
            with open(source, 'rb') as file:
                self.files[name] = file.read()
        else:  # a download
            name = source[len(prefix):]
            if name in self.fail_on:
                raise RcloneError(f'failed to download {name}', 1)
            with open(destination, 'wb') as file:
                file.write(self.files[name])

"""Upload clips to Google Drive as the recorder saves them.

record.py hands each saved clip to an AutoUploader, which sends it on its own
thread, so the camera keeps running during an upload that takes minutes. The
copying itself is clip_storage.upload, the same as the upload command, so it
also sends any earlier clip that is not on the Drive yet and never
overwrites anything there.

The newest clip is held back until the next one is saved: until then the page
can still mark it bad, which rewrites its .json, and the Drive copy would no
longer match. After a clean upload the uploaded clips are deleted from the
laptop (delete_after=True), each only once all of its files are on the Drive
with matching checksums, as clip_storage cleanup does. Given index_root, it
then rebuilds the Clip index sheet there (see clip_index.py).
"""

import os
import queue
import threading

from perch_perception.data_collection import clip_storage


class AutoUploader:
    """Uploads clips one at a time, in the order they were saved.

    Two threads use it: the camera loop (clip_saved) and the web server
    (status). The lock guards the status text and the list of clips not yet
    sent.
    """

    def __init__(self, folder, remote, rclone=None, delete_after=True, index_root=None):
        self._folder = str(folder)
        self._remote = remote
        self._delete_after = delete_after
        self._index_root = index_root  # the Drive folder that holds the Clip index sheet
        self._rclone = clip_storage.Rclone() if rclone is None else rclone
        self._queue = queue.Queue()
        self._lock = threading.Lock()
        self._current = None  # the clip being uploaded, or None
        self._result = None  # how the last upload went, or None before the first
        self._unsent = []  # clips saved but not uploaded yet, oldest first
        self._held = None  # the newest clip, which can still be marked bad, or None
        # A daemon thread, so quitting the recorder is never held up by an
        # upload. The Drive only keeps a file once all of it has arrived.
        self._thread = threading.Thread(target=self._work, daemon=True)
        self._thread.start()

    def setup_problem(self):
        """Return what stops uploads from working, or None if nothing does."""
        try:
            return self._rclone.setup_problem(self._remote)
        except clip_storage.RcloneError as error:
            return f'rclone failed: {error}'

    def clip_saved(self, name):
        """Take a clip the recorder has just finished writing.

        It is held back, and the clip held before it, which can no longer be
        marked bad, is queued for upload.
        """
        with self._lock:
            self._unsent.append(name)
            previous, self._held = self._held, name
        if previous is not None:
            self._queue.put(previous)

    def status(self):
        """Return one line about the uploads for the page, or None."""
        with self._lock:
            if self._current is None:
                if self._held is not None and self._result is None:
                    return f'{self._held} uploads when the next clip starts'
                return self._result
            waiting = len(self._unsent) - self._unsent.index(self._current) - 1
            more = f' ({waiting} more waiting)' if waiting else ''
            return f'Uploading {self._current} to the Drive...{more}'

    def unsent(self):
        """Return the clips saved but not uploaded yet."""
        with self._lock:
            return list(self._unsent)

    def wait(self):
        """Wait until every queued clip has been tried. For tests."""
        self._queue.join()

    def _work(self):
        while True:
            name = self._queue.get()
            with self._lock:
                self._current = name
            result = self._upload(name)
            with self._lock:
                self._current = None
                self._result = result
            if self._index_root is not None and result.startswith('Uploaded'):
                # After the status is set, so the page shows the upload is done meanwhile.
                clip_storage.refresh_index(self._rclone, self._index_root)
            self._queue.task_done()

    def _upload(self, name):
        """Send one clip and return the status line that says how it went."""
        problem = self.setup_problem()
        if problem is not None:
            print(f'upload of {name} skipped: {problem}')
            return f'Not uploaded: {problem}'
        with self._lock:
            # Every clip the recorder handed over is finished, including an
            # earlier one whose upload failed a moment ago.
            finished = set(self._unsent)
            hold = {self._held} - {None}
        try:
            exit_code = clip_storage.upload(
                self._folder, self._remote, self._rclone, finished=finished, hold=hold)
        except clip_storage.RcloneError as error:
            print(f'upload of {name} failed: {error}')
            if clip_storage.is_login_error(error):
                remote = clip_storage.remote_name(self._remote) or self._remote
                return (f'Upload failed: the Drive login may have expired; '
                        f'run: rclone config reconnect {remote}')
            return f'Upload of {name} failed: {error}'
        if exit_code != 0:
            return f'Upload of {name} had problems; see the terminal'
        with self._lock:
            # A clean upload sends every finished clip in the folder, so the
            # ones saved before this one are on the Drive too.
            self._unsent = self._unsent[self._unsent.index(name) + 1:]
        if not self._delete_after:
            return f'Uploaded {name} to the Drive'
        try:
            exit_code = clip_storage.cleanup(
                self._folder, self._remote, self._rclone, delete=True,
                finished=finished, hold=hold)
        except clip_storage.RcloneError as error:
            print(f'{name} was uploaded but not deleted here: {error}')
            return f'Uploaded {name} to the Drive; could not check it to delete it here'
        if exit_code != 0 or os.path.exists(os.path.join(self._folder, name + '.bag')):
            return f'Uploaded {name} to the Drive; not deleted here, see the terminal'
        return f'Uploaded {name} to the Drive and deleted it here'

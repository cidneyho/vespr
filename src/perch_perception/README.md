# perch_perception

Finds the perch branch in camera images and reports its location to flight control.

This is a skeleton. The node starts and spins but does not subscribe or publish yet, and branch
detection and localization are not written yet. Data collection works end to end: on 2026-10-19
clips were recorded on the Jetson from a Mac, uploaded to Google Drive, downloaded to the Mac and
replayed there. Since 2026-10-28 clips are recorded on a Windows laptop instead, with no Jetson
(see Recording clips). What the code does today, module by module, is
written up in [`perch_perception/README.md`](perch_perception/README.md).

## Layout

```
perch_perception/
  perception_node.py    ROS 2 node: wiring only (subscribers, publishers, parameters)
  frame_source.py       FrameSource base class and the Frame it yields (no camera SDK imports)
  realsense_source.py   live D435i and .bag replay sources (the only pyrealsense2 import)
  run.py                reads a source end to end and prints a depth summary per frame
  process_source.py     runs a frame source in a child process, so a camera freeze cannot freeze the caller
  data_collection/      tools for collecting training data, kept apart from the perception code
    record.py           browser page with a live view and a Record / Stop button
    auto_upload.py      uploads each clip to Google Drive as the recorder saves it
    clip_storage.py     upload, download and clean up clips on Google Drive (rclone)
    trim.py             keep only part of a clip, such as one stopped too late
  training/             from recorded clips to a trained branch segmentation model (see its README)
  inference/            runs the exported model; its README has the steps to time it on the Jetson
launch/
  perception.launch.py  starts perception_node
resource/
  perch_perception      empty marker file that lets ROS find the package (colcon needs it)
test/                   pytest tests; synthetic_bag.py writes a small .bag without a camera
```

## Frame sources

`run.py` reads the live camera by default and a recording with `--bag`. Nothing else changes:

```bash
python -m perch_perception.run               # live D435i
python -m perch_perception.run --bag FILE    # replay a .bag
```

Every source yields the same tuple: image (left IR), depth in meters (0 means unknown),
intrinsics, timestamp in seconds, and an IMU sample or `None`. The live source runs at 848x480,
at 30 fps on USB 3 and 10 fps on USB 2. 848x480 stays the resolution for now; once the camera is
on USB 3, a clip at 1280x720 (`--width 1280 --height 720`) is worth comparing for spotting the
branch from farther away. `--imu` adds accel and gyro on Linux; it is refused on macOS, where
librealsense crashes when the motion streams start.

## Interfaces

Topics and message types are defined in [`topics-and-interfaces.md`](../../docs/system-map/topics-and-interfaces.md), frames in [`naming.md`](../../docs/system-map/naming.md).
The rows that involve perception are still TBD there:

| Direction | Interface | Other side |
|---|---|---|
| in | Camera images | camera driver / simulation |
| in | Drone pose | PX4 onboard estimate |
| out | Branch location | flight control |

## Setting up the laptop

Clips are recorded on a Windows laptop with the D435i plugged straight into it. What it needs
besides this repo:

- **Python 3.11 and a virtual environment** with `numpy`, `opencv-python`, `pytest` and
  `pyrealsense2==2.54.2`. Keep pyrealsense2 below 2.58: from 2.58 librealsense records in the
  ROS 2 format (`.db3`) by default and refuses to write `.bag` (see Setting up the Jetson). Ours
  is `~\.venvs\vespr`:

  ```powershell
  py -3.11 -m venv $HOME\.venvs\vespr
  ~\.venvs\vespr\Scripts\python.exe -m pip install numpy opencv-python pytest pyrealsense2==2.54.2
  ```

- **rclone** (see Google Drive storage), on the user PATH. Ours is in
  `%LOCALAPPDATA%\Programs\rclone`.
- **The camera on a USB 3 port** for 30 fps. Windows lists it in Device Manager, under Cameras, as
  "Intel(R) RealSense(TM) Depth Camera 435i Depth".

## Setting up the Jetson

The Jetson is no longer needed for data collection. This is what it needed when clips were
recorded on it, and what it will need to run the camera on the drone. Besides this repo (cloned
to `~/vespr` on ours):

- **librealsense built from source with `BUILD_ROSBAG2=OFF`.** Since 2.58, librealsense records
  in the ROS 2 format (`.db3`) by default and refuses to write `.bag`, so the recorder fails. The
  Mac's `pyrealsense2-macosx` 2.54.2 cannot read `.db3`, and raw depth is kept in `.bag` files
  only. Ours is v2.58.4, built in `~/librealsense/build` with:

  ```bash
  cmake .. -DCMAKE_BUILD_TYPE=Release -DFORCE_RSUSB_BACKEND=ON -DBUILD_PYTHON_BINDINGS=ON \
           -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_ROSBAG2=OFF
  make -j5
  ```

- **A Python environment** with `numpy`, `opencv-python` and `pytest`, which finds
  `pyrealsense2` in `~/librealsense/build/Release` through a `.pth` file. Ours is
  `~/d435i-check/.venv`; run the commands below with its `python`.
- **tmux and rclone** (see Google Drive storage).
- **The camera on a USB 3 port** for 30 fps. Check the Jetson sees it with `lsusb`, which lists
  "Intel(R) RealSense(TM) Depth Camera 435i".

## Recording clips

Record on the Windows laptop (see Setting up the laptop), with the camera plugged into it, indoors
on the rig or handheld outdoors. Not on a Mac: on 2026-10-11 a Mac kernel-panicked twice while
the recorder was streaming from the D435i. Until 2026-10-28 clips were recorded on the Jetson
and controlled from a Mac over ssh; that setup is in this README's git history.

### Starting a session

In PowerShell, from this folder (`src\perch_perception`):

```powershell
~\.venvs\vespr\Scripts\Activate.ps1
python -m perch_perception.data_collection.record --domain indoor     # or outdoor
```

Then open http://localhost:8080 in the laptop's browser. The page shows the live left IR image
and a Record / Stop button.

**Uploading.** With `--domain indoor`, each clip is uploaded to the Drive when you press Record
for the next one, on a background thread, so you can keep recording. It waits until then because
until then the page can still mark it bad, which changes its `.json`. Once a clip is on the Drive
with matching checksums, it is deleted from the laptop; `--keep-local` keeps it. The page shows
how the upload went, and the recorder warns at startup if rclone is not set up (see Google Drive
storage). An upload also sends, and deletes, any earlier clip that is not on the Drive yet, so
the last clip of a session goes up with the first upload of the next one; to send it sooner, run
`clip_storage upload` and then `clip_storage cleanup --yes`. With `--domain outdoor` nothing is
uploaded, since there is usually no internet: once the laptop is back online, send the clips the
same way. `--upload` and `--no-upload` override the default for either domain. If you quit while
clips are still unsent, the recorder prints the command that sends them.

A green crosshair marks the center of the live image, to help aim the camera at the branch. Only
the browser draws it, so it is never in the `.bag` or the `.mp4`.

Keep the PowerShell window open while recording: closing it stops the recorder. To quit, press
Stop first, wait for "Ready", then press Ctrl+C in the window. Ctrl+C in the middle of a clip is
meant to end it as Stop would, but that has only been tested on Linux and macOS, not on Windows.

### What a clip is

`--domain` picks the folder, `~/vespr_recordings/indoor` or `~/vespr_recordings/outdoor`, the
same folders `clip_storage` uploads from. `--out` picks another folder. Each clip is three files
named by its number, start time and the page's settings, for example
`0042_2026-10-23T14-02-11_branch-rig-pos1_height-level_support-rope_mount-cart_light-dim`.
Each filled-in field (all but notes) is added as `field-value`, so searching the Drive for
`mount-cart` finds every cart clip; blank fields are left out, and typed values have spaces and
symbols turned into `-` and are cut to 20 characters. The number is still everything before the
first `_`. Clips from before 2026-11-08 have only the number and time:

| File | What it is |
|---|---|
| `.bag` | Raw depth and left IR. This is the data, and `run.py --bag` replays it. |
| `.mp4` | A small grayscale video for watching the clip. Lossy: never use it for training or measurement. |
| `.json` | The clip's details: its number, domain, start time and length, the page's fields, and whether it is marked bad |

**The clip number is what you write down.** It goes up by one each time Record is pressed and is
never reused, across indoor and outdoor, and the page shows it large: "Recording #0042" while
recording and "Last clip: #0042" after. The count is kept on the laptop in
`~/vespr_recordings/next_clip_id`. Clips recorded before numbering existed, such as
`2026-10-28T11-18-37`, have no number and no `.json`.

**Fill in the fields before each branch.** Branch, branch tilt, yaw, height, support, camera, light and notes go into
the clip's `.json` and carry over to the next clip, so type them once per branch and change them when
you move on. Yaw is the tape mark the camera starts recording from. Height is where the camera
is relative to the branch, picked from a list: low, level or high. Support is what holds the
branch up, picked from a list: rope or line. Camera is what holds the camera, picked
from a list: handheld, cart or misc (anything else, said in the notes). Light is picked from a list: dim,
indoors, bright or dark. To add a choice to a list, add it to `DROPDOWNS` in `record.py`. Give every branch its own name (`rig-pos1`, `7`, `big oak`...): the
training pipeline keeps every clip of a branch in the same split, so clips with the same branch
name count as one branch. Clips from before 2026-10-29 also have a site field, which made names
unique per site.

**Indoors, with one rig branch,** every indoor clip shows the same branch, so under one name they
all land in one split and the model has no indoor clip to learn from, or none to be scored on.
The way out is to name each setup (`rig-pos1`, `rig-pos2`...) and make each setup really
different: the branch in another place or at another height, another background, other
lighting, another day. Then know what the indoor scores mean: how well the model handles a new
setup of a branch it has already seen, not a new branch. For the indoor demo, which perches on
that same branch, that is the question that matters, but it says nothing about other branches.
Several real indoor branches, if you can get them, give a fairer indoor score.

**A take went wrong?** Press "Mark #0042 bad" before the next Record. Nothing is deleted: the clip
still uploads, and the training pipeline skips it. Press it again to unmark. If only its start or
end is wrong, such as a clip stopped too late, mark it bad anyway and note why; later,
`trim` keeps the good part and unmarks it (see the perception README, Keeping part of a clip). A
clip that does not end normally stays marked bad by itself: the camera failing, the recorder being
killed or the battery being pulled.

The start time comes from the laptop's clock. The recorder prints the clock's time when it
starts, so check it then. The number keeps names unique even when the clock is wrong. A clip
never replaces an earlier one: if the name is taken, the new clip gets `-2`, `-3` and so on.

The folders are in the home folder on purpose: Windows can sync Desktop and Documents to
OneDrive, and macOS to iCloud Drive, and clips are large.

The camera restarts when recording starts and stops, and each camera session runs in its own
process, so expect a pause of about five seconds each time. A `.bag` is uncompressed: at 848x480
it grows by about 12 MB per second at 10 fps and about 37 MB per second at 30 fps.

## Google Drive storage

Clips are kept in the `VESPR Recordings` folder of John's Google Drive, split into `Indoors` (the
indoor rig) and `Outdoors` (outdoor handheld), because the two are evaluated separately. rclone
does the copying, and `clip_storage` decides what to copy. Every command needs `--domain indoor`
or `--domain outdoor`, which picks both folders:

| `--domain` | Local folder | Drive folder |
|---|---|---|
| `indoor` | `~/vespr_recordings/indoor` | `VESPR Recordings/Indoors` |
| `outdoor` | `~/vespr_recordings/outdoor` | `VESPR Recordings/Outdoors` |

```bash
python -m perch_perception.data_collection.clip_storage upload --domain indoor              # send finished clips not on the Drive yet
python -m perch_perception.data_collection.clip_storage download --domain indoor NAME ...   # fetch named clips
python -m perch_perception.data_collection.clip_storage download --domain indoor --missing  # fetch every clip not here yet
python -m perch_perception.data_collection.clip_storage cleanup --domain indoor             # list local clips safe to delete
python -m perch_perception.data_collection.clip_storage cleanup --domain indoor --yes       # delete them
python -m perch_perception.data_collection.clip_storage index                               # rebuild the Clip index sheet
```

**The Clip index sheet.** `VESPR Recordings/Clip index` is a Google Sheet with one row per clip
on the Drive, indoor and outdoor: number, domain, start time, length, every field from the page,
whether it is marked bad, and a link to its `.mp4`. Use it to sort and filter clips, with
Data > Create filter view, so each person's filters stay their own. It is rebuilt from the clips'
`.json` files after every upload, by the recorder and by `upload`, and by hand with `index`.
Each rebuild replaces the whole sheet, so don't type into it: edits are lost on the next upload.
It is the one file on the Drive these commands replace. The `.json` files are cached in
`~/vespr_recordings/drive_index`, so a rebuild only downloads new ones.

The recorder's `--domain` saves clips straight into these folders, so they are ready to upload.
Indoor sessions upload each clip on their own (see Starting a session); the commands below are for
outdoor clips and anything an indoor session could not send.

Run `upload` on the laptop after a recording session, when it is online. Re-running it is always
safe: it only sends what is still missing. A session's clips can take a long time over Wi-Fi:
the Jetson's Wi-Fi sent about 4 MB per second on 2026-10-19, so a 20-second clip at 30 fps (about
0.75 GB) took about three minutes. A clip changed in the last minute is
skipped as still being written. Nothing on the Drive is ever overwritten or deleted. `cleanup`
deletes a local clip only when every one of its files is on the Drive with a matching checksum.
`--folder` and `--remote` change the local folder and the Drive location.

Teammates don't need any of this: the folder is shared with them, and they download clips in the
browser.

### One-time setup

rclone logs in to Google through a Google "OAuth client". rclone's shared one is being retired,
so the project uses its own, made once in Google Cloud by following
[rclone's instructions](https://rclone.org/drive/#making-your-own-client-id). Make it a
**Desktop app** with audience **External**. Its client ID and secret are kept out of the repo. Ask
John for them.

The app is in Google's testing mode, so every login expires after 7 days. When a command says
the login may have expired, run `rclone config reconnect vespr-drive:`. On the Jetson, which
has no browser, answer `n` to the web browser question and paste a token from
`rclone authorize`, as in step 2 below. Publishing the app would
end that, but Google requires a home page and a privacy policy link for it first.

On each machine that uploads or downloads:

1. Install rclone. On Windows, download it from [rclone.org](https://rclone.org/downloads/),
   put `rclone.exe` in `%LOCALAPPDATA%\Programs\rclone` and add that folder to the user PATH. On
   a Mac, `brew install rclone`. On the Jetson,
   `sudo -v ; curl https://rclone.org/install.sh | sudo bash`, which installs a current ARM64
   build (Ubuntu's `apt` package is older).
2. Run `rclone config` and create a remote named `vespr-drive`: storage type `drive`, the client
   ID and secret, scope `1` (full access), and `n` to "Configure this as a Shared Drive". Log in
   with the Google account that owns the `VESPR Recordings` folder, and continue past the
   "unverified app" warning.
   - The Jetson has no browser. Answer `n` to auto config, run
     `rclone authorize "drive" "<client id>" "<client secret>"` on a laptop, and paste the token
     it prints into the Jetson.
3. Check it with `rclone lsd vespr-drive:`, which lists the account's Drive folders.

The login token stays in rclone's config file on that machine (`~/.config/rclone/rclone.conf`,
or `%APPDATA%\rclone\rclone.conf` on Windows), never in the repo.

## Build and run

From the workspace root (`~/vespr` in the dev container):

```bash
colcon build --symlink-install --packages-select perch_perception
source install/setup.bash

ros2 run perch_perception perception_node
# or
ros2 launch perch_perception perception.launch.py
```

## Test

In the dev container or on the Jetson:

```bash
colcon test --packages-select perch_perception
colcon test-result --verbose
```

Without ROS, run pytest from this folder. On the laptop, use the Python environment from Setting
up the laptop. On a Mac it needs Python 3.11 with `numpy`, `opencv-python`, `pytest` and
`pyrealsense2-macosx==2.54.2`. On the Jetson, use the Python environment from Setting up the
Jetson. Tests that need `pyrealsense2` or `cv2` are skipped where they are missing. The training
tests also need `requirements-training.txt`.

On Windows some tests fail because they assume Linux or macOS, not because the code is broken:
they expect `/` in paths, simulate `sudo` with `os.chown`, use `os.geteuid` or Unix file
permissions, or send Ctrl+C to a process with `os.kill`. The Ctrl+C tests can stop pytest itself,
so skip them with `-k "not ctrl_c"`. On 2026-10-28, with `-k "not ctrl_c"` and without the
training packages, 205 passed and 25 failed: 11 for those reasons, and 14 import checks of the
training modules, which need `pyyaml`.

```bash
python -m pytest
```

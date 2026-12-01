# Running the branch model on the Jetson

These modules run an exported YOLO26 segmentation model (nano or small). They need NumPy, OpenCV and
TensorRT's Python module, not torch or ultralytics. Nothing here uses ROS yet: `branch_detector` is not written.

| File | What it does |
|---|---|
| `yolo_seg.py` | Frame to network input, network output to branch masks |
| `runners.py` | The network itself: TensorRT on the Jetson, ONNX Runtime anywhere |
| `build_engine.py` | Builds the TensorRT engine from a run's ONNX file (plan task T7.1) |
| `time_engine.py` | Times the whole detector and checks its masks |

**Not run on a Jetson yet (2026-12-01).** The TensorRT calls are only tested against a stand-in.
The rest is tested, and nano's masks match Ultralytics' on all 126 val frames (median IoU 1.000).

## Timing the models on the Jetson

This decides which model flies. Three are packed: `2026-12-01_416_01` and `2026-12-01_640_01`
(YOLO26n-seg at 416 and 640) and `2026-12-01_640_04` (YOLO26s-seg at 640, about 3.8 times the
compute of nano). Allow about 30 minutes, most of it waiting (a guess: it has not been run yet).

### 1. Mac: pack the models and copy them over

Packs and trained weights are not in git. They are in `~/vespr_dataset` on the Mac that scored the
runs. The packs of these three models are made already; to make them again, after `export_model`:

```bash
cd ~/vespr/src/perch_perception      # wherever this repo is
python -m perch_perception.training.pack_for_jetson \
    2026-12-01_416_01 2026-12-01_640_01 2026-12-01_640_04
```

Connect the Jetson by USB-C (`ping 192.168.55.1` should answer), then copy:

```bash
rsync -a ~/vespr_dataset/jetson/ perch@192.168.55.1:vespr_engines/
```

### 2. Jetson: get this code

```bash
ssh perch@192.168.55.1
cd ~/vespr && git status            # commit or stash anything it lists first
git fetch && git checkout feat/clip-auto-upload && git pull
```

No internet on the Jetson? Copy the package from the Mac instead, and use `~/vespr_code` in place
of `~/vespr/src/perch_perception` below:

```bash
ssh perch@192.168.55.1 mkdir -p vespr_code
rsync -a ~/vespr/src/perch_perception/perch_perception perch@192.168.55.1:vespr_code/
```

### 3. Jetson: check what it needs

Use the system `python3`, not a virtual environment, as that is where apt puts TensorRT.
JetPack 7.2 lists TensorRT 10.16.2.

```bash
python3 -c "import tensorrt, cv2, numpy; print(tensorrt.__version__)"
sudo nvpmodel -q          # the power mode: set the one the drone will fly in
```

If the first line fails: `sudo apt install python3-libnvinfer python3-opencv python3-numpy`.

### 4. Jetson: build and time

Stop other programs using the GPU or much CPU. Time in the power mode and cooling the drone will
fly with, and not under `jetson_clocks` unless it will fly with that.

```bash
cd ~/vespr/src/perch_perception
python3 -m perch_perception.inference.build_engine ~/vespr_engines/2026-12-01_*
python3 -m perch_perception.inference.time_engine ~/vespr_engines/2026-12-01_* \
    | tee ~/vespr_timing.txt
```

Building takes a few minutes per model and timing about 2. `time_engine` ends each model with
PASSED or FAILED and why. A FAILED model does not stop the others; an `error:` does.

### 5. Mac: copy the results back

```bash
mkdir -p ~/vespr_timing
rsync -a --include='*/' --include='timing_*.json' --exclude='*' \
    perch@192.168.55.1:vespr_engines/ ~/vespr_timing/
scp perch@192.168.55.1:vespr_timing.txt ~/vespr_timing/
```

### Reading the result

A model passes if, paced at 15 fps, 95% of frames take at most 33 ms (`total` p95), at most 1%
take longer than one frame, and its masks match the ONNX file's. Both limits are choices, explained
below, that can be changed with `--fps` and `--budget-ms`.

| Result | Use |
|---|---|
| `640_04` passes | YOLO26s-seg at 640, once a new test set confirms it |
| only `640_01` and `416_01` pass | YOLO26n-seg at 640 |
| only `416_01` passes | YOLO26n-seg at 416, but 640 misses far fewer thin branches, so try to make it faster first |
| none passes | Look at the stages in the output, power mode and temperatures before changing models |

Compare the p95 of the first and last quarter: if it climbs, the Jetson is slowing as it warms, and
a longer run (`--seconds 600`) is worth doing. This times the detector alone; other programs on the
Jetson will take some of the rest.

### If something goes wrong

| Message or symptom | What to do |
|---|---|
| `libcudart was not found` | `sudo apt install nvidia-jetpack`, or add its folder to `LD_LIBRARY_PATH` |
| `has no FP16 build flag` | Run both commands with `--precision fp32`, and report it |
| `was not built from this pack's model.onnx`, or `has not been built` | Run `build_engine` again |
| TensorRT cannot read the ONNX file | TensorRT may be older than 10: lower `onnx_opset` in `config/training.yaml`, export and pack again |
| Masks differ from the ONNX file's | Try `--precision fp32` on both commands: it shows whether 16-bit floats are the cause |

An engine only runs on the TensorRT version and GPU that built it. Build it again after updating
JetPack.

## The frame rate: 15 fps

The detector should run at **15 fps**, with at most **33 ms** per frame (95th percentile), and
**10 fps is the least** to fly with. These are choices to be revised from flight tests.

**Why not less.** The numbers are from `perch_mission/config/mission.yaml`.

- Today's planners need little: the search wants 5 sightings with gaps of at most 0.5 s, and the
  approach uses one sighting per step, about every 2 s. Around 5 fps would pass. It would leave
  no room for missed frames, averaging or tracking.
- A step is only trusted after 0.5 s of settling. 15 fps gives about 7 sightings in that time to
  average or vote on; 5 fps gives 2. Voting matters because the model does call other things a
  branch (a light fixture at confidence 0.76).
- Staleness becomes position error. At the 0.2 m/s approach speed a sighting one frame old is
  13 mm off at 15 fps, 20 mm at 10 and 40 mm at 5, against a standoff tolerance of 50 mm.
- The mission node pairs a sighting with the attitude at its *arrival*, not its capture. While
  the drone tilts at 10 degrees/s, 67 ms of delay is 0.7 degrees, 12 mm at the 1.04 m the
  branch is from the drone at the standoff.

**Why not 30.** 30 fps saves another 7 mm at 0.2 m/s, but leaves 33 ms for everything: the
detector, depth, the 3D fit and publishing, with other work sharing the Jetson. There is no
room for a slow frame, and it doubles the GPU work, which costs heat and flight time. Frames
33 ms apart also show nearly the same view, so averaging them gains less. 15 fps is every second
frame of the camera's 30, and PX4 holds position between sightings at its own rate.

**What a frame rate cannot fix.** The last 1.0 m is flown blind at 0.1 m/s, about 10 s, from the
last sighting. The accuracy there depends on that sighting and on drift, so averaging
at the standoff matters more than speed.

**15 fps needs the camera on USB 3.** On USB 2 the perception code takes 10 fps.

**The 33 ms** is half of a 15 fps frame. The rest is for what is not written yet: depth, the 3D
fit, publishing, and other programs on the Jetson.

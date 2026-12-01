# Running the branch model on the Jetson

These modules run an exported YOLO26n-seg model. They need NumPy, OpenCV and TensorRT's Python
module, not torch or ultralytics. Nothing here uses ROS yet: `branch_detector` is not written.

| File | What it does |
|---|---|
| `yolo_seg.py` | Frame to network input, network output to branch masks |
| `runners.py` | The network itself: TensorRT on the Jetson, ONNX Runtime anywhere |
| `build_engine.py` | Builds the TensorRT engine from a run's ONNX file (plan task T7.1) |
| `time_engine.py` | Times the whole detector and checks its masks |

**Not run on a Jetson yet (2026-12-01).** The TensorRT calls are only tested against a stand-in.
The rest is tested, and the masks match Ultralytics' on all 126 val frames (median IoU 1.000).

## Steps

On the Mac, after `export_model`:

```bash
cd ~/vespr/src/perch_perception      # wherever this repo is
python -m perch_perception.training.pack_for_jetson 2026-12-01_416_01 2026-12-01_640_01
rsync -a ~/vespr_dataset/jetson/ perch@192.168.55.1:vespr_engines/
```

On the Jetson, with this code there too. First check TensorRT (JetPack 7.2 lists 10.16.2):

```bash
python3 -c "import tensorrt; print(tensorrt.__version__)"   # fails: sudo apt install python3-libnvinfer
sudo nvpmodel -q                                            # the power mode it will fly in

cd ~/vespr/src/perch_perception
python3 -m perch_perception.inference.build_engine ~/vespr_engines/2026-12-01_*
python3 -m perch_perception.inference.time_engine ~/vespr_engines/2026-12-01_*
```

Timing takes about 2 minutes per model. Do it in the power mode and cooling the drone will fly
with, and not under `jetson_clocks` unless it will fly with that. Copy the `timing_*.json` files
back. `--precision fp32` on both commands shows what 16-bit floats cost in accuracy.

An engine only runs on the TensorRT version and GPU that built it. Build it again after updating
JetPack. `time_engine` refuses an engine that was not built from the pack's `model.onnx`.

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

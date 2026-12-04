# UAV Obstacle Avoidance (CoppeliaSim + Depth)

This project implements **UAV obstacle avoidance** using **depth images (depth maps)** in **CoppeliaSim**. The main pipeline reads depth from a vision sensor, analyzes key regions, combines it with APF-based navigation, and streams per-frame data for offline analysis/training.

The codebase is modular: CoppeliaSim (ZMQ Remote API) integration, depth processing, environment/obstacle management, keyboard control, navigation, and data streaming.

---

## Results at a glance

Published at **IEEE CACS 2025** (Hsinchu, Taiwan): *Real-Time Deep Learning Obstacle Avoidance for Unmanned Aerial Vehicles* ([DOI 10.1109/CACS67552.2025.11288216](https://doi.org/10.1109/CACS67552.2025.11288216)).

| What | Detail |
|---|---|
| Input | Depth images only (no RGB, no GPS, no map) |
| Output | One of 9 actions: forward, backward, up, down, left, right, rotate left, rotate right, stop |
| Model | Depthwise-separable CNN encoder, GRU and temporal attention, about 130K parameters (696 KB) |
| Speed | 17.7 ms per prediction |
| Accuracy | 92.2 % precision, 92.2 % recall, F1 91.8 % (validation) |
| Hardware | Jetson Xavier NX with an Intel RealSense D435 depth camera |

```mermaid
flowchart LR
    A["Depth camera"] --> B["CNN encoder"] --> C["GRU + attention"] --> D["1 of 9 actions"]
    D -.->|UAV moves| A
```

### Simulation (CoppeliaSim)

Training data came from flying a virtual quadcopter through randomly generated forests with static trees and moving obstacles: 10,178 labelled depth frames.

![CoppeliaSim environment with trees and the UAV](docs/images/simulation.png)

### How the training data was collected

A person flew the drone in the simulation with the keyboard. At each step the code saved the depth frame together with the key that was held, so every frame has a label. The depth frame is also split into 5 regions (up, left, front, right, down) and their average depth is checked against `DEPTH_THRESHOLD` (`depth_processor.py`).

![Data collection: fly in CoppeliaSim, steer with the keyboard, read the depth frame, save one record per frame](docs/images/data_collection.png)

### What the model sees

The depth camera image is turned into a grayscale 256×256 frame before it goes into the model.

![Colorized depth image and the grayscale 256x256 input](docs/images/depth_input.png)

### Predictions on real depth frames

Frames from the real Intel RealSense D435, with the action the model chose.

![Depth frames with the predicted actions forward, backward, left and rotate right](docs/images/predictions.png)

### Training

![Loss and accuracy curves over 60 epochs](docs/images/training_curves.png)

<p>
  <img src="docs/images/confusion_matrix.png" alt="Confusion matrix of the 9 actions" width="430">
  <img src="docs/images/drone.jpg" alt="The UAV: Readytosky S500 frame, Jetson Xavier NX, RealSense D435" width="360">
</p>

*Left: confusion matrix of the 9 actions. Right: the UAV (Readytosky S500 frame, Pixhawk 6C, Jetson Xavier NX, RealSense D435).*

Simulation, drone and prediction images are from the paper above (© 2025 IEEE), by Yu-Chen Liu, Duc Huy Vu, Quang Hieu Tran and Min-Fan Ricky Lee.

---

## 1) Requirements

### Software

- **CoppeliaSim** (with **ZMQ Remote API Server** enabled/running)
- **Python** (3.9+ recommended)

### Python dependencies

Install using `requirements.txt` (in this folder):

```bash
pip install -r requirements.txt
```

The project directly imports these third-party packages:

- `coppeliasim-zmqremoteapi-client`
- `numpy`
- `scipy` (uses `scipy.ndimage.zoom` for depth resizing)
- `matplotlib` (depth + flight path visualization)
- `pynput` (keyboard listener)

---

## 2) CoppeliaSim scene setup

1. Open the scene: `Enviroment.ttt` in CoppeliaSim.
2. Ensure the ZMQ Remote API server is running (commonly the **ZMQ remote API server** add-on).
3. By default, the code connects to `localhost:23000`.

If you need a different host/port, update where `UAVSimulator(host, port)` / `CoppeliaSimInterface(host, port)` is constructed.

### Object paths in the scene

Object paths are configured in `config.py`:

```py
OBJECT_PATHS = {
	 'target':        '/target',
	 'drone':         '/Quadcopter',
	 'goal':          '/Goal',
	 'floor':         '/Floor',
	 'vision_sensor': '/Quadcopter/visionPython'
}
```

If your scene uses different names/paths, update `OBJECT_PATHS` accordingly.

---

## 3) Run the simulation

Main entry point:

```bash
python main.py
```

High-level execution flow:

1. `UAVSimulator` connects to CoppeliaSim, enables stepping, and resolves object handles.
2. `EnvironmentGenerator.setup_environment(...)` clears the previous environment and spawns:
	- UAV + Goal (placed near opposite floor edges)
	- static trees (trunk/branches)
	- dynamic obstacles (spheroids) with randomized velocities
3. `UAVNavigator.run()` loops about every ~0.2s (~5 FPS):
	- updates obstacle states
	- reads & processes depth from the vision sensor
	- updates the target pose from keyboard input
	- streams frame data (depth + labels + poses + motion vectors)
	- advances simulation via `sim.step()`

---

## 4) Keyboard controls

While the simulation is running:

- `W` / `S`: forward / backward
- `A` / `D`: left / right (strafe)
- `Q` / `E`: up / down
- `Z` / `X`: yaw rotate left / right
- `Space`: stop
- `Esc`: stop the keyboard listener

Note: movement is computed in the drone local frame using yaw (see `keyboard_manager.py`).

---

## 5) Key configuration

All parameters are in `config.py`, including:

- `STEP_SIZE`: movement step size per update
- `SIMULATION_TIME`: simulation time limit (seconds per CoppeliaSim API)
- `DEPTH_THRESHOLD`: depth safety threshold
- `DEPTH_RESOLUTION`: resized depth resolution (currently 256×256)
- APF parameters: `ATTRACTIVE_GAIN`, `REPULSIVE_GAIN`, `REPULSIVE_RANGE`, ...
- `STREAM_FILE`: pickle output file for streaming (default `uav_stream_data.pkl`)

---

## 6) Streamed output format

Each frame is written via `pickle.dump(...)` as a dict with keys:

- `depth`: numpy array (256×256)
- `label`: numeric label (0..8)
- `label_str`: string label (`forward`, `left`, `stop`, ...)
- `drone_position`: UAV position
- `goal_position`: goal position
- `move_vector`: movement vector (from motion detection)

Default output file: `uav_stream_data.pkl` (configured by `STREAM_FILE` in `config.py`).

---

## 7) Offline playback / analysis

### Option A: Visualize frames (recommended)

```bash
python read_saved_data.py
```

This script uses a local variable `file_path` (currently set to something like `"1.pkl"`). Change it to your target stream file.

Controls in the plot window:

- `←` / `→`: previous / next frame
- `q`: quit

### Option B: Count label distribution

```bash
python check_saved_data.py
```

This script also reads `1.pkl` by default; change it similarly.

---

## 8) Troubleshooting

- **Cannot connect to CoppeliaSim**: verify CoppeliaSim is running, ZMQ Remote API server add-on is enabled, and the port matches (default `23000`).
- **Cannot resolve object handles**: scene object names/paths do not match `OBJECT_PATHS` in `config.py`.
- **Matplotlib window does not show**: ensure you are not running headless, and check matplotlib backend on Windows.
- **Pynput does not capture keys**: run in a local desktop session; some remote/virtualized setups block global keyboard hooks.

---

## Citation

If you use this code, please cite the paper:

```bibtex
@inproceedings{liu2025uav,
  title     = {Real-Time Deep Learning Obstacle Avoidance for Unmanned Aerial Vehicles},
  author    = {Liu, Yu-Chen and Vu, Duc Huy and Tran, Quang Hieu and Lee, Min-Fan Ricky},
  booktitle = {2025 International Automatic Control Conference (CACS)},
  address   = {Hsinchu, Taiwan},
  year      = {2025},
  pages     = {1--6},
  publisher = {IEEE},
  doi       = {10.1109/CACS67552.2025.11288216}
}
```

## License

The code is released under the [MIT License](LICENSE), © 2025 Quang Hieu Tran and Duc Huy Vu.

The figures taken from the paper (simulation, drone and prediction images) are © 2025 IEEE and are not covered by the MIT License.

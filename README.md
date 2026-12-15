# Pickit Sim Camera Bridge

Connect a simulated 3D camera to a Pickit processor over ROS 2.

Pickit normally receives point clouds from a physical camera. This repository lets a
simulator take that camera's place: it publishes an organized XYZRGB point cloud on the
topics Pickit expects, registers itself as a virtual camera, and carries the data to the
processor over a [zenoh](https://zenoh.io/) bridge.

It ships with a working example that replays a `.pcd` file, so you can verify the whole
path to Pickit before wiring up a simulator. Replace the publisher with your simulator's
point cloud output and everything downstream stays the same.

Used by:

- [`pickit-webots-simulator`](https://github.com/Pickit3D/pickit-webots-simulator) — Webots
- [`Pickit-Isaac-Sim-integration`](https://github.com/Pickit3D/Pickit-Isaac-Sim-integration) — NVIDIA Isaac Sim

## How it works

```
   Simulator host (this repo)                    Pickit processor
┌────────────────────────────────┐          ┌──────────────────────────┐
│  point cloud publisher         │          │  Pickit detection        │
│    organized XYZRGB, 2 Hz      │          │            ▲             │
│              │                 │          │            │             │
│              ▼  ROS 2 / DDS    │          │            │             │
│  zenoh-bridge-ros2dds  ────────┼──TCP────▶│  zenoh router  :7447     │
│    connector                   │          │                          │
└────────────────────────────────┘          └──────────────────────────┘
```

The simulator host publishes ROS 2 topics and connects to the processor with the zenoh
bridge. That is the whole integration — the processor takes care of ingesting the topics on
its side, so nothing further is needed here.

### Topics

| Topic | Type | Rate |
|---|---|---|
| `/simulated_camera/depth_registered/points_3d_rectified` | `sensor_msgs/PointCloud2` | 2 Hz |
| `/simulated_camera/depth_registered/camera_info` | `sensor_msgs/CameraInfo` | 2 Hz |
| `/pickit/camera_registrations` | `pickit_camera_msgs/CameraMetaInfo` | 0.2 Hz |

## Requirements

- Docker Engine and Docker Compose v2
- A Pickit processor reachable on the network, with its zenoh router listening on `PICKIT_ZENOH_PORT` (default `7447`; distinct from Pickit's robot-interface port `5001` used for Robot Mode)
- A **wired** connection to the processor (see [Network](#network))

## Quick start

```bash
git clone https://github.com/Pickit3D/pickit-sim-camera-bridge.git
cd pickit-sim-camera-bridge

cp .env.example .env
# edit .env and set PICKIT_ROS2_IP to your processor's IP

docker compose up --build
```

Pickit should now list a camera with serial `1-simulated_camera` and receive point clouds
from `mounted_folder/scene.pcd`.

To confirm data is arriving, on the **processor**:

```bash
ros2 topic hz /simulated_camera/depth_registered/points_3d_rectified
```

## Using it with your own simulator

Add this repository as a submodule and publish your own cloud on the same topics:

```bash
git submodule add https://github.com/Pickit3D/pickit-sim-camera-bridge.git \
    third_party/pickit-sim-camera-bridge
```

Use the **HTTPS** URL, not `git@github.com:` — an SSH URL fails for anyone without a key
on the org, even when the repository is public.

From the submodule you need two things:

- **`ros2_src/pickit_camera_msgs/`** — build this package so you can publish
  `CameraMetaInfo`. This is a wire contract with Pickit: use it as-is, never a local copy
  that might drift.
- **`config/zenoh_config.json5`** and the `zenoh-bridge` service in `docker-compose.yaml` —
  copy the service into your own compose file and mount the config.

Then replace `mounted_folder/pcd_publisher.py` with your simulator's publisher. Whatever
produces the cloud, it must satisfy the four rules below.

### What your point cloud must look like

1. **Organized.** `height > 1`, row-major pixel order. Pickit's spatial indexing depends on
   it; an unorganized cloud will not work.
2. **Optical frame.** `x` right, `y` down, `z` forward (depth). If your simulator produces a
   body frame (`x` forward, `y` left, `z` up), transform it:
   `x_opt = -y_body`, `y_opt = -z_body`, `z_opt = x_body`. Getting this wrong makes depth
   land on the wrong axis, which degenerates the spatial index and can exhaust memory on
   the processor.
3. **XYZRGB, 16 bytes per point.** Three `FLOAT32` for position, then RGB packed as
   `0x00RRGGBB` in a `uint32` reinterpreted as `FLOAT32` (the PCL convention).
4. **`frame_id`** set to `simulated_camera/simulated_camera_rgb_optical_frame`, with no
   leading slash.

### Publish the registration periodically

Publish `/pickit/camera_registrations` **continuously** at a low rate, not once at startup.
A one-shot message is gone before the zenoh bridge discovers the topic, and
`transient_local` durability does not survive the bridge. `-r 0.2` works.

## Network

Point clouds are large. A 640×480 organized XYZRGB cloud is 4.9 MB per frame — at 2 Hz that
is roughly 78 Mbit/s of reliable traffic.

**Use a wired connection.** Over WiFi, the zenoh transmit queue fills faster than it
drains, and because reliable routes block by default the bridge tears the transport down
rather than dropping a frame:

```
ERROR zenoh_transport::unicast::universal::tx:
  Unable to push non droppable network message to <peer>. Closing transport!
```

The route is rebuilt and killed repeatedly, so nothing ever reaches Pickit — while small
messages like `CameraInfo` and the camera registration still get through, which makes it
look like the camera is connected and only the cloud is broken.

On a constrained link, reduce cloud resolution and lower the publisher rate.
The shipped configuration keeps `reliable_routes_blocking: true`, disables
independent topic throttling (`pub_max_frequencies: []`), and allows a 30-second
blocking wait with a 4 MB TCP send buffer. Pace cloud/CameraInfo pairs together
at the source; nonblocking routes can drop cloud fragments while calibration
and registration messages continue arriving. For the Isaac converter, use
`DOWNSAMPLE_FACTOR=4` and `PUBLISH_HZ=0.5` as the conservative baseline.
These settings do not repair a failed Zenoh handshake. If the bridge logs
`Unable to connect` while TCP to the port succeeds, the port is probably not the
processor's Zenoh router (for example, port `5001` is Pickit's robot-interface
port for Robot Mode); set `PICKIT_ZENOH_PORT=7447`.

After editing the bind-mounted configuration, recreate just the bridge:

```bash
docker compose up -d --no-deps --force-recreate zenoh-bridge
```

Verify reception on the processor and a successful Pickit capture. Local topic
rates, camera registration, and an open TCP port do not prove frame acceptance.

Also use **FastRTPS**, the ROS 2 Jazzy default. Do not set
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` — CycloneDDS breaks large `PointCloud2` messages
through the zenoh bridge.

## Repository layout

```
.
├── docker-compose.yaml          publisher + zenoh bridge
├── Dockerfile                   ROS 2 Jazzy + open3d + pickit_camera_msgs
├── .env.example                 PICKIT_ROS2_IP, PICKIT_ZENOH_PORT
├── config/
│   └── zenoh_config.json5       bridge config (timestamping off, ros2cli denied)
├── ros2_src/
│   └── pickit_camera_msgs/      CameraMetaInfo — the wire contract with Pickit
└── mounted_folder/
    ├── pcd_publisher.py         example: replay a .pcd as a virtual camera
    ├── pickit_pcd_camera.launch.py
    └── scene.pcd                example cloud (612×512)
```

## Troubleshooting

`LLM_DOCUMENTATION.md` has the detailed version: symptoms, root causes and fixes for the
problems that have actually come up, plus the reasoning behind the design decisions here.

Fast checks for the usual failure — *"the camera registers but no cloud arrives"*:

```bash
# Is the publisher producing anything?
docker compose logs ros2_pcd_publisher | tail -20

# Is the bridge killing its transport? (congestion — see Network above)
docker compose logs zenoh-bridge | grep -i "closing transport"

# Is the processor's subscriber flapping? announce/retire every ~1.5 s means
# Pickit is retrying a capture that never completes
docker compose logs zenoh-bridge | grep -iE "announces|retires"
```

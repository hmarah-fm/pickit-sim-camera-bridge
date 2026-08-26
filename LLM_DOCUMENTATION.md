# Pickit Sim Camera Bridge — Technical Documentation

Context, design decisions and failure modes for connecting a simulated camera to a Pickit
processor. Written for whoever (human or model) has to extend or debug this next.

---

## 1. What this is, and where the ROS 1 boundary sits

Pickit's detection pipeline runs on **ROS 1** on the processor. Simulators speak **ROS 2**.
The conversion happens **on the processor**, which runs its own `ros_bridge` node.

The consequence, which is the single most misunderstood point in this integration:

> A simulator host needs **no ROS 1 bridge**. It publishes ROS 2 topics and connects to the
> processor with a zenoh bridge. Nothing else.

You can confirm the processor-side bridge exists by watching the local bridge's log — it
announces the remote node's services:

```
zenoh_plugin_ros2dds: Remote bridge <id> announces Service Server ros_bridge/get_parameters
```

Installing ROS 1 Noetic next to Jazzy on the simulator host is possible but wrong: it
duplicates what the processor already does, requires bidirectional TCPROS/XMLRPC so the
ROS 1 master can route *back* to the simulator, needs a hand-maintained topic map, and has
no congestion control for large messages. The zenoh path needs one outbound TCP connection.

---

## 2. The contract with Pickit

Four things must be right, or Pickit either ignores the camera or misbehaves.

### 2.1 The cloud must be organized

`height > 1`, row-major pixel order, `width` × `height` preserved from the source. Pickit's
spatial indexing assumes an image-like layout. An unorganized (`1 × N`) cloud does not work.

### 2.2 The cloud must be in the optical frame

| Frame | x | y | z |
|---|---|---|---|
| Optical (what Pickit expects) | right | down | forward (depth) |
| Body (what some simulators emit) | forward (depth) | left | up |

Converting body → optical:

```
x_optical = -y_body
y_optical = -z_body
z_optical =  x_body
```

**This is not cosmetic.** With depth on the wrong axis the organized cloud becomes
degenerate for spatial indexing, and Pickit has been observed consuming all available RAM
and dying. If Pickit crashes on receiving your cloud, check this first.

Isaac Sim's Zivid camera publishes optical frame already and needs no transform. Webots'
`RangeFinder` publishes body frame and does.

### 2.3 Point layout: XYZRGB, 16 bytes

```
offset  0  float32  x
offset  4  float32  y
offset  8  float32  z
offset 12  float32  rgb      # uint32 0x00RRGGBB reinterpreted as float32
```

The RGB packing is the PCL convention. Vectorized:

```python
r, g, b = rgb_array[:, 0], rgb_array[:, 1], rgb_array[:, 2]      # uint8
packed = (r.astype(np.uint32) << 16) | (g.astype(np.uint32) << 8) | b.astype(np.uint32)
rgb_float = packed.view(np.float32)
```

Field name must be `rgb`. `rgba`, or separate `r`/`g`/`b` fields, produce
`Failed to find match for field 'rgb'` downstream.

Watch the source encoding. Webots cameras emit `bgra8` (4 bytes/pixel), so R and B must be
swapped; getting it wrong gives visibly blue-tinted parts and, more importantly, wrong
color-based detection.

Invalid points should be `NaN` on x/y/z (with `is_dense = false`), not `inf`. Zero the RGB
for those points.

### 2.4 `frame_id` has no leading slash

```
simulated_camera/simulated_camera_rgb_optical_frame     ✅
/simulated_camera/simulated_camera_rgb_optical_frame    ❌ tf2: frame_ids cannot start with '/'
```

---

## 3. Camera registration

`/pickit/camera_registrations`, type `pickit_camera_msgs/CameraMetaInfo`:

```yaml
serial: "1-simulated_camera"           # serial + namespace together identify a camera
camera_namespace: "/simulated_camera"
camera_type: 1                          # CAM_TYPE_PRIMESENSE; any valid type works
camera_source: 1                        # must be 1
rgb_optical_frame: "simulated_camera/simulated_camera_rgb_optical_frame"
root_frame: "simulated_camera/simulated_camera_link"
heartbeat_timeout_seconds: -1.0         # negative = no heartbeat, required for virtual
```

### Publish it periodically — this is the trap

**Do not** use `ros2 topic pub --once`, and **do not** rely on `TRANSIENT_LOCAL` durability.

- `--once` publishes and exits. The zenoh bridge has not yet discovered the topic, so the
  message is never routed. Adding a startup delay only narrows the race.
- `TRANSIENT_LOCAL` retained samples are not carried across the zenoh bridge, so a
  late-joining subscriber on the processor gets nothing.

Publish continuously at a low rate instead — `-r 0.2` (every 5 s) is plenty. Cheap message,
and it means Pickit re-registers automatically after a processor or bridge restart.

The same applies to any small "announce once" message you add later.

---

## 4. Transport: zenoh

### 4.1 Configuration

`config/zenoh_config.json5` does two things:

**Denies the ephemeral ROS 2 CLI nodes.** `ros2 topic echo/hz/info` create nodes named
`/_ros2cli_<pid>` and often exit abruptly; routing their service endpoints lets that
kill the zenoh transport.

```json5
deny: {
  service_clients: ["/_ros2cli_[^/]*/.*"],
  service_servers: ["/_ros2cli_[^/]*/.*"],
}
```

**Disables timestamping.** Symptom without it: `CameraInfo` arrives, ~5 MB `PointCloud2`
messages are silently dropped, logs mention `exceeding delta 500ms is rejected`. A large
message takes longer to serialize and transmit than zenoh's default timestamp tolerance.

```json5
timestamping: { drop_future_timestamp: false, enabled: { router: false, peer: false, client: false } }
```

Pin the image version (`eclipse/zenoh-bridge-ros2dds:1.9.0`). `:latest` has silently
changed behaviour between releases.

### 4.2 Congestion: the "camera connects but no cloud" failure

The most common and most confusing failure. Symptoms:

- Pickit lists the camera and shows it connected
- `CameraInfo` and the registration arrive fine
- `ros2 topic echo` for the cloud on the processor shows **nothing**
- the local bridge logs, on repeat:

```
ERROR zenoh_transport::unicast::universal::tx:
  Unable to push non droppable network message to <peer>. Closing transport!
```

- and the processor's subscriber flaps, announcing and retiring every ~1.5 s:

```
Remote bridge <id> announces Subscriber simulated_camera/depth_registered/points_3d_rectified
Remote bridge <id> retires   Subscriber simulated_camera/depth_registered/points_3d_rectified
```

**Cause.** The bridge routes reliable-QoS topics with *blocking* congestion control
(`reliable_routes_blocking`, default true). When the transmit queue fills, zenoh cannot
push a non-droppable message, so it closes the transport instead of dropping a frame.
Closing tears down the route, the next frame starts over, and no frame ever completes.
Small messages fit in the queue and keep working — hence the misleading "camera is fine,
cloud is broken" picture.

**Why the queue fills.** The payload is big:

```
640 × 480 × 16 bytes = 4.9 MB per frame
   at 2 Hz          ≈ 78 Mbit/s of reliable traffic
```

A WiFi link (observed: 13.7 ms average RTT, 30 ms peaks, heavy jitter) cannot sustain that.
A wired gigabit link can.

**Fixes, most effective first.**

1. **Use a wired connection.** Check what the route actually uses — a wired NIC that is
   `UP` but addressed on a different subnet will not be chosen, and traffic silently falls
   through to WiFi:
   ```bash
   ip route get <pickit-ip>        # which interface?
   ping -c 4 <pickit-ip>           # RTT and jitter
   ```
2. **Shrink the payload.** Halving each dimension quarters the bytes. If you do, the
   `CameraInfo` `width`/`height` and the principal point must change with it or the
   intrinsics stop matching the cloud.
3. **Lower the publish rate.** Pickit triggers captures on demand; a high continuous rate
   is rarely needed.
4. **Make the route droppable.** Set `reliable_routes_blocking: false` in the config so a
   congested route drops frames instead of closing the transport. This keeps the link alive
   so retries can succeed — a mitigation, not a cure for an undersized link.

### 4.3 RMW: FastRTPS, not CycloneDDS

Leave `RMW_IMPLEMENTATION` unset (Jazzy defaults to `rmw_fastrtps_cpp`). CycloneDDS breaks
large `PointCloud2` messages through the zenoh bridge.

FastRTPS uses shared memory for localhost traffic, which fails across Docker IPC
namespaces. **Every service that participates in DDS needs `ipc: host`** — without it
topics are discovered but no data arrives, which looks like a QoS problem and is not.

Also raise the host socket buffers if you see partial or dropped large messages:

```bash
sudo sysctl -w net.core.rmem_max=26214400
sudo sysctl -w net.core.rmem_default=26214400
sudo sysctl -w net.core.wmem_max=26214400
```

---

## 5. `CameraInfo`

Publish alongside the cloud at the same rate, with the same `frame_id`.

If your simulator publishes real intrinsics, pass them through and just rewrite the
`frame_id` — that is always better than hardcoding. When hardcoding, derive the focal
length from the camera's field of view rather than guessing:

```
f = width / (2 * tan(fov / 2))
```

For 640 px at 60° (1.0472 rad) that is **554.26**, not 500. Both "work" for a smoke test,
but a wrong focal length shows up as a systematic scale error in detected poses.

Principal point is the image centre: `cx = width/2`, `cy = height/2`.

---

## 6. Docker notes

**`ros:jazzy-ros-base` has no ROS 2 CLI.** Install `ros-jazzy-ros2cli` and
`ros-jazzy-ros2launch` explicitly, or `ros2 launch` fails at runtime.

**open3d vs the system psutil.** `pip install open3d` wants to upgrade `psutil`, but the
apt-installed `python3-psutil` has no pip `RECORD` file, so pip cannot replace it. Create
the missing file first:

```dockerfile
RUN touch $(python3 -c "import psutil, os; print(os.path.join(os.path.dirname(psutil.__file__) + '-' + psutil.__version__ + '.dist-info', 'RECORD'))")
```

Do **not** `dpkg --purge python3-psutil` — it takes `ros-jazzy-ros2cli` with it.

**`RUN source ...` fails** because Docker uses `/bin/sh`. Either set
`SHELL ["/bin/bash", "-c"]` or write `RUN bash -c "source ... && ..."`.

**open3d flattens organized clouds** on load. Read `WIDTH`/`HEIGHT` from the PCD header
*before* loading, then restore the dimensions on the output message.

---

## 7. Reusing this repo

Consumers add it as a submodule and take two things: `ros2_src/pickit_camera_msgs/` and
the zenoh bridge service plus `config/zenoh_config.json5`. They replace the publisher.

Use the **HTTPS** clone URL in `.gitmodules`. An `git@github.com:` URL fails for anyone
without an SSH key on the org even when the repo is public — this has already cost time on
a partner integration.

A submodule pins a **commit**, not a branch. Consumers do not receive fixes until someone
runs `git submodule update --remote` and commits the moved pointer. Propagation is manual.

Docker cannot `COPY` from outside the build context: if the submodule lives at
`third_party/pickit-sim-camera-bridge/`, the parent's `build.context` must be the repo root
and the `COPY` path must point into the submodule.

When adopting the submodule, **delete the parent's local copies** of `pickit_camera_msgs`
and `zenoh_config.json5`. Two copies that happen to match today is not a guarantee.

### Known drift to watch

`pickit_camera_msgs/CameraMetaInfo.msg` is a wire contract with the processor. It has been
vendored independently in at least three repositories. If detection results look wrong in a
way that smells like field misalignment, diff the message definition against the
processor's before anything else.

---

## 8. Diagnostics

Order matters — this walks the path from producer to processor and stops where it breaks.

```bash
# 1. Is the publisher producing at all?
docker compose logs ros2_pcd_publisher | tail -20

# 2. Locally, is the cloud on the wire, organized, right size?
docker compose exec ros2_pcd_publisher bash -lc \
  'source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash &&
   ros2 topic hz  /simulated_camera/depth_registered/points_3d_rectified &&
   ros2 topic echo --once --field height /simulated_camera/depth_registered/points_3d_rectified'

# 3. Did the bridge build a route? (look for "announces Subscriber")
docker compose logs zenoh-bridge | grep -iE "announces|retires" | tail -20

# 4. Is the transport being killed? (congestion — see §4.2)
docker compose logs zenoh-bridge | grep -i "closing transport"

# 5. Is the link good enough?
ip route get <pickit-ip>
ping -c 10 <pickit-ip>

# 6. On the processor: does the cloud arrive?
ros2 topic hz /simulated_camera/depth_registered/points_3d_rectified
```

Note that step 2 uses the ROS 2 CLI, which the bridge config deliberately excludes from
routing. That is intentional and does not affect the check.

### Reading the symptoms

| Symptom | Look at |
|---|---|
| Camera never appears in Pickit | §3 — registration published once instead of periodically |
| Camera connects, no cloud | §4.2 — congestion closing the transport |
| Pickit consumes all RAM and dies | §2.2 — depth on the wrong axis |
| Topics discovered, no data, all local | §4.3 — missing `ipc: host` |
| `CameraInfo` arrives, cloud silently dropped | §4.1 — timestamping enabled |
| `Failed to find match for field 'rgb'` | §2.3 — field name or layout |
| `frame_ids cannot start with '/'` | §2.4 |
| Colors look swapped | §2.3 — source encoding is probably `bgra8` |
| Detected poses off by a consistent scale | §5 — focal length |

---

## 9. History

This repository consolidates work that was previously spread across branches of
`pickit_ros2_virtual_camera` (the PCD virtual camera and, on `lan-connection`, the zenoh
bridge) and duplicated into `pickit-webots-simulator`.

Two lessons from that period are worth keeping:

- The zenoh transport lived only on a non-default branch for months. A partner starting
  from the default branch found a CycloneDDS single-machine example, concluded that
  reaching a processor required Pickit's ROS 1 bridge, and built toward that. **What is on
  the default branch is what people will build on.**
- The same config was copied into three repositories and drifted (a pinned image version in
  one, `:latest` in another). Hence the submodule approach in §7.

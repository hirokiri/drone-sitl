# Drone SITL

A **Software-In-The-Loop (SITL)** simulation of a multirotor drone that keeps
flying and holding position **after losing its GNSS/GPS signal**, by estimating
its global position from its camera via **visual map-matching**.

- **Autopilot:** PX4 SITL · **Simulator:** Gazebo Jetty · **Middleware:** ROS 2 Lyrical
- **Perf core:** Rust (perception / estimation) · **Glue:** Python (orchestration, analysis)
- **Environment:** Podman container (`scripts/dev.sh`), workflows via a `Makefile` run inside it (dev tooling via `mise`)

> 📄 Full specification: [`docs/specs/overview.md`](docs/specs/overview.md)

## How it works

Gazebo simulates the drone and its sensors (GNSS, camera, LiDAR, IMU, baro). PX4
SITL runs the autopilot and talks to ROS 2 over the uXRCE-DDS bridge. A **Rust
map-matching node** matches the live camera view against a pre-built,
georeferenced map to recover a **global position**, which is fused into PX4's
**EKF2** as external vision. When a **Python GNSS-loss injector** degrades or
drops GNSS, the drone falls back to IMU + visual map-matching and keeps flying.

See the [system diagram and data flow](docs/specs/overview.md#3-system-overview).

## Prerequisites

- [Podman](https://podman.io/) with `podman compose` (or Docker Compose)
- A Linux host with a Wayland or X11 display for the Gazebo / RViz GUIs
  (optional: `headless:=true` runs the simulator without a GUI)
- `make`

Everything else (ROS 2, Gazebo, PX4, Rust, Python) lives inside the container.

## Quickstart

On the host, build the image, start the dev container and open a shell in it
(on a Wayland desktop this also wires your display into it):

```bash
scripts/dev.sh shell
```

Everything below runs **inside the container**:

```bash
# Build the ROS 2 workspace
make build
# Build the feature map of the world the visual matcher works from (once,
# and again whenever the world's orthophoto changes)
make map

# Launch the simulator only (Gazebo + PX4 SITL + uXRCE-DDS agent) ...
make sim
# ... or the full stack (each of these includes the simulator; only one of
# the three can run at a time)
make run
# ... or fly the demo mission: arm -> takeoff -> waypoints -> land, then the
# launch exits. The scenario is drone_mission/config/demo_mission.yaml, which
# drops GNSS 30 s after takeoff; fly another with
# `make mission SCENARIO=/path/to/scenario.yaml`
make mission
# ... then turn the flight it recorded (runs/latest) into metrics and a plot
make report

# With one of those running, in a second shell: arm and disarm the drone
# from ROS 2 to check the whole chain (ROS 2 <-> PX4 <-> Gazebo)
make arm-check

# Stop whichever of those is running
make stop
```

`make sim` starts Gazebo with the `fields` world (farmland paved with a
georeferenced orthophoto), spawns the `x500_sitl` quadrotor (PX4's `x500`
with this project's sensor wiring and a downward camera) and bridges PX4 to
ROS 2 (`ros2 topic list` shows `/fmu/in/*` and `/fmu/out/*`). Defaults (world,
model, PX4 parameter overrides) are in
`ros2_ws/src/drone_bringup/config/sim.yaml`. PX4 flight logs (`.ulg`) are
written to `/tmp/drone-sitl/px4/log` in the container.

### Scenarios and GNSS loss

A scenario file describes a whole run: the mission plan, when and how GNSS is
taken away, and the RNG seed. Three ship in
`ros2_ws/src/drone_mission/config/`:

| Scenario | GNSS | What happens today |
|----------|------|--------------------|
| `demo_mission.yaml` (default) | dropout, 30–70 s after takeoff | PX4 loses its position 5 s into the dropout and lands blind; the mission fails |
| `degrade_mission.yaml` | noisy, wandering position for the same 40 s | the mission completes, flown metres off the plan |
| `baseline_mission.yaml` | healthy throughout | the mission completes |

The `gnss_injector` node applies the schedule: the simulated receiver's output
reaches PX4 only through it. Every `make mission` is recorded to
`runs/<timestamp>/flight.csv` (PX4's estimate next to simulator ground truth);
`make report` writes `report.json` and `report.png` next to it, for the last
run or for `RUN=runs/<dir>`.

### Visual map-matching

`make run` and `make mission` also start the `visual_matcher` node (Rust),
provided `make map` has built `maps/fields.fmap`. For every frame of the
downward camera it looks for the place on the map showing the same ground
and publishes the vehicle's position as `/visual_matcher/pose` (metres east /
north of the map origin) and `/visual_matcher/fix` (latitude / longitude). It
uses PX4's height and attitude but no GNSS, and it is **not yet fused** into
PX4's estimate: today it is measured, not flown on. Each mission records its
fixes next to ground truth in `runs/<run>/visual.csv`, and `make report`
adds the matcher's availability and accuracy and a `visual.png`.

Above 10 m in the `fields` world it locates 98–100 % of the frames, 0.2–0.3 m
RMSE from the truth; near the ground a frame shows too little of it to be
located.

To try a single picture against the map without flying:

```bash
cd ros2_ws && cargo run --release -p map_builder -- \
    locate ../maps/fields.fmap /path/to/frame.png --height 20
```

PX4, the uXRCE-DDS agent and `px4_msgs` are built into the image. If
`make sim` reports that PX4 is missing, your image predates them: rebuild it
on the host with `scripts/dev.sh down && scripts/dev.sh up` (the first build
compiles PX4 and takes several minutes).

Run `make help` to see all targets. The Makefile only runs inside the dev
container; on the host it refuses and prints how to get in. The container
itself is managed from the host with `scripts/dev.sh`:

| Command | What it does |
|---------|--------------|
| `scripts/dev.sh up` | build the image and start the container (detects the GUI display) |
| `scripts/dev.sh shell` | open a shell in the container, starting it if needed |
| `scripts/dev.sh exec CMD...` | run one command in it, e.g. `scripts/dev.sh exec make build` |
| `scripts/dev.sh down` | stop and remove the container |
| `scripts/dev.sh gui-env` | only write the detected GUI settings to `.env` (used by the VS Code dev container) |

A VS Code dev container (`.devcontainer/`) works too: use its terminal.

## Repository layout

```text
docs/specs/     Specification documents (start with overview.md)
ros2_ws/src/    ROS 2 packages (Rust perception + Python orchestration,
                Gazebo models and worlds in drone_sim)
maps/           Offline-built georeferenced feature maps
runs/           Flight logs and reports of recorded missions (git-ignored)
tools/          Offline pipelines (map builder, world orthophoto generator)
compose.yaml         Podman Compose dev/sim environment
Containerfile        Dev/sim image (container runtime = source of version truth)
rust-toolchain.toml  Pinned Rust toolchain (rustup)
mise.toml            Dev tools (pre-commit, linters) for host and container
Makefile             Developer workflow entrypoints (run inside the container)
scripts/dev.sh       Host-side dev container control (up / shell / exec / down)
```

> The `ros2_ws/`, `maps/`, and `tools/` trees are the planned layout
> from the spec and are populated as components land — see the
> [milestones](docs/specs/overview.md#10-milestones-indicative).

## GUI (Gazebo / RViz) notes

Qt GUIs (Gazebo, RViz) use X11 first and fall back to Wayland
(`QT_QPA_PLATFORM=xcb;wayland` in `compose.yaml`). Gazebo's GUI requires X11:
on native Wayland its render engine fails to initialise, so on a Wayland
desktop it runs through Xwayland.

- **Wayland desktop (GNOME etc.):** nothing to do. `scripts/dev.sh up` finds your
  Xwayland server (display and per-session cookie file) and your compositor
  socket, and mounts them into the container, so no `xhost` step is needed.
  It also works from a tty/SSH shell on the same machine. Override with
  `DISPLAY=:1 XAUTH_FILE=/path/to/cookie scripts/dev.sh up`. Mounts are fixed when the
  container is created, so run `scripts/dev.sh down && scripts/dev.sh up` after logging into a
  new graphical session (Xwayland gets a new cookie file each login).
- **Plain X11 session:** `scripts/dev.sh up` uses your shell's `$DISPLAY` and
  `$XAUTHORITY` (or `~/.Xauthority`). If neither cookie exists, run
  `xhost +local:` on the host instead (rootless Podman may need
  `xhost +SI:localuser:root`).
- **VS Code dev container:** `.devcontainer/devcontainer.json` runs
  `scripts/dev.sh gui-env` on the host before creating the container. It does
  the same detection as `up` and writes the result to a git-ignored `.env`
  that compose reads. After logging into a new graphical session, use
  "Dev Containers: Rebuild Container".
- **No display at all:** `ros2 launch drone_bringup sim.launch.py
  headless:=true` runs the Gazebo server without the GUI. The cameras then
  render off-screen (EGL), so this also works over SSH with no X server.

`scripts/dev.sh up` passes `/dev/dri` into the container for GPU-accelerated
rendering (Intel/AMD via Mesa) when your user can open a render node
(`/dev/dri/renderD*`). If it cannot, `up` says so and Gazebo renders in
software (llvmpipe), which is slow but works. To get the GPU, add the user to
the groups that own the nodes and log in again:

```sh
sudo usermod -aG render,video "$USER"
```

NVIDIA hosts additionally need the NVIDIA Container Toolkit / CDI setup.
Changes take effect only after the container is recreated (`scripts/dev.sh down
&& scripts/dev.sh up`, or "Rebuild Container" in VS Code).

## Development

- Format / lint: `make fmt` · `make lint` (ruff, `cargo fmt`, `cargo clippy`)
- Test: `make test` (`cargo test`, then `colcon test`)
- Contributor & agent conventions: [`AGENTS.md`](AGENTS.md)

### Git & SSH inside the container

`compose.yaml` mounts your host git/SSH configuration **read-only** into the
container (which runs as `root`, so paths land under `/root`):

| Host | Purpose |
|------|---------|
| `~/.ssh` | keys, `config`, `known_hosts` |
| `~/.gitconfig` | identity, aliases, credential helpers |
| `~/.config/gh`, `~/.git-credentials` | tokens for the `gh` / `store` credential helpers |
| `$SSH_AUTH_SOCK` | forwarded `ssh-agent` (passphrase-protected / hardware keys) |

`gh` and `openssh-client` are installed in the image, so `git commit` /
`git push` (HTTPS or SSH) and private `cargo` git dependencies work inside
the container exactly as on the host. Notes:

- Every path in the table must exist on the host or the bind mount fails;
  `touch ~/.git-credentials` / `mkdir -p ~/.config/gh` if you don't use them.
- Start the agent and `ssh-add` your key **before** `scripts/dev.sh up`; the socket path
  is captured when the container is created. Without an agent, ssh falls back
  to the key files in `~/.ssh`.
- `~/.ssh` is read-only, so ssh cannot append to `known_hosts` for hosts you
  have never connected to from the host. Connect once from the host first.
- GPG commit signing is not set up in the image.

### Tools inside the container

Besides the ROS 2 / Rust / Python toolchains, the image ships `tmux`, `git`,
`gh`, `mise` and the **Claude Code CLI** (`claude`). Your host `~/.claude` and
`~/.claude.json` are mounted read-write, so `claude` inside the container is
already logged in and shares settings, plugins and memory with the host.
`mise` is activated in interactive shells and trusts the repo's `mise.toml`;
run `mise install` once to fetch pre-commit and the linters (they persist in
the `drone-sitl-mise` volume). `mise.toml` must never pin python or rust — the
system Python belongs to ROS 2 and Rust comes from `rust-toolchain.toml`.

## Status

Milestones M0–M3 of [`docs/specs/overview.md`](docs/specs/overview.md) are
done: the stack runs, flies a mission, loses GNSS on a schedule, and
estimates its position from the camera to about 0.2 m. Feeding that estimate
into EKF2 so the drone keeps flying without GNSS (M4) is next; until then a
GNSS dropout still ends in PX4's failsafe landing.

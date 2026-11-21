# Drone SITL — developer workflow entrypoints.
#
# This Makefile runs INSIDE the dev container. Get there from the host with
#
#   scripts/dev.sh shell             # start the container if needed + shell
#   scripts/dev.sh exec make build   # or run a single target from the host
#
# or open the repo in a VS Code dev container. The container itself (image,
# start/stop, GUI wiring) is managed by scripts/dev.sh, not by make.
#
#   make help        # list targets
#   make build       # colcon build the ROS 2 workspace
#   make map         # build the feature map of the world (once, and after
#                    # changing the world's orthophoto)
#   make sim         # launch Gazebo + PX4 SITL + uXRCE-DDS agent
#   make run         # bring up the full ROS 2 stack
#   make mission     # fly the demo mission (SCENARIO=<file> for another)
#   make report      # metrics + plot of the last mission (RUN=<dir> for another)
#   make arm-check   # arm + disarm the running sim's drone from ROS 2
#   make stop        # stop a running sim/run/mission
#   make test        # run tests
#   make fmt lint    # format / lint Rust + Python
#   make clean       # remove build artifacts

# DRONE_SITL_CONTAINER is set by the Containerfile.
ifndef DRONE_SITL_CONTAINER
define OUTSIDE_HINT
make: this Makefile runs inside the dev container, not on the host.

Open a shell in the container (starts it if needed), then run make there:
    scripts/dev.sh shell
    make $(or $(MAKECMDGOALS),help)

Or run it once from the host:
    scripts/dev.sh exec make $(or $(MAKECMDGOALS),help)

VS Code: "Dev Containers: Reopen in Container", then use its terminal.
endef
$(info $(OUTSIDE_HINT))
$(error not inside the dev container)
endif

WS ?= ros2_ws

# Recipes run in a bash login shell so /etc/profile.d (ROS 2 underlay, mise)
# is sourced even when make is started from a non-login `podman exec`.
SHELL       := /bin/bash
.SHELLFLAGS := -lc

.DEFAULT_GOAL := help

.PHONY: help
help: ## Show this help
	@grep -hE '^[a-zA-Z0-9_.-]+:.*?## ' $(MAKEFILE_LIST) \
		| awk 'BEGIN{FS=":.*?## "}{printf "  \033[36m%-12s\033[0m %s\n", $$1, $$2}'

# --- Build ----------------------------------------------------------------
.PHONY: build map
build: ## colcon build the ROS 2 workspace
	cd $(WS) && colcon build --symlink-install

# The feature map the visual matcher locates camera frames in, built offline
# from the orthophoto the world is paved with (drone_sim/models/<world>_ortho).
# Launch files look for it at maps/<world>.fmap.
WORLD ?= fields
map: ## Build the feature map of the world (WORLD=<name>; default: fields)
	cd $(WS) && cargo run --release --locked --package map_builder -- build \
		src/drone_sim/models/$(WORLD)_ortho/georef.json $(abspath maps/$(WORLD).fmap)

# --- Run ------------------------------------------------------------------
# Targets that run our own packages must also source the workspace overlay,
# which exists only after `make build`. QT_QPA_PLATFORM mirrors compose.yaml
# (X11 first — Gazebo needs it — Wayland fallback) so GUIs work in containers
# started before that setting existed; an explicit value in the environment
# wins.
ROS_ENV = if [ -f $(WS)/install/setup.bash ]; then source $(WS)/install/setup.bash; \
          else echo "make $@: $(WS)/install not found; run \`make build\` first." >&2; exit 1; fi; \
          export QT_QPA_PLATFORM="$${QT_QPA_PLATFORM:-xcb;wayland}";

# Gazebo allows one server per world name and PX4 one instance, so a second
# `make sim/run/mission` only produces cryptic errors ("Another world of the
# same name is running", "PX4 server already running"). Refuse up front and
# point at `make stop`.
SIM_GUARD = if ps -eo stat=,comm= | awk '$$1 !~ /^Z/ && ($$2 == "gz-sim-main" || $$2 == "px4") {f=1} END {exit !f}'; then \
              echo "make $@: a simulator is already running (only one at a time); stop it with \`make stop\`." >&2; exit 1; fi;

# Patterns anchored at the start of the command line so they cannot match the
# shell running this recipe. SIM_RE covers the simulator processes a launch
# starts: Gazebo, PX4 SITL and the uXRCE-DDS agent.
LAUNCH_RE = ^/usr/bin/python3 /opt/ros/[^ ]*/bin/ros2 launch
SIM_RE    = ^(/opt/ros/[^ ]*/gz-sim-|[^ ]*/bin/px4 |MicroXRCEAgent )

# Each mission is recorded into a directory of its own under runs/, named
# after the time it started; RUN=<dir> chooses another. runs/latest points at
# the most recent one.
RUNS_DIR ?= runs
RUN      ?= $(RUNS_DIR)/$(shell date +%Y%m%d-%H%M%S)

.PHONY: sim run mission report arm-check stop
sim: ## Launch Gazebo + PX4 SITL + uXRCE-DDS agent
	$(ROS_ENV) $(SIM_GUARD) ros2 launch drone_bringup sim.launch.py

run: ## Bring up the full ROS 2 stack (sim + perception + estimation)
	$(ROS_ENV) $(SIM_GUARD) ros2 launch drone_bringup bringup.launch.py

# SCENARIO=<file> flies another scenario than the demo; LAUNCH_ARGS passes
# further launch arguments (e.g. LAUNCH_ARGS=headless:=true).
mission: ## Fly the demo mission: arm, take off, waypoints, land
	$(ROS_ENV) $(SIM_GUARD) mkdir -p $(RUN) && ln -sfn $(abspath $(RUN)) $(RUNS_DIR)/latest && \
	ros2 launch drone_mission demo_mission.launch.py run_dir:=$(abspath $(RUN)) \
		$(if $(SCENARIO),scenario:=$(abspath $(SCENARIO))) $(LAUNCH_ARGS)

# The last mission unless RUN=<dir> is given.
report: ## Metrics + plot of a recorded mission (RUN=<dir>; default: the last)
	$(ROS_ENV) ros2 run drone_eval report $(if $(filter command line,$(origin RUN)),$(RUN),$(RUNS_DIR)/latest)

arm-check: ## Arm + disarm the running sim's drone from ROS 2
	$(ROS_ENV) ros2 run drone_bringup arm_check

# Interrupt the launch (it shuts its processes down), then terminate any
# simulator process that outlived it.
stop: ## Stop a running sim/run/mission
	@pids=$$(pgrep -f "$(LAUNCH_RE)"); n=0; \
	if [ -n "$$pids" ]; then n=1; kill -INT $$pids; \
	  for i in $$(seq 15); do pgrep -f "$(LAUNCH_RE)" >/dev/null || break; sleep 1; done; fi; \
	if pgrep -f "$(SIM_RE)" >/dev/null; then n=1; pkill -TERM -f "$(SIM_RE)"; sleep 2; fi; \
	if pgrep -f "$(SIM_RE)" >/dev/null; then echo "make stop: simulator still running" >&2; exit 1; \
	elif [ $$n = 1 ]; then echo "make stop: simulator stopped."; \
	else echo "make stop: nothing was running."; fi

# --- Quality --------------------------------------------------------------
.PHONY: test fmt lint
# The cargo steps run before the workspace overlay is sourced: r2r rebuilds
# its message bindings whenever AMENT_PREFIX_PATH changes, and this way it
# sees the same one as in `make build`.
test: ## Run Rust + Python + ROS 2 tests
	cd $(WS) && cargo test --locked
	$(ROS_ENV) cd $(WS) && colcon test && colcon test-result --verbose

fmt: ## Format Rust (cargo fmt) and Python (ruff format)
	cd $(WS) && cargo fmt --all && ruff format . ../tools

lint: ## Lint Rust (clippy) and Python (ruff)
	cd $(WS) && cargo clippy --locked --all-targets -- -D warnings && ruff check . ../tools

# --- Housekeeping ---------------------------------------------------------
.PHONY: clean
clean: ## Remove ROS 2 / cargo build artifacts
	cd $(WS) && rm -rf build install log && cargo clean

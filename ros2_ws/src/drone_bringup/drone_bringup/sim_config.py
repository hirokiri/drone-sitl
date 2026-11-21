"""Simulation launch defaults, loaded from config/sim.yaml.

The launch files of this repo expose the same simulator arguments (world,
headless, model, airframe). They all take their defaults from here so the
values live in one config file instead of being repeated as literals in each
launch file. Two more arguments ride along with them, passed down by every
launch file without a default in sim.yaml: `scenario` (read by the GNSS-loss
injector in the simulator; none means GNSS stays healthy) and `map` (the
feature map the visual matcher locates camera frames in; by default the one
`make map` builds for the world).
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument

_DESCRIPTIONS = {
    "world": "Gazebo world file (name resolvable by gz, or a path). "
    "The file stem must equal the world name inside it.",
    "headless": "Run the Gazebo server only, without the GUI.",
    "model": "Gazebo model PX4 spawns (drone_sim's or PX4's model directory).",
    "airframe": "PX4 airframe (SYS_AUTOSTART) flown on the model.",
}
SCENARIO_ARGUMENT = "scenario"
MAP_ARGUMENT = "map"
# Where `make map` puts the feature map of a world, relative to the directory
# the launch is started from (the repo root, for the Makefile).
MAPS_DIR = Path("maps")


def default_map_path(world: str) -> Path:
    """The feature map `make map` builds for `world` (a file name or path)."""
    return MAPS_DIR / f"{Path(world).stem}.fmap"


def _load() -> tuple[Path, dict]:
    path = Path(get_package_share_directory("drone_bringup")) / "config" / "sim.yaml"
    return path, yaml.safe_load(path.read_text())


def load_px4_params() -> dict[str, str]:
    """Return the PX4 parameter overrides (name -> value) from sim.yaml."""
    path, config = _load()
    if "px4_params" not in config:
        raise KeyError(f"{path}: missing key 'px4_params'")
    return {name: str(value) for name, value in config["px4_params"].items()}


def load_sim_config() -> dict[str, str]:
    """Return the simulator defaults as launch-argument strings."""
    path, config = _load()
    missing = _DESCRIPTIONS.keys() - config.keys()
    if missing:
        raise KeyError(f"{path}: missing keys {sorted(missing)}")
    return {
        name: str(config[name]).lower()
        if isinstance(config[name], bool)
        else str(config[name])
        for name in _DESCRIPTIONS
    }


def declare_sim_arguments(scenario_default="") -> list[DeclareLaunchArgument]:
    """Declare the simulator launch arguments with defaults from sim.yaml.

    `scenario_default` is the scenario file used when none is given; empty
    means no scenario (GNSS stays healthy).
    """
    defaults = load_sim_config()
    return [
        *(
            DeclareLaunchArgument(
                name, default_value=defaults[name], description=_DESCRIPTIONS[name]
            )
            for name in _DESCRIPTIONS
        ),
        DeclareLaunchArgument(
            SCENARIO_ARGUMENT,
            default_value=scenario_default,
            description="Scenario YAML (mission plan, GNSS-loss schedule, seed).",
        ),
        DeclareLaunchArgument(
            MAP_ARGUMENT,
            default_value="",
            description="Feature map for the visual matcher "
            f"(default: {MAPS_DIR}/<world>.fmap under the current directory).",
        ),
    ]


def sim_argument_names() -> list[str]:
    """Names of the simulator launch arguments, for pass-through includes."""
    return [*_DESCRIPTIONS, SCENARIO_ARGUMENT, MAP_ARGUMENT]

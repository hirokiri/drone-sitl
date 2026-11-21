"""The vehicle model keeps the wiring the rest of the stack relies on."""

import json
import xml.etree.ElementTree as ET
from pathlib import Path

MODELS = Path(__file__).resolve().parents[1] / "models"
WORLDS = Path(__file__).resolve().parents[1] / "worlds"


def _model(name: str) -> ET.Element:
    return ET.parse(MODELS / name / "model.sdf").getroot().find("model")


def test_every_model_has_a_config():
    for sdf in MODELS.glob("*/model.sdf"):
        assert (sdf.parent / "model.config").is_file(), sdf.parent.name


def test_gnss_is_tapped_not_wired_to_px4():
    sdf = (MODELS / "x500_sitl" / "model.sdf").read_text()
    root = ET.fromstring(sdf.replace("experimental:", "experimental_"))
    sensor = root.find(".//sensor[@name='navsat_sensor']")
    assert sensor.get("action") == "replace"
    assert sensor.findtext("topic") == "navsat_raw"


def test_ground_truth_stays_off_the_topics_px4_reads():
    plugin = _model("x500_sitl").find("plugin")
    for tag in ("odom_topic", "odom_covariance_topic", "tf_topic"):
        assert plugin.findtext(tag).startswith("/sim/ground_truth/"), tag


def test_vehicle_carries_a_downward_camera():
    model = _model("x500_sitl")
    link = model.find("link[@name='camera_link']")
    sensor = link.find("sensor[@type='camera']")
    assert sensor.findtext("topic") == "camera/down/image"
    # Pitched a quarter turn: the optical axis points down.
    assert link.findtext("pose").split()[4].startswith("1.5707")
    joint = model.find("joint[@name='camera_joint']")
    assert joint.get("type") == "fixed" and joint.findtext("child") == "camera_link"


def test_worlds_are_named_after_their_files():
    worlds = list(WORLDS.glob("*.sdf"))
    assert worlds, "drone_sim should ship a world"
    for sdf in worlds:
        # PX4 attaches to the world by name, derived from the file name.
        assert ET.parse(sdf).getroot().find("world").get("name") == sdf.stem


def test_orthophoto_georeference_matches_the_ground_model():
    georef = json.loads((MODELS / "fields_ortho" / "georef.json").read_text())
    assert (MODELS / "fields_ortho" / georef["image"]).is_file()
    visual = _model("fields_ortho").find(".//visual[@name='orthophoto']")
    size_m = [float(v) for v in visual.findtext("geometry/plane/size").split()]
    width_m = georef["width_px"] * georef["metres_per_pixel"]
    height_m = georef["height_px"] * georef["metres_per_pixel"]
    assert size_m == [width_m, height_m]
    # The photo is centred on the world origin, like the plane showing it.
    assert (georef["centre_east_m"], georef["centre_north_m"]) == (0.0, 0.0)
    assert visual.find("pose") is None
    world = ET.parse(WORLDS / "fields.sdf").getroot().find("world")
    origin = world.find("spherical_coordinates")
    assert float(origin.findtext("latitude_deg")) == georef["origin_latitude_deg"]
    assert float(origin.findtext("longitude_deg")) == georef["origin_longitude_deg"]

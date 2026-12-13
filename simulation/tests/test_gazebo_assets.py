import pathlib
import xml.etree.ElementTree as ET

import yaml

GZ = pathlib.Path(__file__).resolve().parents[1] / "gazebo"
MODEL = GZ / "models" / "tokos_printer" / "model.sdf"
WORLD = GZ / "worlds" / "printer_lab.sdf"
BRIDGE = GZ / "config" / "bridge.yaml"


def _model():
    return ET.parse(MODEL).getroot().find("model")


def test_joints_and_limits_match_the_controller_mapping():
    joints = {j.get("name"): j for j in _model().findall("joint")}
    for name in ("x_joint", "y_joint", "z_joint"):
        assert joints[name].get("type") == "prismatic"
    def limits(name):
        lim = joints[name].find("axis/limit")
        return float(lim.find("lower").text), float(lim.find("upper").text)
    assert limits("x_joint") == (-0.11, 0.11)
    assert limits("y_joint") == (-0.11, 0.11)
    assert limits("z_joint") == (0.0, 0.25)


def test_every_link_has_mass_and_every_joint_has_valid_ends():
    model = _model()
    links = {l.get("name") for l in model.findall("link")}
    for l in model.findall("link"):
        assert float(l.find("inertial/mass").text) > 0
    for j in model.findall("joint"):
        parent, child = j.find("parent").text, j.find("child").text
        assert parent == "world" or parent in links
        assert child in links


def test_controller_topics_are_bridged_and_camera_topic_matches():
    model = _model()
    bridge = yaml.safe_load(BRIDGE.read_text())
    gz_topics = {b["gz_topic_name"] for b in bridge}
    cmd_topics = {p.find("topic").text for p in model.findall("plugin")
                  if p.get("name").endswith("JointPositionController")}
    assert cmd_topics == {"/tokos/x/cmd_pos", "/tokos/y/cmd_pos", "/tokos/z/cmd_pos"}
    assert cmd_topics <= gz_topics
    cam = model.find("link/sensor[@name='bed_camera']/topic").text
    assert cam in gz_topics
    state = [p.find("topic").text for p in model.findall("plugin")
             if p.get("name").endswith("JointStatePublisher")][0]
    assert state in gz_topics
    for b in bridge:
        assert b["direction"] in ("GZ_TO_ROS", "ROS_TO_GZ", "BIDIRECTIONAL")


def test_nozzle_touches_bed_at_zero_and_world_includes_the_model():
    model = _model()
    pose = lambda n: [float(v) for v in model.find(f"link[@name='{n}']/pose").text.split()]
    nozzle_z = pose("nozzle")[2]
    nozzle_h = float(model.find("link[@name='nozzle']/visual/geometry/box/size").text.split()[2])
    bed_top = pose("bed")[2] + float(model.find("link[@name='bed']/visual/geometry/box/size").text.split()[2]) / 2
    assert abs((nozzle_z - nozzle_h / 2) - bed_top) < 1e-9
    world = ET.parse(WORLD).getroot()
    assert world.find("world/include/uri").text == "model://tokos_printer"
    assert world.find("world").get("name") == "printer_lab"

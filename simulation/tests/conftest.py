import pathlib
import sys

SRC = pathlib.Path(__file__).resolve().parents[1] / "ros2_ws" / "src"
for pkg in ("printer_plant", "sensor_emulator", "controller_emulator", "fault_injector", "vision_emulator"):
    sys.path.insert(0, str(SRC / pkg))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "tools" / "protocol-testing"))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

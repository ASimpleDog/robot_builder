"""Parametric robots for design-to-learning studies.

One spec describes a robot at the level of its mechanism: motors as three coaxial cylinders, links between them,
and the parameters that set every length. From it the package makes the MuJoCo model, the URDF and the scripts
that build the same robot in Autodesk Fusion. ``Design`` is the entry point for Python code.
"""

from importlib.metadata import PackageNotFoundError, version

from .catalog import find_motors, find_robots, list_motors, load_motor
from .compose import JointSpec, LinkSpec, RobotSpec
from .design import Design, write_designs
from .mjcf import build, keypoints
from .spec import SpecError, list_robots, load_spec, register_spec, resolve

try:
    __version__ = version("robot-bones")
except PackageNotFoundError:  # running from a source tree that is not installed
    __version__ = "0.0.0"

__all__ = [
    "Design",
    "JointSpec",
    "LinkSpec",
    "RobotSpec",
    "SpecError",
    "__version__",
    "build",
    "find_motors",
    "find_robots",
    "keypoints",
    "list_motors",
    "list_robots",
    "load_motor",
    "load_spec",
    "register_spec",
    "resolve",
    "write_designs",
]

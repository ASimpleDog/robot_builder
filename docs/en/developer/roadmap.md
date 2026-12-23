# Status and roadmap

## What works

- Robot files, `RobotSpec` and `Design`: 11 built-in robots, formulas, templates, presets, optional parts.
- The motor library with the RobStride series, and the search for motors and robots by conditions.
- MJCF, URDF, actuator tables, batches with a standing test, the Isaac Lab module as text.
- The Fusion scripts and the Fusion add-in, with straight, curved and bent rods, and the return path for values.
- The web viewer in English and Chinese, with a browser simulation for quadrupeds and a page for the motor library.
- The MCP server.

The test suite has about 270 tests. It builds each robot, compares the benchmark robots with their source data,
reads each URDF back into MuJoCo, runs the browser simulation in Node.js and tests the Fusion part list without Fusion.

## Requirements

| Part | Needs |
| --- | --- |
| Python package | Python 3.11 or later and MuJoCo 4.2 or later. |
| Fusion scripts and add-in | Autodesk Fusion. Both were written with Fusion 2707 on macOS. |
| Isaac Lab module | Isaac Lab. The module uses the field names of version 2.3.2. |
| Viewer | A browser with WebGL 2 and WebAssembly. |

## Next

1. Train a policy on a batch and report which design values matter.
2. Motors of more vendors in the library.
3. The USD conversion for Isaac Lab scenes with mixed designs.
4. A balance controller for bipeds and the humanoid in the viewer.
5. A faster Fusion build for robots with many joints.

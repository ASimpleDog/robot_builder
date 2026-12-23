# Troubleshooting

## `spec error: ... unknown parameter`

The name is not a parameter of this robot. The message lists the names that the robot has.
`bones list` shows the robots, and `Design.load(name).params` shows the parameters of one robot.

## `pip` finds no version of `mujoco`

The package needs Python 3.11 or later, because MuJoCo 4.2 has no wheels for older versions.
Make an environment with a newer Python, for example `uv venv --python 3.12`.

## `bones serve` stops with "Address already in use"

A different program uses port 8765. Use a different port: `bones serve --port 8770`.

## `bones mcp` asks for the "mcp" package

Install the extra: `python3 -m pip install "robot-bones[mcp]"`.

## The robot lies on its side in Fusion

The design uses the axes of the robot file, with z up. Set the default modelling orientation of Fusion to Z up, then run the build script in a new design.

## The Fusion build stops before the end

Run the script again with the unfinished design open. The script continues with the joints that are missing.
If the message is "The build stopped" with an error text, keep the text: it names the part that failed.

## `from-fusion` returns exit code 1

The key points of Fusion and of MuJoCo differ by more than the tolerance. The usual causes are:

- The robot file changed after you wrote the scripts. Write the scripts again and build a new design.
- A part was moved by hand in Fusion. Only user parameters come back, so the two sides no longer agree.

The output names the key point with the largest distance.

## The skin is in the wrong position

A [skin](robots.md) fits only at the dimensions of the source robot. Build without `--skin` after you change parameters.

## A design fails the standing test

The standing test uses the exported servo gains and no balance controller.
A design with long legs or a high trunk can fall. Remove it from the batch with the `stand_ok` column, or lower `spread`.

## The simulation tests are skipped

`tests/test_sim.py` needs Node.js 22 or later. Without it, pytest skips these tests.

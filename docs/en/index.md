# Bones documentation

bones describes a robot by its mechanism: where each motor sits, where each axis points and how long each link is.
A motor is three coaxial cylinders. A link is a ball and a rod, an L-shaped plate or a box. Each dimension is a parameter.

From one description, the package writes:

- a MuJoCo model (MJCF) and a URDF with an actuator table;
- batches of designs with different dimensions, for learning experiments;
- scripts that build the same robot in Autodesk Fusion, with the same parameters.

You make and change robots in Python or in a YAML file. The web viewer shows the result.

The documentation has three parts. Each part is for one type of reader.

- [User guide](user/index.md): how to install and use the package.
- [Developer guide](developer/index.md): how the package works and how to change it.
- [Agent guide](agents/index.md): instructions for AI agents that use or change the package.

The [glossary](glossary.md) gives the English name and the Chinese name of each term.

```{toctree}
:hidden:

user/index
developer/index
agents/index
glossary
```

```{toctree}
:hidden:
:caption: Reference

apidocs/index
```

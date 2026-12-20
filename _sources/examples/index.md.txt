# Examples

Runnable programs from
[`examples/`](https://github.com/algaves/pybox3d/tree/main/examples). Pair
them with the [Tutorials](../tutorials/index.md) for explanations of each
concept.

Run any example with:

```sh
uv run python examples/<name>.py
```

| Demo | File | What it shows |
|---|---|---|
| [Falling box](falling-box.md) | `examples/falling_box_demo.py` | World, body, and step API |
| [Pendulum joint](pendulum.md) | `examples/pendulum_joint_demo.py` | `DistanceJoint` anchor and bob pendulum |
| [Joint chain](joint-chain.md) | `examples/joint_chain_demo.py` | Multiple joints in sequence |
| [Dumbbell](dumbbell.md) | `examples/dumbbell_demo.py` | Two free bodies with no static anchor |
| [Joint types](joint-types.md) | `examples/joint_types_demo.py` | Spherical, motorized Revolute, and Weld in one rig |
| [Character mover](character-mover.md) | `examples/character_mover_demo.py` | Kinematic move-and-slide outside `World` dynamics |
| [Debug draw](debug-draw.md) | `examples/debug_draw_demo.py` | Wireframe, contact, and joint-anchor data |

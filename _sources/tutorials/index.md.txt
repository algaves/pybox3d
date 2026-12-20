# Tutorials

Step-by-step walkthroughs covering `pybox3d` one concept at a time. The
[Examples](../examples/index.md) provide the full runnable scripts; these
pages explain how each piece works.

1. [Dropping a box](falling-box.md): worlds, bodies, gravity, and
   `World.step`.
2. [A swinging pendulum](pendulum.md): connecting two bodies with a
   `DistanceJoint`.
3. [A joint chain](joint-chain.md): chaining joints together and observing
   solver sag.
4. [A drifting dumbbell](dumbbell.md): joining two dynamic bodies with no
   static anchor.
5. [A simple robot arm](joint-types.md): combining Spherical, Revolute, and
   Weld joints in one rig.
6. [A CharacterMover](character-mover.md): kinematic move-and-slide outside
   `World`'s dynamics.
7. [Debug Draw](debug-draw.md): wireframe, contact, and joint-anchor data
   without a rendering backend.

Each tutorial takes 5-10 minutes and assumes you have completed the
[Quickstart](../getting-started/quickstart.md).

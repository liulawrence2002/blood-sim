# Examples

Runnable programs that depend on `sim` through the workspace. Run them from the repository root:

```sh
blood run examples.orbit.main    # symplectic gravity orbit + energy
blood run examples.bounce.main   # hybrid bouncing ball with Reset/Stop callbacks
blood run examples.lorenz.main   # DOP853 on the Lorenz attractor
blood run examples.nbody.main    # three-body softened gravity with N-body leapfrog
blood run examples.stiff.main    # ROS23 vs DOPRI5 on the stiff Prothero-Robinson problem
```

Each file is a separate `examples.*` namespace. They are checked by `blood check`, and the CI
workflow runs them, but they are not part of the published library API.

# SO-101 for RUA

[RUA](https://github.com/Hebbian-Robotics/rua) bundles this adapter and its
[profiles](profiles). Use the [hardware profile](profiles/so101.toml) with
calibrated arms or the [simulation profile](profiles/so101-sim-only-no-real-arm.toml)
without hardware. RUA stages the profiles beside the model in
`robots/so101/{profiles,model}`.

The [plant](src/plant.rs) connects RUA's controller to the [SO-101 runtime](../runtime).
Embedded builds supply a UART transport. The `host` feature adds the
[hardware driver](src/driver.rs), [USB selection](src/selection.rs) and
[registered arm settings](src/registration.rs). The [pose policy](../policy)
validates the ONNX model and predicts joint positions. RUA enforces tracking
and motion limits. The runtime and setup CLI build independently.

For another robot, see RUA's [driver example](https://github.com/Hebbian-Robotics/rua/blob/main/server/examples/rotary_driver.rs)
and [robot catalog](https://github.com/Hebbian-Robotics/rua/blob/main/robots/README.md).

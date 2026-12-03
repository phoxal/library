# Electric Parallel-Jaw Gripper

The parent attaches to the published flange.
The containing System's Host runs the Driver, which moves two jaw slides through typed Linear Actuation and Encoders.
The gripper draws from the containing System's simulation supply.
Send `GripCommand::Close(Displacement(travel))` to the `grip` port as a continuous command, with travel in metres from `0` to `0.035` for each jaw.
Closing requires a fresh command and a fresh Encoder sample for the affected jaw.
`GripCommand::Release` or command expiry returns both jaws to zero travel under the same sampled position controller.
The simulation uses a gain of 1,800 N/m and limits each jaw to 20 N in either direction.

| Quality | Parameters |
| --- | --- |
| Derived | Opposed jaw axes, 0.035 m travel and flange offsets from nominal geometry |
| Approximate | Generic finger mass and friction, force limits and a bounded feedback controller |
| Unsupported | Manufacturer repeatability, pad compliance and hardware calibration |

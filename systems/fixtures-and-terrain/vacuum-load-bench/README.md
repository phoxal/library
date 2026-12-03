# Vacuum load bench

Open [Vacuum load limit](vacuum-overload.scenario.xml) in Studio and choose **Run Test → Run in Viewport**.
The [fixed stand](system.xml) uses the same [Vacuum Tool Fixture](../../../components/end-effectors/vacuum-gripper/README.md) as the UR5e transfer example.
The stand uses unmodeled external simulation power.

The Scenario lets the cup seal against a 4.38 kg steel load resting on a removable plate.
When the Scenario withdraws the plate, gravity applies about 42.9 N against the tool's modeled 30 N holding limit.
The test checks the typed Failed state, the load dropping to the workbench, the stationary cup, and recovery after the engagement command expires.

```sh
phoxal-studio test library/systems/fixtures-and-terrain/vacuum-load-bench/vacuum-overload.scenario.xml --seed 1 --seed 7 --report /tmp/phoxal-vacuum-overload.json
```

This test uses one rigid cup, a flat load and standard gravity.
Physical seal, surface and airflow measurements remain open.

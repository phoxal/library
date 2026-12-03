# Battery reserve

Connect a Component's typed Battery State to `battery.state`.
The Behavior publishes `ReserveState` on `reserve` using the same contract in simulation and with hardware telemetry.
Set `enter_below` and `recover_at` as charge fractions from 0 to 1, with recovery at or above the entry threshold.
The gap between the thresholds prevents repeated reserve changes around one charge level.

The Behavior updates its reserve decision as each Battery sample arrives.
It checks for missing data at 50 Hz and publishes `Unavailable` when the Battery has no current valid sample.
It retains the last reserve decision for recovery.
A Normal or Reserve result keeps the Battery sample's capture time and expires by its deadline or 60 ms after classification, whichever comes first.
Consumers choose their response to each State.

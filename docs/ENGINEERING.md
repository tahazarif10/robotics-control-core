# Engineering contract

## Quality gates

A change is acceptable only when all applicable gates pass:

1. GCC build with warnings-as-errors.
2. Clang build with warnings-as-errors.
3. MSVC build with `/W4 /WX`.
4. Deterministic unit tests.
5. ASan + UBSan test lane on Linux.
6. Demo reaches the goal inside its fixed step budget.
7. README claims match executable behavior.

## Testing philosophy

Tests target contracts rather than implementation details. Current coverage includes:

- reachable and unreachable A* cases;
- no diagonal corner-cutting;
- metric path cost;
- differential-drive forward/inverse consistency;
- straight and in-place odometry updates;
- PID saturation/integrator reset;
- path-follower terminal behavior;
- endpoint validity and start-equals-goal planning;
- deterministic kinematics round-trip sweeps;
- invalid-control-timestep rejection;
- covariance-aware localization prediction and heading correction;
- non-finite, stale, duplicate, and outlier measurement rejection;
- deterministic long sensor replay with raw-versus-filtered position and heading RMSE.

## Release policy

- `v0.1.x`: algorithm/core contract can still evolve.
- `v0.2.x`: add benchmark harness and map fixtures.
- `v1.0.0`: freeze the public core API after the ROS 2 wrapper consumes it successfully.

## Localization measurement contract

- Wheel samples contain incremental left/right travel in metres and a strictly increasing timestamp in milliseconds.
- A heading observation is accepted only at the filter's current timestamp; delayed/future observations require caller-side synchronization or replay and are not silently applied.
- Heading variance is expressed in rad² and must be finite and positive.
- The filter uses a configurable normalized-innovation gate and a Joseph-form covariance update.
- The checked-in replay fixture is synthetic regression evidence; it is not a hardware validation or a safety certification.

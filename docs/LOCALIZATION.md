# Covariance-aware 2D localization

## Scope

**LocalizationFilter** is a middleware-independent, three-state extended Kalman filter (EKF) for a planar differential-drive robot. It predicts pose from incremental wheel travel and corrects heading from a timestamp-aligned scalar observation.

The state is ordered as [x, y, yaw]:

- x and y are world-frame metres.
- yaw is radians, normalized to [-pi, pi).
- The public 3x3 covariance is row-major. Position variances use m², heading variance uses rad², and position/heading cross-covariances use m·rad.

This module is intentionally not SLAM. It does not estimate wheel-radius or track-width bias, model wheel slip, fuse position landmarks, or provide a safety-certified localization guarantee.

## Input contracts

### Wheel odometry

Each WheelOdometrySample contains left and right wheel-distance increments in metres since the preceding sample. timestamp_ms must be strictly greater than the filter's current timestamp. Reverse travel is valid; non-finite increments and non-monotonic timestamps are rejected without mutating the estimate.

### Heading observation

A HeadingObservation contains:
- timestamp_ms: exactly the timestamp of the current filter estimate;
- heading_rad: measured heading in radians;
- variance_rad2: finite, strictly positive measurement variance.

The filter deliberately rejects delayed, future, or duplicate accepted heading timestamps. The caller owns sensor synchronization and must replay from an appropriate checkpoint if delayed-measurement support is required. Missing heading observations are represented by not calling update_heading; prediction continues and covariance grows.

## Prediction model

For track width b, left/right increments dl and dr:

\[
\Delta s = \frac{dl+dr}{2}, \qquad
\Delta\theta = \frac{dr-dl}{b}
\]

The exact constant-curvature arc update is:

\[
f(\Delta\theta)=\frac{2\sin(\Delta\theta/2)}{\Delta\theta}
\]

\[
x' = x + \Delta s f(\Delta\theta)\cos(\theta+\Delta\theta/2)
\]
\[
y' = y + \Delta s f(\Delta\theta)\sin(\theta+\Delta\theta/2)
\]
\[
\theta' = \operatorname{normalize}(\theta+\Delta\theta)
\]

A Taylor expansion is used near zero turn to avoid division instability. Covariance prediction uses the state Jacobian and the analytic wheel-distance Jacobian:

\[
P' = FPF^T + GQG^T
\]

Q assumes independent left/right wheel-distance noise with the configured per-sample standard deviation. This is a per-update noise model: applications that change their wheel-sample rate must retune it.

## Heading correction and outlier rejection

The scalar innovation is angle-wrapped:

\[
\nu = \operatorname{normalize}(z-\theta), \qquad S=P_{\theta\theta}+R
\]

An observation is rejected as an outlier when:

\[
\frac{\nu^2}{S} > k^2
\]

where k is heading_gate_sigma. Accepted observations update all three state components through cross-covariance. Covariance is updated with the Joseph form to preserve symmetry and numerical positive-semidefiniteness:

\[
P'=(I-KH)P(I-KH)^T + KRK^T
\]

Every accepted prediction/correction is checked for finite, symmetric, positive-semidefinite covariance before it becomes the public estimate.

## Status values

| Status | Meaning |
| --- | --- |
| accepted | Prediction or heading correction applied |
| rejected_invalid_input | Non-finite input, invalid variance, or numerically invalid candidate |
| rejected_timestamp | Wheel timestamp is not increasing or heading timestamp is not the current unique timestamp |
| rejected_outlier | Heading innovation exceeds the configured statistical gate |

Construction rejects invalid configuration and non-finite initial pose with std::invalid_argument. reset normalizes yaw, resets the timestamp, restores configured initial covariance, and clears heading duplicate history.

## Deterministic replay fixture

tests/fixtures/localization_replay.csv contains 400 synthetic samples at 50 ms intervals. It includes independent wheel noise, intermittent heading observations, two dropout intervals, and three injected heading outliers. Ground-truth pose columns are included solely for regression scoring. Regenerate it with:

    python3 scripts/generate_localization_fixture.py

The test replays the fixture twice and checks deterministic outputs, covariance integrity at every step, accepted/rejected measurement counts, and raw-versus-filtered position and heading RMSE. The fixture is synthetic evidence, not physical-hardware validation.

## Known limitations

- Planar differential-drive motion with known, constant track width.
- Independent, zero-mean wheel-distance noise; no explicit slip or bias state.
- Heading measurements must be synchronized to the current wheel timestamp.
- No delayed-measurement rewind, landmark update, SLAM, or middleware integration.
- Default parameters are illustrative and must be calibrated for a real platform.

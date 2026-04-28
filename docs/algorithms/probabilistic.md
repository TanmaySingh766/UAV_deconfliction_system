# Probabilistic Conflict

## Why a hard radius is brittle

Real GPS has ~2.5 m CEP. Wind drifts drones. Clocks drift. Computing
"distance < 5 m → conflict" treats the safety boundary as a bright line
when it is actually a noisy decision under uncertainty.

## Model

Position of each drone at time $t$ is treated as an isotropic 3-D Gaussian
centred on the planned position with standard deviation that grows with
the look-ahead $\Delta t$ from now:

$$
\sigma(\Delta t) = \sqrt{\sigma_{\text{pos}}^2 + (\sigma_{\text{vel}} \cdot \Delta t)^2}
$$

For two independent drones the relative-position variance is the sum:

$$
\sigma_{\text{rel}}^2 = 2\,\sigma(\Delta t)^2
$$

The probability that the actual minimum separation is below the safety
radius $r$ is

$$
P(\text{conflict}) =
  \tfrac{1}{2}\;\text{erfc}\!\left(
      -\frac{r - d_{\min}}{\sigma_{\text{rel}}\sqrt{2}}
  \right)
$$

where $d_{\min}$ is the deterministic minimum separation returned by CCD.

## Why this is useful

Two encounters can have the same $d_{\min}$ but very different risk:

| Encounter | $d_{\min}$ | $\Delta t$ to encounter | $\sigma_{\text{rel}}$ | $P(\text{conflict})$ |
|-----------|-----------:|------------------------:|----------------------:|---------------------:|
| Close, very soon | 4 m | 5 s | small | high  |
| Same gap, far away | 4 m | 5 min | large | very high |
| 7 m clearance now | 7 m | 5 s | small | low |
| 7 m clearance far away | 7 m | 5 min | large | non-trivial |

Operators care about the third column. The engine surfaces it as
`probability` on every conflict and exposes a `probability_threshold`
that lets you define what counts as actionable.

## Defaults

| Parameter            | Default | Source |
|----------------------|--------:|--------|
| `pos_sigma_m`        | 2.5     | Approximates GPS CEP |
| `vel_sigma_mps`      | 0.5     | Per-axis velocity noise typical of consumer GNSS |
| `probability_threshold` | 0.001 | Filters near-misses; deterministic conflicts always pass through |

## Limits

The model is intentionally simple. A real UTM stack would use track-level
covariance from the autopilot's Kalman filter (PX4's `EKF2` publishes it
as `ESTIMATOR_STATUS`) instead of a fixed isotropic Gaussian. Wiring that
in is straightforward: replace `_probability_of_conflict`'s closed-form
sigma with the per-track covariance.

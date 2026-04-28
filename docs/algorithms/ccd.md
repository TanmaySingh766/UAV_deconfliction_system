# Continuous Collision Detection

## The problem with sampling

Naïve detectors sample two trajectories at fixed time-steps and check the
distance at each pair. With sample period $\Delta t = 1$ s and two drones
each moving at 15 m/s, the closing speed can exceed 30 m/s. They cover
30 m between samples — easily skipping over a 5 m safety bubble. Adding
a temporal `time_tolerance` widens the search but does not fix the
geometric blindspot.

## The fix: solve the quadratic

Two constant-velocity segments $a$ and $b$ with positions $p_a(t)$ and
$p_b(t)$. Define their relative motion:

$$
\Delta p(t) = p_a(t) - p_b(t)
            = \Delta p_0 + \Delta v \cdot \tau, \quad \tau = t - t_0
$$

We want every $t$ where $\|\Delta p(t)\| \le r$ — i.e. the two drones are
within the safety radius. Squaring:

$$
\|\Delta p_0 + \Delta v \cdot \tau\|^2 \le r^2
$$

Expanding gives a univariate quadratic in $\tau$:

$$
A\tau^2 + B\tau + C \le 0
\quad\text{where}\quad
A = \Delta v \cdot \Delta v,\;\;
B = 2\,\Delta p_0 \cdot \Delta v,\;\;
C = \Delta p_0 \cdot \Delta p_0 - r^2
$$

The roots $\tau_\pm = \dfrac{-B \pm \sqrt{B^2 - 4AC}}{2A}$ give the entry
and exit times. The minimum-separation time is $\tau^\star = -B / (2A)$
(or the boundary if it falls outside $[0, t_{\text{end}} - t_0]$).

## Edge cases handled

| Case                                              | Action |
|---------------------------------------------------|--------|
| $A < 10^{-12}$ (zero relative motion)             | Compare $\|\Delta p_0\|$ against $r$ directly |
| Discriminant $< 0$ (quadratic never crosses $r^2$)| Only flag if minimum separation < $r$ |
| Roots outside the segment time window             | Clip to `[0, duration]`; reject if interval empty |

## Why R-tree first?

CCD per pair is cheap, but pair generation is $O(N \cdot M)$. We pre-build
a 4-D R-tree on the other-drone segment AABBs (padded by `safety_radius`
spatially and `time_tolerance` temporally). The primary's segments query
the tree to get just the spatially-and-temporally-overlapping candidates.
This gets us closer to $O((N + M) \log N)$ in practice — useful once
you're checking against tens of drones.

## Property test

[`tests/test_ccd_property.py`](https://github.com/your-handle/UAV_deconfliction_system/blob/main/tests/test_ccd_property.py)
uses Hypothesis to verify CCD ≡ a 1-Hz dense-sample reference for random
trajectories where the true minimum separation is at least 1 m clear of
the safety boundary on either side. Encounters within the boundary
ambiguity zone are excluded — those are the ones sampling gets wrong, and
they're the entire reason CCD exists.

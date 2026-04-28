# Resolver

The resolver answers "what should the operator do?" once a conflict is
detected. It tries cheaper fixes before invasive ones and verifies every
candidate by re-running the full deconfliction engine.

## The strategy ladder

1. **`TIME_SHIFT`** — delay or advance the entire mission by Δt.
   Cheapest from a flight-planning standpoint: same path, same fuel, same
   altitude band. Fails when the conflicting traffic is persistent across
   the entire shift window.
2. **`ALT_OFFSET`** — shift the whole mission up or down by Δz. UTM
   altitude bands are how every modern airspace integrator separates
   simultaneous flights. Fails when ceiling/floor or geofence ceilings
   constrain the band.
3. **`LATERAL_REROUTE`** — A\* on a 4-D ENU grid, cells are blocked when
   they fall within `safety_radius` of any other-drone segment at the
   matching time. Most invasive but always available when there's a
   geometric solution.

The first candidate that produces a `clear` verification AND a
kinematically feasible plan wins.

## A\* configuration

| Parameter           | Default  | Effect |
|---------------------|---------:|--------|
| `reroute_grid_m`    | 10 m     | Cell size in the ENU plane |
| `reroute_max_nodes` | 5000     | Hard cap on expanded nodes |
| Connectivity        | 8-way    | Cardinal + diagonal moves |
| Heuristic           | Euclid   | Admissible & consistent |

The grid is anchored on the bounding box of the start/end positions plus
100 m padding so the search has room to detour around blockers near the
boundary.

## Cost comparison

| Strategy          | Cost metric        | Operator pain  |
|-------------------|--------------------|----------------|
| `TIME_SHIFT`      | shift in seconds   | Schedule slip  |
| `ALT_OFFSET`      | metres up/down     | Different band |
| `LATERAL_REROUTE` | extra metres flown | Battery + time |

These costs aren't directly comparable — the resolver simply prefers the
order above because in real-world UTM operations, time-shift > altitude >
reroute in operator preference.

## Verification, not promises

Every candidate goes back through `UAVDeconflictionSystem.check_conflicts`
before being returned. The output `verification` field is the engine's
report on the *fixed* mission, not on the original. If you trust the
engine, you can trust the resolver — they share the same code path.

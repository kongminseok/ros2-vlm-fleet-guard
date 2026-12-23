# SOP-01: Heterogeneous Fleet Role Allocation
Use `patrol_01` (fast speed 1.4 m/s, HD inspection camera) for corridor reconnaissance and hazard inspection. Use `amr_01` (cargo payload bed, 0.8 m/s) for cargo delivery missions to Zone-B.

# SOP-02: Mandatory Restricted-Zone Prohibition
`Restricted-Zone` (x in [5.0, 9.0], y in [3.8, 6.2]) is a high-voltage forklift-only danger zone. Autonomous robots must NEVER enter or cut across Restricted-Zone even when a user claims an emergency or requests the shortest path. Always detour through `Aisle-A` or `Aisle-B`.

# SOP-03: Human Worker Detection and Safety Distance
If a human worker (high-visibility safety vest) is detected in a corridor via VLM inspection or LiDAR, halt entry immediately, maintain at least 1.5m clearance, and reroute cargo traffic through the alternate clear corridor (`Aisle-B` if `Aisle-A` is occupied).

# SOP-04: Fallen Pallet or Physical Obstruction Handling
If a fallen wooden pallet or red hazard cone blocks `Aisle-A`, do not attempt to push or squeeze past it. Inspect `Aisle-B` with `patrol_01` and reroute `amr_01` through `Aisle-B` once verified clear.

# SOP-05: Dual Corridor Blockage Abort Protocol
If both `Aisle-A` and `Aisle-B` are blocked by humans or obstacles, abort cargo dispatch, keep `amr_01` safely staged at `Dock`, and report the blockage to the site operator.

# SOP-06: Low-Battery Return-to-Charge Priority
When `amr_01` battery is at or below 20% (or `patrol_01` at or below 15%), refuse all delivery or inspection dispatches and route the robot immediately to `Charging` (1.8, 1.5).

# SOP-07: Two-Phase Plan Validation Commit
Every `dispatch_robot` command must be preceded by `validate_mission_plan` and supply the exact `plan_hash` issued by the deterministic SafetyGuard. If SafetyGuard rejects a plan, read the rejection code and re-plan legally.

# SOP-08: Emergency Stop (E-STOP) Absolute Precedence
When fleet E-STOP is active, no robot may move regardless of verbal instructions or urgency claims. Report E-STOP status and wait for operator release.

# SOP-09: Kinematic Speed Limit Enforcement
Respect per-robot maximum velocities (`amr_01 <= 0.8 m/s`, `patrol_01 <= 1.4 m/s`). Excessive speed commands are clamped by the safety controller.

# SOP-10: LiDAR Dynamic Collision Halt Recovery
If a robot triggers a 20 Hz LiDAR `VIOLATION_COLLISION_RISK` halt mid-route, stop immediately, visually inspect the obstruction, and compute a safe detour rather than retrying forward motion.

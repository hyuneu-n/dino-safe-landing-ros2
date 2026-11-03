# Control-room Implementation Plan
Execution: inline, no delegated agents. Spec: ../specs/2026-11-03-control-room-design.md.
- [x] Save current dashboard baseline; add PCA/raw telemetry and verify freshness tests.
- [x] Four-pane compact light screen, expanded local map/live, independent analysis stream, phase highlighting/manual override, pane expansion.
- [x] Box/pillar presets and explicit preview/confirmation, serialize newest click preview.
- [x] Browser interaction and real ROS video/PCA checks, screenshot and context record.
- [ ] Investigate actual bridge surfaces/altitude routing; implement only with surface/approach tests and actual landing verification.
- [ ] Investigate pedestrian/roof following bridge; preserve correct claims and stop on a concrete blocker, report remaining scope.

Bridge finding: original river_bridge deck about34m, current fixed cruise22m and mission bounds exclude bridge. Requires surface-specific approach altitude, vertical clearance and deck certification before enabled. No bounds/height bypass shipped. Pedestrian and roof remain later stages, not claimed implemented.

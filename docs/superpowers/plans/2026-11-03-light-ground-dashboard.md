# Light ground-only dashboard implementation plan
Goal: white interactive map; drag/zoom; click a ground point, preview/confirm route, search nearby observed landing surface; preview/place/delete owned obstacles. Preserve source world and prior evidence. No deployment, new research comparisons or agents.
Architecture: native Canvas map and existing Python/ROS backend. New ground policy uses regional terrain + base ground and actual obstacle geometry; reject roofs, steep/unsupported ground and obstacle footprints. Ground-only mode explicitly enabled by a new launcher, preserving legacy mode. Controller accepts validated ground goals asynchronously; detector receives only controller-accepted ground goals. Current ground height determines scan/surface range.
- [x] Save baseline and reproduce 72 relevant tests. Edit a local isolated snapshot; no reset/commit of user's dirty worktree.
- [x] RED→GREEN: ground point/footprint validation, roof/slope/NaN rejection, preview confirmation, per-session sized obstacles/deletion.
- [x] Implement route preview + ground-only accepted goal flow; never bypass sensor/landing certificate guards.
- [x] Implement native light map, pan/zoom without accidental clicks, draft pin/path, follow/reset, obstacle ghost/size/confirm/delete. Preserve camera freshness.
- [x] Run related tests, browser interaction checks and real ground-click flight with existing geometry/control audits. Stop on blockers; do not fabricate success.
- [x] Screenshot, run instructions, source/world hashes and project context. Stop before deployment.
Design calls: existing valid school ground may be above world Z=0 and remains ground; roofs are never eligible. Terrain semantics come only from named ground geometry, not arbitrary horizontal roofs. Unsupported terrain fails closed. Goal selection requests do not start flight until confirmed. Invalid/in-flight stale requests must not change detector target.

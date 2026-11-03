# Working agreement

- Use Korean for user-facing communication.
- Track resumed graduation-project work in `docs/ACTIVE_TASK_CHECKLIST.md`; update it with evidence and unresolved items before handoff.
- Save full experiment logs to files. Return short summaries, exit codes, key measurements and useful error excerpts, not entire logs. Never hide failed checks.
- Search with `rg` before reading. Read only relevant files/sections; reread when they changed or the previous context is insufficient. Do not enforce a blanket read-once block.
- Batch independent read-only checks. Do not spawn agents unless explicitly requested.
- Preserve the user's uncommitted changes. Do not change models, remove connectors, install external hooks or change authentication to reduce tokens.
- Distinguish implementation, unit tests, actual sensor checks and end-to-end flight evidence. Report trial counts, geometry assumptions and failure cases with success rates.
- Goal success requires measured arrival and trajectory clearance, not just a LANDED message. Never claim all routes are safe based on one successful run.
- User flight demonstrations must use the existing `worlds/generated/metropolis_seed0.world` with McDonald's and the Seokyeong campus. Do not substitute `residential_delivery.world`. Preserve the map and record its hash; corridor experiments are separate algorithm tests, not the requested demo.

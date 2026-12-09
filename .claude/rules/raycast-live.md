---
paths:
  - "blueboat_sss_sim/blueboat_sss_sim/sonar/raycast/**"
  - "blueboat_sss_sim/config/raycast_*_sonar.yaml"
  - "blueboat_sss_sim/blueboat_sss_sim/core/sim_hold.py"
  - "blueboat_sss_sim/blueboat_sss_sim/ros/sss_sim_node.py"
---
# The ray-cast sensor: profiles, live slow-down, render hold, labels, limits

**Read `.claude/raycast-live.md` before relying on or changing anything this rule's paths cover**: it is the detail
that this repository's `.claude/CLAUDE.md` summarises. Not imported here: an `@` import in a path-scoped rule
loads its file into every session whatever the paths say (observed 2026-12-06).

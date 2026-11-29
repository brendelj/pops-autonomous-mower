# Web application development manual

**Offline bench preview only. No motor control or approved route output.**

## Running the discovery simulator
Serve or open www/discovery.html with obstacle-discovery.js in the same directory. Choose obstacle width (0.1–5 m), east/west travel, and right/left relative to travel. Select Simulate. The gray rectangle is synthetic obstacle geometry; blue lines are candidate movements and orange marks are synthetic range hits. Save unapproved observations JSON exports the candidate movements and observations locally, not to the controller SD card.

The simulator uses a synthetic 10 x 6 m yard, rectangular obstacle, ray observations and a conservative 0.8 m clearance radius. It can return REJOINED, BLOCKED, UNKNOWN or LIMIT. A failed simulation is not an executable path. The current algorithm can reject a route before discovering the full obstacle and does not guarantee circumnavigation. No runtime test has been performed.

## Modules
- www/obstacle-discovery.js: PopsDiscovery.factor(distanceMeters), PopsDiscovery.discover(options). Caller supplies start/end, heading, side (+1 left, -1 right in mathematical XY), clearance and observation callbacks. Default side +1. Candidate backoff, turn, probe and rejoin moves are bounded; output approved:false.
- www/route-export.js: PopsRoute.build(segments, unresolved, speedFpm, lineOK), commands(plan), gcode(plan). Converts feet to meters, rejects disconnected or invalid segments and unresolved links. G-code is preview only.

## Intended production workflow (not integrated)
Survey and approve yard geometry; generate and validate cut path; store yard, calibration, obstacles, cutpath and progress on SD by yard ID. Autonomous discovery must update observed geometry and regenerate affected segments without browser connectivity. The original yard configuration UI, HTTP API, SD persistence, mission execution and automatic regeneration are missing from this branch.

See [discovery design](../docs/obstacle-discovery.md).

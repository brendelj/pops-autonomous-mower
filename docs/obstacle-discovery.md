# Dynamic obstacle discovery — design and implementation status

## Intended behavior
Choose initial bypass side relative to incoming travel and cutting strategy, not a fixed compass direction. Preserve original segment and progress. Slow on approach, stop, back off, incrementally turn, probe forward slowly and repeat until clearance is established. Accumulate time-aligned UWB/heading/range observations with sensor mounting offsets. Handle narrow poles, wide walls and irregular shapes; never assume a closed circular obstacle. Validate swept footprint, rear clearance, yard boundary and known obstacles before each movement. Unknown lateral clearance must not be treated as safe. If no safe route exists, stop. Rejoin a validated downstream point and record skipped cutting area.

```mermaid
flowchart TD
 A[Follow cutpath] --> B[Warning and slow]
 B --> C[Hold and preserve progress]
 C --> D[Select relative side]
 D --> E[Back off]
 E --> F[Incremental turn]
 F --> G[Slow probe and observe]
 G --> H{Safe rejoin?}
 H -->|No, safe probe available| E
 H -->|Yes| I[Validate rejoin]
 H -->|No safe movement| J[Safe stop]
 I --> K[Save observations and revised cutpath]
 K --> L[Resume]
```

This diagram is the target design, not implemented firmware flow.

## Actual implementation
Web discovery.html loads obstacle-discovery.js and provides synthetic rectangular obstacle, direction and side controls plus unapproved JSON export. The standalone algorithm uses caller-supplied clearance and observation callbacks and bounded backoff/turn/probe/rejoin candidates. Mathematical XY +1 is left (default), -1 right. Side selection is manual in the simulator; automatic strategy-based selection is pending. It does not reconstruct a complete contour or guarantee a successful bypass.

Navigation firmware scales commands using independent front/rear sonar and supplementary cart RANGE. A close/unknown reading or cart obstacle while armed sets discoveryPending and reports pose, heading and original endpoint. It holds neutral; no physical probing or automatic resume. CLEAR_DISCOVERY while disarmed clears the flag and invalidates the segment.

Cart Rev13 reports RANGE and STATUS and retains independent bumper, RC/AUTO, sonar and timeout interlocks. It does not plan detours.

## Intended SD persistence (not implemented)
data/yards/<yard-id>/yard.json, calibration.json, obstacles.json, cutpath.json, progress.json. Store measured geometry, confidence, margins and revision. Validate regenerated path and commit consistent geometry/path revisions before future use. No browser connection should be needed during autonomous operation.

## Validation and blockers
No compile or runtime tests performed for these changes. Missing production heading, surveyed swept-footprint validator, synchronized range observations, lateral clearance, physical discovery state machine, original yard UI integration, SD persistence, full mission execution and regeneration. Test with motor power disconnected first; do not enable powered autonomous operation.

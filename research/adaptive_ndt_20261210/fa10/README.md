# FA10: map error and first LiDAR update attribution

This phase combines the FA10 map counterfactual audit with the later first-LiDAR/backend attribution request. It uses archived frozen inputs and event traces; it does not modify production code, defaults, Q/R, source bags, or maps.

## Reproduction

See `evaluation/` for strict FA9 input/result identity auditing and `native/` for event-level ESKF matrix checks. All bulk inputs and generated outputs belong under the external FA10 archive, not this source directory.

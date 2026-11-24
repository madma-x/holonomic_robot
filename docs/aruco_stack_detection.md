# ArUco stack detection (to do later)

Goal: `aruco_node` (package `aruco_localization`) reports **stacks**, not raw
tags, so the strategy gets the same information on the robot as
`/camera/detections` gives it in the sim.

## Idea

- Each box carries 8 × 8 cm ArUco tags on its faces; a stack is 1 to 3 boxes.
- In one camera frame, group the detected box tags that are **aligned**: same
  normal (tag planes parallel within a few degrees) and centres on one line,
  spaced like boxes in a stack (box height 110 mm, or box length 320 mm when
  lying). 1, 2 or 3 aligned tags = one stack with that many boxes.
- Stack pose = fit of the group: centre from the tag centres, yaw from the
  common tag normal. Convert robot frame → map frame with TF.
- Match the stack to the nearest known stack / drop zone from
  `field_2027.yaml` (P1–P10, Y1–Y5, B1–B5, YC/BC) within a tolerance, and
  report its name and box count.

## Output

- Either publish `table_sim_interfaces/CameraDetections` directly
  (`names`, `counts`), so `strategy_node` needs no change,
- or a new message with the stack pose too (useful to dock on the real
  stack position instead of the nominal one).

## Open points

- Exact tag layout on the 2027 boxes (which faces, ID per team / per box?).
- A stack seen at an angle: only 1–2 tags may be visible; decide whether a
  partial view counts as "at least N boxes".
- "Visible and empty": the camera field of view must be checked against the
  known stack positions to report count 0 (the sim does this with its FOV cone).

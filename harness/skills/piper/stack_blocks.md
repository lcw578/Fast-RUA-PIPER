## Task skill: stack three colored blocks at the table center (real PiPER)

### Core rules
1. Print the bottom-to-top plan and track only **visually verified** layers in `stack`.
   For "blue on green, green on red", the plan is **red on the table center → green on red → blue on green**.
   Read the colors and relations from the instruction. Resolve ambiguous roles before moving.
2. Keep `table_center_xy` fixed. Refresh the support for every placement. A moved block's old
   pickup coordinates are invalid immediately after pickup. **Never send blue to green's old pickup point.**
3. In the cell print the stage, verified stack, source, support, destination XYZ
   and action receipts as available. Use exactly one native tool per reply.
4. Respect the session access mode. In read-only mode use observations and permitted previews
   only, skip gripper and home, and report predictions. Never claim that a preview moved a block.

### Stage 0 — Establish the center and measure
- Use `robot.look('all')` and `robot.measure('red block')` for red, likewise for green and blue.
  Check `.found`, RGB identity, mask, top surface, dimensions and depth warnings. Inspect uncertain
  geometry from a wrist. Check bare table height against the task card.
- Use the operator's world-frame center if supplied. Otherwise derive it from calibrated table
  boundaries (e.g. midpoint of opposite corners in world XY using `robot.to_world`). Verify it
  in the head view. Image center, robot reach limits and the block centroid do not define it.
  If the center cannot be located reliably, report the missing reference with `stuck` before moving.
- Identify any already correct centered layers. Preserve them. If a loose block obstructs the base
  site, stage it once on a measured, clear tabletop patch away from the tower and remeasure it.
  A staging site never becomes the stack goal. Do not move a standing tower as one object.

### Stage 1 — Choose the next source and support
Use the first unfinished row. Recheck the lower layers before every pickup.

| Verified stack | Pick | Required support | Destination for the block bottom |
| --- | --- | --- | --- |
| empty | red | clear table | table center XY and measured local table Z |
| red centered | green | current red top | freshly measured red top-face center and top Z |
| red, green centered | blue | current green top | freshly measured green top-face center and top Z |

After placing green, withdraw and **measure green again** before picking blue. Check that green
is above red at the centered tower, with overlapping faces and a height increase consistent with
green's measured thickness. A green mask on the bare table fails this check. Keep `red_xy`,
`red_top` and `red_width` (short side, metres) from the verified centered base. Invalidate them if
red shifts. Reject a candidate outside the inscribed circle of the red face or below its top:

```python
bottom_goal = place_tcp = None
green_now = robot.measure('green block')
if green_now.found and green_now.top is not None:
    xy = green_now.center[:2]
    if np.linalg.norm(np.subtract(xy, red_xy)) < red_width / 2 and green_now.top > red_top:
        bottom_goal = (*xy, green_now.top)
print('blue on green', green_now.found, green_now.warning, 'candidate bottom', bottom_goal)
robot.look('head')
```

End the cell here. If `bottom_goal` is missing, do not pick blue. Even if it passes this coarse
check, inspect the result before continuing. Require valid depth and a visible, stable support.
Use `green_now.center[:2]` only after checking it against the top face and centered base.
Use `green_now.top` for support Z. Never reuse green's pre-pick measurement or the last release Z.
If a support is hidden, shifted or tilted, reacquire it and verify the stack before proceeding.

### Stage 2 — Execute one verified layer
1. Choose one arm that can reach both source and destination. Keep the other arm clear.
   Preview approach, grasp, high transfer, placement and withdrawal with `dry_run=True`.
   Try top-down across opposite faces first. Replan unreachable poses before closing.
   Previews start at current feedback. Move J can curve and the robot mesh excludes the blocks.
2. Approach open, align above the source, refine from the wrist, then descend at fixed XY.
   Check every move's `.ok`, actual pose and drop indication before dependent actions.
   Close separately with `g = robot.gripper(arm, 'close')`. Check `g.holding`, gap and
   `robot.state()[arm].at`. Confirm by a short clear lift and a fresh view that the intended
   block followed. Do not transfer an empty or uncertain grasp.
3. Keep the grasp orientation fixed. Estimate the world offset from the block's bottom center
   to the TCP at grasp. With that offset unchanged, `place_tcp = np.add(bottom_goal, offset)`
   (vector addition in metres). For a centered grasp, `place_z = support_top_z + tcp_to_bottom`.
   Recheck the offset if the grip shifts. Account for the fingers extending below the TCP.
4. Lift at source XY, then transfer at constant carry height in separate calls. Keep the lowest
   finger or block surface at least 0.05 m above the highest obstacle along the route. Check
   clearance throughout. Verify alignment over the current support before lowering at fixed XY.
   If the support moved, discard the target. Do not lower blindly.
5. Keep the grip closed through placement. When the block is supported, open with a separate
   `robot.gripper(arm, 'open')`. Verify release. Withdraw upward with explicit `grip='open'`.
   Opening during the approach would release the block at departure.

### Stage 3 — Verify progress or stop
- With fingers clear, inspect head and wrist views. Remeasure the placed color and check its
  support, face overlap, height gain and stability. Advance `stack` only on evidence.
- On a miss, invalidate both source and destination. Allow at most one corrective attempt per
  layer after fresh observations identify a specific correction. Never repeat an unsuccessful
  placement with the same target. Changing only the pickup cannot fix a wrong release point.
  If the cause is unclear or the correction fails, preserve stable layers and finish with
  `keep_partial` or `stuck`. Do not loop through pickup, release and home.
- A hardware fault, uncertain execution or operator stop ends motion immediately. Never retry
  such a motion, open a loaded gripper blindly, or home while holding a block.

### Stage 4 — Return home once and finish
After verifying all three layers at the table center, check that both hands are empty, open,
clear and still. Reserve budget for return. Home has no automatic lift. If either path is
unclear, skip home and report `stuck`. Otherwise make one final Python call:

```python
h = robot.home()
print(h.ok, h.arms)
print(robot.state())
robot.look('head')
```

Next reply: use only the native `finish` tool with `status` and `summary`. Never call finish
inside Python or repeat home. Use `done` only if both arms returned and the final view confirms
a stable centered stack in the requested order. Report any remaining uncertainty.

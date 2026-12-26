## Task skill: stack two cups (real PiPER)

### Core rules
1. Measure both cups and the table at the start. Keep the picked cup and target cup identities explicit, and use their current measured positions.
2. Confirm the grasp with `g.holding` before moving laterally. If the grasp is not confirmed, reobserve and adjust the grasp instead of carrying an empty gripper.
3. After grasping, lift to a high carry pose before any horizontal transfer. Keep the carry height until the TCP is above the target cup.
4. Never combine horizontal travel toward the target with a downward move while carrying a cup. Descend only after reaching the high pose above the target, then release and withdraw.
5. Keep the grasp orientation unchanged through lift and transfer unless the measured cup geometry requires an adjustment.
6. PiPER `goto` sends a joint target and its TCP path can curve. A dry run checks endpoint reachability only. Leave generous height margin and do not treat a preview as proof that the carried cup clears the other cup.
7. After any cup moves or tips, reobserve and remeasure both cups before planning another motion. Do not keep retrying stale coordinates.
8. Returning home is required for this task. Reserve time and steps for Stage 4 before reporting success.

### Stage 0 — Measure and plan
1. Use the head and wrist RGB-D views to measure the tabletop height, both cup centers, cup rim heights, and approximate cup heights. Label one cup `source` and the other `target`.
2. Choose a grasp point on the source cup and preserve the grasp orientation during transport.
3. Estimate `tcp_to_cup_bottom = tcp_z - carried_cup_bottom_z` from the visible source-cup geometry and intended grasp point. Refine the estimate after grasping.
4. Set a preliminary carry height with
   `carry_z = max(grasp_z + 0.14, target_rim_z + tcp_to_cup_bottom + 0.05)`.
   For cups matching the recent runs, `z ≈ 0.20 m` is a starting preview value. Recompute it from the current measurements when cup size or grasp height differs.
5. Preview the intended high endpoints with `dry_run=True` before execution. Recheck the carry endpoint after grasping if the estimated cup-bottom offset changes. If the selected arm or pose cannot reach the carry height, replan the approach or arm. Do not silently switch to the earlier low-transfer pattern.

### Stage 1 — Pick and lift
1. Move open to a pre-grasp pose above the source cup.
2. Descend to the measured grasp point, close the gripper, and verify `g.holding`.
3. Refine `tcp_to_cup_bottom` from the held-cup observation and update `carry_z` if needed. Move back to the same source x/y at `carry_z`. Do not translate toward the target during this lift.

### Stage 2 — High transfer
1. Move to `(target_x, target_y, carry_z)` as a separate `goto`, keeping the same orientation and carry height.
2. Observe the target cup and confirm it remains upright before starting placement.

### Stage 3 — Stack, release, and verify
1. With the TCP above the target center, descend at fixed target x/y to the measured nesting/contact height. Use the cup rim and visible fit to choose the release height.
2. Open the gripper after the cup is supported by the target cup, then withdraw upward to clear the stack.
3. Observe both cups. When the upper cup is supported and both cups remain upright, proceed to Stage 4. If the target tips or either cup shifts, stop using the old coordinates, remeasure, and replan.

### Stage 4 — Return home once and end the session
1. Confirm the cup has been released, the gripper is clear of the stack, both arms are still, and the return paths are clear. Home does not lift first. If unsafe, skip motion and use the native `finish` tool with status `stuck` and a summary of the obstruction.
2. Keep the grippers open. In one final `python` tool call, return both arms to their starting joints and collect the evidence together.

   ```python
   h = robot.home()
   print(h.ok, h.arms)
   print(robot.state())
   robot.look('head')
   ```

3. In your very next reply, select **only the native `finish` tool**. It is separate from `python`. Never write it in Python code. After the home attempt, do not run another Python cell, re-grasp, move, or repeat home, even if a call failed.
4. Supply both required tool arguments, `status` and `summary`. Use `done` only when the stack is upright and both arms are confirmed home. Otherwise use `keep_partial` to preserve progress or `stuck` for a failure. Summarize the observed stack, both home results, and any uncertainty.

This file provides task-level sequencing only. It does not alter PiPER motion commands, endpoint checks, collision checks, or other existing safety behavior.

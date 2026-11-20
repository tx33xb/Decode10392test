# HIVE targeting: robot test plan

Do these in order: each step depends on the one before. Two test OpModes, both drive nothing and never run
the shooter:

- **Test: Limelight Detection**: raw tags (steps 1–2)
- **Test: HIVE Targeting**: 3D target, per-tag estimates, shot suggestion (steps 3–9)

Conventions: robot frame x forward, y left, z up, inches, origin at the robot center on the floor.
Horizontal angle + = target to the left.

Everything below marked **(verify)** is an assumption about the Limelight that only the real camera can confirm.
Each has a single switch to flip if it's wrong.

---

## 0. Before turning on the robot

- In the Limelight web UI (http://limelight.local:5801 with the USB connected to a laptop) check the AprilTag
  pipeline: family 36h11, tag size 82.55 mm, "Full 3D" on. Note its pipeline index.
- Set the Limelight's **camera pose in robot space to all zeros**. That setting isn't used, because mounting is
  applied in `CameraMount` only. Leaving it at zero makes "robot space" in step 1 equal to camera space,
  which is a quick sanity check that nothing applies the mount twice.
- If the pipeline index isn't 1, change `LimelightVision.DEFAULT_PIPELINE`.

## 1. Detection (Phase 1)

Run **Test: Limelight Detection**.

| Do | Expect |
|---|---|
| Nothing in view | `NO_TAGS`, Valid false, no crash |
| Unplug Limelight while running | `DISCONNECTED` (or `STALE`), no crash |
| Pipeline line | `running N (pipe_fiducial)`; if not, dpad up/down until it is, and set that as the default |
| Staleness | normally under ~50 ms |
| Hold a tag in view | 1 tag, its ID, tx/ty, a `cam space` pose |

**Axis check (verify)**: hold a tag square to the camera, about 30 in away, and watch `cam space`:

- Move it **right**: x goes **up**.
- Move it **down**: y goes **up**.
- Move it **away**: z goes **up**.
- Facing the camera squarely and upright, all three angles read about 0.

If the angles read about 180 on one axis when square, set `TargetSolver.TAG_FRAME_FIX` (FLIP_ABOUT_X or
FLIP_ABOUT_Y, whichever axis reads ~180). If positions don't follow the pattern above, stop and report the
numbers; the solver's camera-axis assumption would need changing.

## 2. HIVE / CELL mapping (Phase 2)

At each of the four CELLS, check the telemetry: `RED HIVE, CELL RED_FAR, slot 0..3` and so on. Expected:

| IDs | CELL |
|---|---|
| 30–33 | RED_FAR (opposite audience) |
| 34–37 | RED_AUDIENCE |
| 38–41 | BLUE_AUDIENCE |
| 42–45 | BLUE_FAR (opposite audience) |

Also note the slot order on the real sticker: the slot should increase toward the tag's **right** as printed
(the order in the FTC SDK library). If a sticker is laid out differently, fix that tag's line in `TagOffsets`.

## 3. Camera mount (Phase 3)

Measure and enter in `CameraMount`, then set `MEASURED = true`:

- FORWARD_IN / LEFT_IN: lens center from the robot's center of rotation (the center between the wheels).
- HEIGHT_IN: lens center above the floor.
- PITCH_UP_DEG: use a phone inclinometer on the Limelight's face. Face tilted back = pointing up.
- YAW_LEFT_DEG / ROLL_DEG: usually 0 unless deliberately angled.

Mount check without the field: tape a tag flat on the ceiling or a shelf at a measured spot, then run
**Test: HIVE Targeting**. Temporarily add a `TagOffsets.put(...)` of (0, 0, 0) for that ID so the "opening" is the
tag itself. Check that `opening x, y, z` matches your tape measure within about 1 in. Remove the temporary offset
afterwards.

## 4. 3D target on the field (Phase 3)

Park in front of a CELL that is **facing up**. In **Test: HIVE Targeting**:

1. **Rotation convention (verify)**: look at the per-tag lines. All tags of one CELL should give nearly the same
   `opening` (Cluster spread under ~2 in). Drive to a few angles off to the side: the spread should stay small.
   - If the spread grows a lot when viewing from an angle, flip `TargetSolver.ROTATION_Z_Y_X` and compare.
     Keep whichever setting gives the smaller spread.
   - If the spread is constant and large, the offsets or sticker layout differ from the SDK numbers (step 2).
2. **Tag facing**: `up` should be about 1.00 for a CELL facing up. Also write down what `up` reads for a CELL
   that is tipped **down**, if its tags are visible at all. If the two are clearly different, set
   `TargetTracker.REQUIRE_LEVEL_TAG = true` and set `MAX_TAG_TILT_DEG` between them. This rejects CELLS
   that aren't in scoring position. Seeing a tag does **not** by itself prove the CELL is up.
3. **Opening position**: measure from the robot center to the middle of the CELL opening with a tape. Compare
   with `Robot X / Y / Z`. Expect within ~2 in at 3–6 ft. The manual says the HIVE pivot is 43.95 in above the
   tiles, so Z should be in that neighbourhood.

## 5. Distance accuracy (Phase 4)

Mark positions at 36, 60, 84, 108 in (horizontal) from the opening center, straight on and at about 30° off-axis.
At each, record `Horiz dist` against the tape. Error should grow slowly with distance (aim for <3% straight on).
If every reading is off by the same percentage, check the pipeline's tag size (82.55 mm) first.

Set `TargetTracker.AIM_ORIGIN` to the shooter's exit point (robot frame, inches) once known. Distances and
angles are then measured from there.

## 6. Stability (Phase 4)

- Stand still: position should jitter under ~0.5 in. If it's more, raise `SMOOTHING_TIME_S`. If the target
  lags when driving, lower it.
- Partially block tags: the target should stay LOCKED with fewer tags.
- With two CELLS in view: the target must not flip between them. It only switches after the current one is out of
  view for `SWITCH_CONFIRM_FRAMES`.
- Block the camera for a moment: HOLDING for up to 250 ms, then NONE.
- X button cycles the alliance filter: only that alliance's CELLS are tracked.

## 7. Shot calibration (Phase 6)

For **POLLEN** (Y button selects it in the test):

1. Park at a distance and read `Horiz dist`.
2. Find the shooter setting that scores reliably (e.g. 8 of 10).
3. Add `POLLEN.add(new ShotSetting(distance, velocity))` in `ShotCalibration`.
4. Repeat about every 12 in over the range you shoot from, closer together where results change quickly.

Repeat for **NECTAR** (bigger ball, separate table). Include launch angle or extra mechanism values if the
shooter has them.

Then check that the `Shot` line shows interpolated values between points and "outside calibrated" beyond them.
Between two points, test-fire at the interpolated setting. If it misses, add a measured point there.

`ShotSelector.recommend(target, piece)` only suggests settings. Wiring it to the new shooter, and deciding when
to fire, is a separate step to do once all of the above passes.

## 8. Integration (Phase 5)

When the Pedro autos exist, a test auto should run paths with `HiveTargeting.update()` called every loop and only
log `getTarget()`. Check that:

- Paths run the same as without vision (loop time on telemetry should not jump much).
- `t.fieldPosition(pose.x(), pose.y(), pose.heading())` gives about the same field point for the CELL from
  different robot positions.
- Nothing in vision touches the drivetrain, Pinpoint or Pedro (it doesn't create or command any of them).

## Settings summary

| Setting | Where | Default |
|---|---|---|
| Pipeline index | `LimelightVision.DEFAULT_PIPELINE` | 1 |
| Max result age | `LimelightVision.MAX_STALENESS_MS` | 100 ms |
| Camera mount | `CameraMount.*` | 0 (**measure**) |
| Angle order | `TargetSolver.ROTATION_Z_Y_X` | true (**verify**) |
| Tag frame fix | `TargetSolver.TAG_FRAME_FIX` | NONE (**verify**) |
| Tag→opening offsets | `TagOffsets` | FTC SDK BIOBUZZ cluster layout |
| Aim point shift | `TagOffsets.AIM_ADJUST` | 0 |
| Shooter exit point | `TargetTracker.AIM_ORIGIN` | 0 (**measure**) |
| Filtering | `TargetTracker.*` | see comments |
| Shot tables | `ShotCalibration` | empty (**measure**) |
| Min confidence to suggest a shot | `ShotSelector.MIN_CONFIDENCE` | 0.6 |

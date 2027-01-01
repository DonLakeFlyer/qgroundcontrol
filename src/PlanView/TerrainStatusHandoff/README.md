# Terrain Status Redesign: Remaining Work

The redesign is built, and its automated tests pass. What's left is manual testing, a few open bugs, and the pull
request. How the panel should behave is described in [TerrainStatusPlan.md](../TerrainStatusPlan.md).

This folder and `TerrainStatusPlan.md` are working files. Remove both before the pull request is opened.

## Manual tests

The plans are in this folder. Open them with **Open** in Plan View, with the minimum terrain clearance at its default of
20 m. The expected results were calculated from real terrain data outside QGC, so small differences are fine.

If time is short, do the first two groups and the packaged build.

### 1. Waypoint and survey plans

- [ ] `Monument-Valley-terrain-clearance.plan`: hits between 3–4 and 8–9, low between 5–6 and around 7.
- [ ] `Monument-Valley-survey-clearance.plan`: the whole survey is in view after opening, in both 2D and 3D.
- [ ] The survey area stays green on the map, with red and yellow only on the bad stretches.
- [ ] In 3D, hits show through the terrain.
- [ ] The survey's green bar below the chart is easy to see.
- [ ] Clicking the headline repeatedly steps through each place, on both the chart and the map.

### 2. Mouse, trackpad and touch

- [ ] Trackpad: pinch to zoom and two-finger scroll. Never tried on real hardware.
- [ ] Touch screen: one finger moves the cursor, two fingers zoom and scroll, a tap selects. Never tried on a real device.
- [ ] The map never moves while the panel is used, including when dragging the resize handle.

### 3. Editing a plan

- [ ] Raise and lower a waypoint, and drag one over a ridge. The chart, headline and map colors all follow.
- [ ] Change **Minimum Terrain Clearance**, and switch between feet and meters.
- [ ] Close the panel with a bad plan loaded. Its button shows a warning, which goes away once the plan is fixed.

### 4. Other mission types

QGC has opened all of these cleanly, but only over flat test terrain.

- [ ] `Monument-Valley-corridor.plan`: one hit, on the last of three passes.
- [ ] `Monument-Valley-structure-scan.plan`: the lowest of three layers hits in about three places, the upper two are clear.
- [ ] `Monument-Valley-terrain-following.plan`: the first survey is clear at about 25 m, the second is low all along at
      15 m with no hits. Until bug 1 is fixed, the leg between them wrongly says terrain is missing.
- [ ] `Monument-Valley-fixed-wing-landing.plan`: clear all the way, with no warning just for landing.
- [ ] `Monument-Valley-rover.plan`: profile only, with no headline, warnings or clearance.
- [ ] `Monument-Valley-120-waypoints.plan`: two hits (around 64–65 and 118–119) and two low places (around 82–83 and
      119–120). Numbers thin out sensibly, and zooming and dragging a waypoint stay quick.

### 5. Missing terrain

- [ ] Go offline and plan somewhere not viewed before. The chart is hatched and says terrain is missing, never "Clear".

### 6. Elsewhere

- [ ] Fly View: the path looks as it did before, and a survey that hits terrain still turns red.
- [ ] PID tuning chart in a **packaged** build. The import that packaged builds need to avoid a crash on charts moved
      there, and only local builds have been run.
- [ ] Look over the panel in the light theme.

## Bugs

1. **Terrain reported missing next to a loaded terrain-frame survey.** Not fixed; it was there before the redesign.
   - Seen with: `Monument-Valley-terrain-following.plan`, on the leg between the two surveys.
   - Cause: for a loaded survey or corridor in the terrain frame, `amslEntryAlt()` and `amslExitAlt()` in
     `TransectStyleComplexItem.cc` read `_rgPathHeightInfo`, which is empty after loading. Both return NaN.
   - Likely fix: use the first and last of `_rgFlyThroughMissionItemCoordsTerrainHeights`, which is fetched on load.
     Write the failing test first, in `SurveyComplexItemTest` or `TransectStyleComplexItemTest`.
2. **The same plan shows as changed right after opening.** Save lights up. Not investigated, including whether it was
   there before the redesign.

## Not run yet

- The full test suite (`just test`), SITL, a real vehicle, and any platform other than macOS.

## Before the pull request

- [ ] Finish the manual tests and decide on the bugs above.
- [ ] Remove this folder and `src/PlanView/TerrainStatusPlan.md`.
- [ ] Update to the latest `master` and squash to a single commit. Everything ships in one pull request.
- [ ] Mention that it resolves [#3456](https://github.com/mavlink/qgroundcontrol/issues/3456).

## Related

[Pull request #15739](https://github.com/mavlink/qgroundcontrol/pull/15739) (Plan View list scrolling) is separate and
still open. Two review findings were left alone there:

- The fence list can jump to the top when its rows are rebuilt while a fence is selected. Rare; skipping was recommended.
- No permanent test covers a list created with a far-down row already selected. Optional.

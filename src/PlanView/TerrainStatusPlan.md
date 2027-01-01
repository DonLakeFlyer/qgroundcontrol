# Terrain Status Redesign Plan

Working note, the only document for this work. Update it with every change and remove it before the pull request is opened.

## Direction

The terrain panel at the bottom of Plan View exists to answer one question: **how close does this mission get to the ground, and where?**

Today it mostly shows waypoint numbers. On long missions they cover the profile, a leg turns red only once it is below ground, and nothing says how much room there is.

## Ground rules

- Clearance comes first. Anything that doesn't help to judge it is left out or kept quiet.
- Unknown is never shown as safe.
- Warnings only inform. They never block saving or uploading a plan.
- Color never carries a meaning alone; the headline says the same in words.
- Changing altitude stays in the inspector. The panel doesn't edit the mission.

## How it will work

### Two views

- **Clearance** is the view shown at first: height above ground, with the ground as a flat line at zero and the minimum clearance as a straight line above it. It shows where the mission is low and by how much.
- **Profile** is one click away: height above sea level, with the terrain as filled ground. It shows why the mission is low, such as a ridge between two waypoints.
- Both share the distance axis, waypoint numbers, colors, headline, zoom and cursor, so switching keeps your place. QGC remembers the last view used.

### Clearance

- Clearance is the flown altitude minus the terrain height directly below, taken at every terrain sample along the path. Splines, terrain-following legs and the legs inside surveys and other patterns are included.
- **Low** (amber) is under the minimum clearance. **Hit** (red) is at or below ground. Only the stretch concerned is colored, not the whole leg.
- Low stretches that touch are one place. A place which also hits the ground counts as a hit only.
- Takeoff and landing legs aren't checked against the minimum, since they always go to zero. The first leg of a plane counts as takeoff, because it climbs out from home. The leg which arrives at a landing pattern is checked like any other. They are still checked for hits, except within 10 m of the ground end as now.
- Terrain-following legs can't hit the ground unless they are splines, but they can be low.
- The return to launch at the end isn't checked and is drawn in grey.
- Numbers never overstate the room there is: heights round down and depths round up.
- The minimum is one app-wide setting, in the units the user has chosen.

### Missing terrain

- Stretches without terrain data are hatched in both views and leave a gap in the clearance line.
- They count neither as low nor as clear. The headline gives their total length.
- While data is still loading, the headline says so instead of reporting a result.
- With no terrain data at all, the clearance view says that instead of showing an empty chart.

### Headline

- One line above the chart, worst first: hits, then low places, then missing terrain. For example: "Hits terrain between 57 and 58, 13 m below ground", "Under 50 m in 2 more places, lowest 27 m", "Terrain missing for 0.4 km".
- When nothing is wrong, it gives the lowest clearance and where it is. It only calls the mission clear when no terrain is missing.
- Clicking a part goes to that place in the chart and on the map. Clicking again goes to the next one.
- When space is short, the later parts shorten first. The worst place is always shown.

### Scale and size

- The panel keeps today's height and can be dragged taller. The height is remembered.
- The clearance scale stops at four times the minimum, or a little above the lowest clearance if that is higher, so that a high stretch doesn't flatten the low ones. Stretches above it run along the top edge and are marked as off the scale.
- The profile scale fits the terrain and the path. Its minimum clearance line only shows when the panel is tall enough for it to be readable.
- Axis values are round numbers.

### Waypoints

- Numbers have their own row below the chart, thinned until they fit. The selected waypoint, the takeoff and the last waypoint always show, the selected one on top.
- Every other waypoint keeps a small tick. Clicking anywhere in the row or the chart selects the nearest waypoint, so thinned ones stay reachable by touch.
- Surveys and other patterns show as a named bar over the stretch they take, in the green of their area on the map, with thin lines up through the chart at both ends. The bar turns solid green when selected.
- A pattern too short for its name shows its number in a green label instead.

### Zoom and cursor

- The chart starts with the whole mission in view, and a button returns to that. Zoom is horizontal only.
- When zoomed in, selecting a waypoint moves the chart to it, and dragging scrolls it: with the mouse, or with two fingers on touch.
- Presses on the panel never reach the map behind it.
- Pointing at the chart, or dragging on touch, shows distance, altitude, terrain height and clearance there, and marks the same place on the map.

### Map

- The flight path on the map marks the same stretches, so a low place is visible with the panel closed. Hits are red. Low is yellow, because the path itself is already orange.
- In 3D a hit shows through the terrain, which would hide it otherwise.
- The area of a survey or other pattern keeps its color, since the stretches which hit are marked. In the Fly View, which doesn't mark them, the area still turns red.
- The panel and the Plan View map share one result. The Fly View has no terrain profile and keeps its own check of whole legs.

### Vehicles

- Rovers have no flight path, and terrain data doesn't describe the bottom for submarines. Both get the profile without clearance, warnings or headline.

## Accepted limitations

To be stated in the user guide:

- Only the ground directly below the path is checked, not slopes to the side.
- Trees, buildings and power lines may not be in the terrain data.
- Terrain is sampled at intervals, so something narrower than the spacing can be missed.
- Altitudes relative to home depend on the planned home altitude. If the real launch point is 20 m lower, so is every such waypoint.
- The flight home at the end of a mission that returns to launch isn't checked, because the vehicle chooses that path.

## Drawing

The chart is drawn by QGC itself instead of with QtGraphs. Filled ground, a path which changes color along its length and hatching are now the core of it, and the current panel already works around several QtGraphs defects. The cost is our own axes and zoom. Other charts in QGC keep using QtGraphs. The import which gets its implementation module into packaged builds moved from this panel to the PID tuning chart.

## Delivery

Everything ships in one pull request. The build order below only keeps the work testable along the way:

1. **Clearance calculation** and the setting. Tested without the UI: ridges between waypoints, takeoff and landing, terrain following, splines, surveys, missing data and unit changes.
2. **New panel**, replacing the current one: both views, colors, headline, waypoint row and resizing.
3. **Zoom and cursor**, with the marker on the map.
4. **Map colors** from the shared result, replacing the map's own check.
5. **User guide**, including the accepted limitations.

## Decisions

- **Default minimum clearance:** 20 m. It is under the usual flying heights, so ordinary missions don't start out amber, and large enough to allow for some error in the terrain data.
- **Closed panel:** the button that opens the panel shows a warning when there is a hit or a low place.

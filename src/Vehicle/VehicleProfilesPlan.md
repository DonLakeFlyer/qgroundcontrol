# Vehicle Profiles Plan

Working notes for the vehicle profiles feature, kept in the tree so the work can continue on any machine.
"How it works" describes the feature as it is now; the sections after it cover what is still to be done.
Update this file with every change to the feature. Remove it before the pull request is opened.

## Ground rules

- The feature ships as one pull request with a single commit on top of upstream `master`.
- Nothing between local commits is ever published, so there is no compatibility code for intermediate
  states: no schema migrations, no handling of prototype data. Local profile databases from older builds
  can simply be deleted.

## Direction

A vehicle profile describes one physical vehicle: its name and its installed equipment (cameras, gimbals).
Profiles are created only from real, connected vehicles, and only automatically. The user never creates a
profile by hand. The user's part is to rename a profile, edit its equipment, and move a vehicle to a
different profile when needed. Offline (manual) creation may be revisited later; it is out of scope for now.

## How it works

A detailed description of how the feature behaves today: what is finished, at the level of behavior and
rules. Update it whenever the behavior changes.

### What a profile is

A vehicle profile describes one physical vehicle. It holds:

- **A name.** Generated automatically, and the user can change it.
- **The vehicle's identity:** the autopilot's hardware IDs, and the MAVLink system ID it last connected with.
- **Its firmware and vehicle type,** as last seen.
- **Its equipment:** the cameras and gimbals installed on it.

Profiles are created only by connecting a real vehicle. The user never creates one by hand.

### Storage

- Profiles are kept in a local SQLite database in QGroundControl's application data folder, separate from
  settings and plans.
- The database has a single schema version. A database written by a newer version of QGroundControl is
  rejected and left untouched, so that version's data is never damaged. There is no migration: databases
  from older builds of this branch are simply deleted.
- During a unit-test run the database lives in a temporary folder owned by the test process. Every test
  run starts with no profiles and leaves nothing behind. Tests within one process share it.

### Identifying a vehicle

When a vehicle connects, QGroundControl works out which profile it belongs to during the initial connect
sequence. Until that's done, the profile status is "identifying".

#### By hardware ID

Autopilots report two hardware IDs in AUTOPILOT_VERSION: a 64-bit UID and a longer UID2. Most report at
least one.

1. If the vehicle reports a UID2, the profile with the same UID2 matches.
2. If no profile has that UID2, a profile with the same UID and no UID2 matches. This covers a profile
   recorded when only the UID was known.
3. If the vehicle reports only a UID, the profile with the same UID matches.

#### By system ID (fallback)

A vehicle with no hardware ID is identified by its MAVLink system ID, together with its firmware and
vehicle type. This happens when the autopilot reports no hardware ID, doesn't answer the request, or the
link is high-latency and the request is skipped.

- It only ever matches profiles that also have no hardware ID. A vehicle with a hardware ID never matches
  by system ID, and the reverse.
- The system ID is a weak identity: most vehicles default to 1, and it can be changed or reset. Such a
  match is labeled "matched by system ID" in the toolbar.
- Accepted limitation: two such vehicles with the same system ID, firmware and vehicle type share one
  profile until one of them is renumbered.

#### One autopilot, one profile

An autopilot's identity belongs to exactly one profile. Whenever a vehicle's identity is written to a
profile, it is first removed from any other profile that would match it, by the same rules as above. A
vehicle can never match more than one profile.

If more than one profile ever did match (it can't happen through QGroundControl), the vehicle is treated as
unmatched and a warning is logged.

#### Log replay

Log replay never uses profiles: no matching, no automatic creation, no equipment detection, no profile
status in the toolbar, and every profile change is refused.

#### MockLink

A MockLink vehicle's hardware ID comes from its firmware and vehicle type, not its configuration name. Every
MockLink of the same firmware and type reports the same ID, so it always lands on the same profile. When
several of the same kind are connected at once, each gets a distinct ID, and those IDs are also stable: the
second simultaneous one always gets the same second ID. MockLink vehicles are otherwise treated like real
vehicles, inside and outside tests.

### Automatic creation

When a vehicle connects and no profile matches it, by hardware ID or system ID, a profile is created for it
immediately, holding its identity. This never happens for log replay.

#### Naming

- The name is a short name for the vehicle type only: `Quadrotor`, `Hexarotor`, `Fixed Wing`,
  `Tailsitter VTOL`, `Tiltrotor VTOL`, `Rover`, `Boat`, `Submarine`, and so on. It never includes the
  firmware or the identity. Unusual types use their general vehicle class.
- Names are made unique with the lowest free number: `Quadrotor`, then `Quadrotor 2`, then `Quadrotor 3`.
  Names are compared without regard to case. A number freed by a rename is used again.
- MockLink vehicles get the prefix "Mock:", for example `Mock: Quadrotor`, so simulated vehicles stand out.

There is no app message when a profile is created. The toolbar says a profile was created and offers to
rename it right there.

If the new profile can't be saved, the vehicle is left with no profile, and the toolbar shows "No saved
profile matches this vehicle".

### Renaming

A profile can be renamed from the toolbar, for the connected vehicle's profile, or from the settings page,
for any profile. Surrounding spaces are removed. A rename is refused if the name is empty, if another profile
already has that name (compared without regard to case), or while any vehicle is syncing.

### No changes while syncing

While any connected vehicle is still in its initial connect sequence, the user can't change any profile.
The settings page and the toolbar's profile controls are disabled, with a notice, and the operations
themselves refuse with an error.

QGroundControl's own updates still run during that time: matching, automatic creation and equipment
detection.

This is deliberately broad: any syncing vehicle locks every profile. Narrowing it to the syncing vehicle's
own profile may be revisited later.

### Equipment

#### Data

A profile's equipment has two groups, cameras and gimbals. Each group has:

- **An installed state:** Unknown, Installed or Not installed. "Unknown" is not the same as "not
  installed": it means no one has said.
- **A list of devices.** Each device has an ID that is unique within the profile, plus its details.

Camera details:

- make and model
- label
- camera type
- sensor size
- image size
- planning focal length
- minimum and maximum focal length
- minimum photo interval
- orientation, and whether it's fixed
- whether it supports photo capture, distance triggering and variable zoom

Gimbal details:

- make and model
- label
- pitch, roll and yaw limits
- which axes it supports
- retract and yaw-lock support
- yaw frame

A gimbal lists the cameras mounted on it. A camera can be on at most one gimbal.

While a profile is edited, each camera is a `ProfileCamera` whose details are Facts, held by
`VehicleProfileEquipment`. Gimbals are still edited as stored. A camera detail the user clears is saved as
null, so detection doesn't fill it in again.

Any detail can be unknown. A device recorded by detection also carries a hidden detection key that is used
to recognize it on later connections (see below). The user can't see or edit this key.

#### Editing

The Vehicle Profiles settings page edits one profile at a time: choose it, rename it, and edit its
equipment. Edits are saved only when the user selects Save. A camera's details can be filled in from
QGroundControl's list of known cameras. While there are unsaved edits, the user can't switch profiles or
rename until they save or discard.

With no profiles yet, the page explains that one is created when a vehicle connects.

### Equipment detection

#### What is detected

Cameras and gimbals are discovered some time after the vehicle connects, one at a time, with no signal that
discovery has finished. Each device is added to the connected vehicle's profile as it appears, during or
after syncing. A device detected before the vehicle's profile is known is handled as soon as it is.

- **Cameras:** make, model, sensor size, image size, focal length and zoom. Values the camera reports as
  unknown are left out.
- **Gimbals:** name, retract support and yaw-lock support. The name usually arrives a little after the
  gimbal itself, and some gimbals never send one.
- **Camera on gimbal:** a camera that reports the gimbal it is mounted on is linked to that gimbal, unless
  the profile already links that camera to a gimbal.
- **The simulated camera** that QGroundControl shows when a vehicle has no real camera is never recorded.

#### Detection only adds

Detection never takes anything away from a profile, and never overrides the user:

- It never removes a device, even one that isn't detected on this connection. Equipment can be off the
  vehicle today and back tomorrow.
- It never changes a value that is already recorded, including one the user edited or cleared. It only fills
  in values a device doesn't have at all yet; the late-arriving gimbal name is the usual case.
- Detecting a device marks its type Installed. Detecting nothing leaves the installed state as it was; it
  never sets "Not installed".
- It never adds to a type marked "Not installed" (see below).

#### Recognizing a device already in the profile

A detected device is matched against the devices already in the profile, so it isn't added twice.

- **Cameras** are recognized by make and model. If a vehicle has two identical cameras, each detected
  camera takes a different matching entry; a third identical one would be added as new.
- **Gimbals** are recognized by their MAVLink address (gimbal manager and device ID), because their name may
  arrive late or never. A different gimbal model fitted at the same address is treated as the same gimbal.

Recognition uses the hidden detection key, not the visible make and model, so renaming a detected camera's
model doesn't make it look new on the next connection.

If the user removes a detected device while the vehicle is connected, it is not added back during that
connection. It comes back on the next connection if the vehicle still reports it, because detection adds
what is on the vehicle.

#### "Not installed" is respected

If the user marked a type "Not installed" and a device of that type is detected, the profile is left
unchanged. The user may be right (leftover autopilot configuration, or a profile shared through the system
ID fallback), or out of date (equipment fitted since). So the user is told instead:

- The toolbar and the settings page list the detected devices that the profile says are not installed, with
  an "Add to Profile" button.
- "Add to Profile" adds them, marks the type Installed, and links cameras to their gimbals as above. Like any
  user change, it is refused while syncing.
- Marking a type "Not installed" while the vehicle is connected takes effect on the next connection: devices
  already handled on this connection aren't offered again.

#### The settings page during detection

The settings page can be open while detection changes the profile in the background.

- With no unsaved edits, the page simply shows the updated profile, keeping the selected camera and gimbal
  where it can.
- With unsaved edits, the page doesn't discard either side. It says equipment was detected while the user
  was editing. When the user saves, their edits are kept and the detected devices are added to them, unless
  their edits mark that type "Not installed". Camera-to-gimbal links that refer to removed cameras are
  dropped.

#### MockLink equipment

MockLink can simulate cameras and a gimbal. Its camera simulation has two cameras. When the gimbal is also
simulated, the first camera reports being mounted on it, so the camera-to-gimbal link can be exercised.

### Toolbar

The main status indicator's Vehicle Profile section shows, for the active vehicle:

| Status | Shown |
| --- | --- |
| Identifying | "Identifying vehicle..." |
| Matched | "Connected to profile: Name", with "(matched by system ID)" when matched that way |
| Just created | "Created profile Name for this vehicle. You can rename it below." |
| No profile | "No saved profile matches this vehicle." (only if saving a new profile failed) |
| Log replay | "Vehicle profiles are not used for log replay." |

While a vehicle is syncing, a notice says profiles can be changed once syncing finishes. The section also
holds Rename, the "not installed" notice with "Add to Profile", the Assign controls, and a button that opens
the settings page.

### Moving a vehicle to another profile (Assign)

This is the current behavior, which Merge will replace (see below).

The user picks another profile for the connected vehicle and assigns it. The vehicle's identity moves to that
profile and is removed from its old profile, which is left behind without an identity. If the chosen profile
belongs to a different autopilot, the user must confirm, and that autopilot will no longer match
automatically. Assign is refused while syncing and for log replay.

## Next: Merge

### Merge replaces Assign

Assign is removed. Its job is done by Merge instead, which never leaves an orphaned profile behind.

Typical use: a flight controller is replaced. The new one connects and gets its own automatic profile (A).
The user merges A into the airframe's existing profile (B) to keep its name and equipment.

- B survives and keeps its name. A is deleted.
- B takes the connected vehicle's identity, so this autopilot matches B from now on. B's previous autopilot no
  longer matches anything; if it ever connects again it gets a new automatic profile. One autopilot per
  profile still holds.
- Equipment is combined: B's entries are kept as they are, and A's entries are added unless the same device is
  already in B. When both list the same device with different details, B's details are kept without asking.
  "Not installed" settings in B are respected, with a notice, as for detection.
- Merge starts only from the connected vehicle's profile, merging it into another profile. It is offered in
  the toolbar and on the settings page while that vehicle is connected. Profiles that no connected vehicle is
  using can't be merged with each other.
- Merge is refused when the target profile is in use by another connected vehicle.
- The user confirms first, with a message saying which profile is removed and which one the vehicle will use.
- Like every user change, Merge is refused while any vehicle is syncing.

### Supporting work

- Update the user guide's Vehicle Profiles entry for automatic creation, Rename, detection and Merge.

## Implementation phases

Each phase leaves the app working and the tests passing, updates this plan, and is folded into the single
commit. Mark a phase done here when it is finished.

0. **Test isolation (done):** every test uses its own temporary profile database. No visible app change.
1. **Identity (done):** MockLink identity from firmware and vehicle type, the system ID fallback, and log
   replay kept out of profiles.
2. **Automatic creation (done):** profiles created on connect, generated names, Rename, and manual creation
   removed.
3. **Detected equipment (done):** cameras and gimbals added as discovered, the "not installed" notice, and
   the settings page handling background updates.
4. **Merge:** replaces Assign. Reuses the equipment-combining rules from phase 3. Until then the old Assign
   remains and can leave an empty profile behind.
5. **Finish:** user guide, full test suite and lint (including qmllint), remove this file, squash to one
   commit.

## Open decisions

None. The plan is ready to implement.

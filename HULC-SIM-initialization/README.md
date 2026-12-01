# HULC SIM

ADCS for GOAT-1

Hopefully simulating the following...

Sensors:
* IMU
* Sun sensor
* Star tracker

# Prerequisites

* Python
  * ```pip install -r requirements.txt```
* Node.js
* Matlab
  * Simulink
  * Aerospace toolbox

# Multi-satellite lunar runs

Every entry in `lunar_orbits.json` is one satellite with its own orbit. Run them all with:

```
python run_orbits.py
```

Each satellite is written to `data/<name>.mat`. Then in MATLAB run `Simulations/Plotting/trajectory_multi.m` to show every satellite in its own orbit at once.

Per-satellite fields (in addition to the orbital elements and `duration_hours`):

| Field | Meaning |
|---|---|
| `mass_kg` | Satellite mass (default 0.25) |
| `has_sail` | `true` for a solar sail satellite, `false` for a bare one |
| `sail.area_m2` | Sail area, used for the thrust magnitude |
| `sail.reflectivity` | Default 0.9 |
| `sail.magnitude_N` | Optional, overrides the area based thrust |
| `sail.frame` | `inertial` or `orbital` (radial, along-track, orbit-normal) |
| `sail.direction` | Thrust direction in that frame, e.g. `[0, 1, 0]` is prograde in `orbital` |
| `tidally_locked` | `true` makes a bare satellite rotate once per orbit (same face toward the Moon). Default `false` (fixed in inertial space). Not allowed with `has_sail` |
| `attitude_schedule` | Optional list of attitude segments, see below |
| `rigid_body` | Optional STL rigid body, see below |
| `soi_radius_km` | Sphere of influence radius, fixed for the whole run |

Each sail satellite gets its own thrust vector from `Simulations/solarSailThrust.js`. Satellites without a sail never call it.

In the viewer, each satellite's sphere of influence is set by `soi_radius_km` in its entry and does not change during the run. The part of that sphere that reaches the lunar surface (limited to what the satellite can see) is projected onto the surface as a filled circle that follows the satellite. If the sphere does not reach the surface, no circle is drawn. The checkbox hides the spheres themselves.

Playback controls along the bottom: Play/Pause, step back and forward (`<` `>`), a time slider to scrub anywhere in the run, and a speed menu (0.5x to 8x). Keyboard: left and right arrows step one frame (hold shift for 10), space plays or pauses. Scrubbing pauses playback, and the trails are redrawn up to the current time.

Bare satellites have a white face on the side that faces the Moon when tidally locked. A tidally locked satellite spins at the orbit's mean motion, so on an eccentric orbit it librates around nadir instead of staying exactly nadir pointing. Attitude is prescribed in the viewer, not simulated.

To view only some satellites, set `dataFiles` to a cell array of `.mat` paths before running the script. Run `clear dataFiles` to go back to everything in `data/`.

# Attitude schedule

Without `attitude_schedule`, a satellite uses one mode for the whole run: `thrust` for a sail satellite, `tidal_lock` if `tidally_locked` is true, otherwise `inertial`.

With it, each entry switches the attitude at `start_s` (seconds from the start). The first entry must have `start_s` 0 and the times must increase. The switch is instant, with no slew.

```
"attitude_schedule": [
  { "start_s": 0,    "mode": "nadir" },
  { "start_s": 1800, "mode": "pointing", "frame": "orbital", "direction": [0, 0, 1] },
  { "start_s": 3600, "mode": "spin", "axis": [0, 0, 1], "rate_deg_s": 2 },
  { "start_s": 5400, "mode": "tidal_lock" }
]
```

| Mode | Behavior |
|---|---|
| `nadir` | Body +z points away from the Moon, body x toward the velocity |
| `tidal_lock` | Rotates at the mean motion, starting from nadir at the segment start. Exactly nadir on a circular orbit, librates on an eccentric one |
| `inertial` | Fixed in inertial space (identity) |
| `pointing` | Body +z along `direction`, in `frame` `inertial` (default) or `orbital` (radial, along-track, orbit-normal) |
| `thrust` | Body +z along the current thrust vector, `nadir` when there is none |
| `spin` | Rotates about the inertial `axis` at `rate_deg_s`, starting from the inertial attitude at the segment start |

The attitude is prescribed from the trajectory and does not change the orbit. For a sail satellite, the thrust still comes from `sail.direction`, whatever the attitude is. The resulting body to inertial rotation matrices are saved in each `.mat` as `C_b2icrf` (3x3xN, matching `tout`), and the viewer shows the current mode next to each satellite's name.

# Rigid bodies from STL files

Adding a `rigid_body` block to a satellite replaces the point mass with an STL model that is simulated as a rigid body. Satellites without the block behave as before.

```
"rigid_body": {
  "stl": "models/example_cubesat_3U.stl",
  "stl_scale": 1,
  "density_kg_m3": 1300,
  "voxel_m": 0.02,
  "initial_omega_deg_s": [0.2, 0, 5],
  "spin_axis": [0, 0, 1],
  "display_size_km": 80
}
```

| Field | Meaning |
|---|---|
| `stl` | Path to a binary or ASCII STL, relative to the folder holding the orbits JSON |
| `stl_scale` | Multiplier that converts the STL's units to meters (use 0.001 for millimeters). Default 1 |
| `density_kg_m3` | Uniform density. The mass comes from this, so `mass_kg` is ignored |
| `voxel_m` | Size of each piece. Default 0.1 |
| `initial_omega_deg_s` | Initial angular velocity in the body (STL) frame. Default zero, or one rotation per orbit if the first attitude mode is `tidal_lock` |
| `spin_axis` | Optional body axis used for the nutation angle. Default: the principal axis closest to the initial angular velocity |
| `display_size_km` | How large the model is drawn. This is only a visual exaggeration, the physics uses the real size |

**Setup:** `pip install numpy scipy` (used by the voxelizer). The viewer needs MATLAB R2018b or newer for `stlread`.

**How it works**
- The STL is filled with cubes of `voxel_m`, each with the same density. Overlapping shells are merged and hollow interiors stay hollow. The center of mass and the full inertia tensor come from those same cubes.
- Every cube gets its own Moon gravity from Newton's law, using its own position every time step. The sum gives the force on the center of mass and the gravity gradient torque. The torque is computed from the difference between each cube's gravity and the center of mass's, so it does not lose precision to cancellation.
- The attitude is integrated with Euler's equations for a rigid body (a full inertia tensor, including products of inertia) and a quaternion. Nutation is not a separate term, it comes out of this: spin that is not about a principal axis, or an asymmetric body, nutates on its own, and gravity gradient torque adds to it.
- The saved `.mat` adds `q_b2icrf`, `omega_body_rad_s`, `nutation_deg`, and `rigid_info`. `C_b2icrf` comes from the integrated quaternion. `nutation_deg` is the angle between the angular momentum vector and the spin axis. The viewer shows it as `NUT` next to the satellite.
- Only the first `attitude_schedule` entry is used for a rigid body satellite, as its starting attitude. After that the attitude is whatever the dynamics produce.

**Limits**
- Features thinner than `voxel_m` can be missed, and the run stops with an error if nothing is filled. Pick `voxel_m` no bigger than the thinnest part you care about. Expect slow runs above roughly 100,000 cubes.
- Only the Moon's gravity (a point mass) acts on the cubes. The sail thrust acts at the center of mass, with no torque, and its direction still comes from `sail.direction`, not from the model's attitude.
- The attitude does not feed back into the orbit except through the small finite size gravity correction.

To check a model on its own: `python rigid_body.py models/example_cubesat_3U.stl --density 1300 --voxel 0.02` prints the mass, center of mass and inertia.

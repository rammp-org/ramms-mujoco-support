# ramms-mujoco-support
Plugin providing Ramms support utilities, classes, and content associated with MuJoCo simulation

## Running an articulation on Chaos

`URammsChaosArticulationComponent` simulates a URLab articulation with Chaos instead of MuJoCo. The
Chaos bodies live in the world's own physics scene, so the articulation collides with, pushes and is
pushed by every other Chaos object. Add the component to an `AMjArticulation`, or call
`URammsChaosArticulationComponent::SwitchToChaos(Actor, Keyframe)` at runtime.

At BeginPlay the component compiles the articulation's spec with MuJoCo. MuJoCo is used only as the
model compiler, which resolves every default, mass, inertia, convex mesh, joint axis and actuator gain.
From the compiled model the component builds:

| MJCF | Chaos |
|---|---|
| body with a joint (or a free joint) | a `URammsChaosBodyComponent` carrying the body's collision geoms, plus those of the jointless bodies welded to it. Mass, centre of mass and inertia come from the MJCF (combined across welded bodies, plus hinge armature about its axis), not from the shapes |
| body with no joint whose parent is the world; mocap body; body welded to one | a body that does not simulate |
| sphere, capsule, box | the same primitive |
| mesh, cylinder (`CylinderSides`), ellipsoid | a convex element, cooked from its points |
| sliding friction | a physical material per body: the largest geom friction, combined by max as MuJoCo does, restitution 0 |
| hinge, slide, ball | a constraint with the joint's range. An asymmetric range is centred by offsetting the child frame by mid-range |
| `<connect>` / `<weld>` between bodies | a point / locked constraint (closes kinematic loops) |
| position servo (`<position>`, or `<general>` with an affine bias), velocity servo | a force-mode drive with the MJCF's kp / kv and its force range as the limit (× `ServoForceLimitScale`, default 1) |
| joint `damping`, `stiffness` (and `springref`) on a joint no actuator drives | the joint constraint's own drives, solved implicitly (`bPassiveJointDrives`, default on): a velocity drive for the damping, a position drive toward `springref` for the spring. A hinge that can get more than half a turn from `springref` keeps its spring as a callback force, since the orientation drive takes the shorter way round. Explicit forces at Chaos' 10 ms step ring and blow up on light parts (a 35 g knob, a 6 g button) |
| `<motor>`, damping, stiffness and `frictionloss` on an actuated joint | forces applied by a physics-rate callback (`ISimCallbackObject`), equal and opposite on the joint's two bodies |
| fixed tendon actuator (the 2F-85's) | per-joint drives with coefficient-scaled gains |
| parent/child, `<exclude>`, contype/conaffinity | `SelfCollision = MuJoCo`: those pairs don't collide, everything else does; when that leaves no pair (the usual robot MJCF: every part contype 1, conaffinity 0) it is `Off`. `Off`: no part collides with another (RobotSelf channel) |

The articulation's bodies get 64 position / 8 velocity solver iterations (`SolverPositionIterations`,
`SolverVelocityIterations`) and their joints no mass conditioning (`bJointMassConditioning`). A drive is
only as stiff as the solver converges along the chain: at the project's 8 / 1 a Gen3 shoulder sagged
ten times what its kp gives on MuJoCo, which the old ×10 force limit papered over. With these it sags
1.5×, and a saturated step reaches its target as fast as on MuJoCo with the MJCF force range as is.

The articulation's body components, and the geom visuals under them, follow the Chaos bodies every
frame. The URLab components lose their collision (the Chaos bodies answer queries), which also keeps
following them cheap. Controls use the MJCF actuator's own ctrl units (`SetControl`, `ApplyKeyframeControls`), so a
keyframe's ctrl vector gives the same stance on either engine. `GetJointPosition` / `GetJointVelocity`
report joints in MuJoCo's units, as of the latest physics step (async physics interpolates the bodies'
game-thread transforms a step or more behind), with an unlimited hinge (a wheel) counted past ±π and a
limited one measured about its mid-range (a washer door's 0..180° reads 180°, not -180°).

Chaos scales an angular drive's stiffness and damping by `p.Chaos.JointConstraint.AngularDriveStiffnessScale`
/ `...DampingScale` (1.5 by default) where a linear drive's are not; the component divides that back out,
so an MJCF kp or damping means the same thing on both engines.

### Robot controllers on Chaos

To run a robot on Chaos, set its robot base component's **Backend** to **Chaos**. RammsMujocoSupport
registers RammsCore's Chaos articulation backend, which switches the robot's URLab articulation to
Chaos at BeginPlay (`SwitchToChaos`, starting in its `URammsMjSimControlComponent::InitialKeyframe`
when it has one) and drives it. A robot with no articulation falls back to RammsCore's deprecated
skeletal Chaos backend. **MuJoCo** and **Auto** drive the articulation on whichever engine simulates
it: on Chaos while it carries an active `URammsChaosArticulationComponent` (in its Blueprint, or added
by `SwitchToChaos` at runtime), on MuJoCo otherwise. Either way the robot's controllers, control
surface and input maps work unchanged:

| `IRammsActuationBackend` | on Chaos |
|---|---|
| motor Id | the MJCF actuator name, as on MuJoCo |
| `SetCommand` | `SetControl` in ctrl units (a value set before the build is kept until it). A position servo on a slide takes its target in cm, as `GetValue` reads the joint and as on MuJoCo, and the control gets metres |
| `GetValue` / `GetVelocity` | the actuator's joint, rad or cm (cm/s) |
| `GetMotorTransform` | the MuJoCo body that joint moves |
| `SetVelocityDrive` | a torque motor's speed loop. On a motor of one joint whose control pushes the joint forward (a wheel), the proportional term is the joint constraint's velocity drive, solved implicitly, and the integral, updated once a game frame, shifts the drive's target. A motor on several joints (a tendon), or one whose control pushes its joint backwards, runs the whole loop in the physics-rate callback. An explicit loop at Chaos' 10 ms step is unstable at a wheel's gains once the light link it hangs from is in the loop |
| `SetMotorBrake` | the joint constraint holds a torque motor's joint where it stands, up to the motor's torque |
| `SimulatesMotorJoint` | false for a torque motor, so a drive controller parks with the brake rather than its own torque hold on the wheel angle, which, closed once a game frame, rings against the implicit solve |
| `ReleaseMotor` | a servo's drives switch off until its next command; a motor goes to zero |
| `GetSimulationTime` | the game's clock (Chaos steps with it) |

The log names the engine (`LogRammsArticulationBackend: <robot>: motors driven through Chaos`) when
the robot first moves and again on a switch.

Not carried:
- soft contacts and soft limits (Chaos' are hard: a door stops at its limit where MuJoCo's bounces back)
- torsional and rolling friction
- spatial tendons and joint equalities
- a second joint in one body
- geoms that exist only in the compiled model

## Braked wheels on MuJoCo: the noslip pass

MuJoCo's contact friction is a soft constraint that acts on velocity only, so a contact carrying a steady sideways
load slides at a steady speed: the load times the constraint's regulariser over its damping. A robot stopped on a
slope with its wheel brakes closed does not turn its wheels, but its tyres slide on the ground: stopped, RAMMP Gen1
crept 0.2 to 1.1 cm a minute on the level courses' 6 to 12 deg slopes, for as long as it was left, where a real one
at the friction it is given (1.0; it needs 0.14 to 0.35) would stand.

So while a robot's stop brakes are closed the MuJoCo backend switches on MuJoCo's noslip pass
(`opt.noslip_iterations` / `noslip_tolerance`), which solves the friction rows again after the main solve, without the
regulariser and inside the same friction cones: the contacts' friction and the joints' friction loss (the brakes). A
load inside its cone holds; one past it slides as dry friction does, so a brake rated too low for the slope still
slips and a tyre past its grip still slides. Stopped on the same slopes RAMMP Gen1 now moves under 0.01 cm a minute
(0.04 to 0.05 heading down 8 deg; 0.13 cm in ten minutes heading down 12 deg), and its stops from speed are as
before.

| console variable | values | default |
|---|---|---|
| `Ramms.MuJoCo.BrakeNoSlip` | 0 never (MuJoCo as authored); 1 while a robot's stop brakes are closed (an emergency stop, a power loss, or the brakes left closed after one); 2 also while a drive holds its wheels braked (`SetMotorBrake`) | 1 |
| `Ramms.MuJoCo.BrakeNoSlipIterations` | the pass's iterations while it is on (a model authored with more keeps its own) | 20 |
| `Ramms.MuJoCo.BrakeNoSlipTolerance` | the pass's tolerance while it is on (a model authored with less keeps its own) | 1e-10 |

At 1 a drive's own hold (a robot parked by its drive, a curb crossing holding wheels) still creeps as before. At 2
it stands still too, but a robot held at rest then settles a little differently (its wheels no longer scrub into
place), and the curb crossing planner, sensitive to the start it is given, refused one descent it plans at 1; so 2
is for experiments until that is looked at.

The pass is a scene option: it reaches every contact in the model and costs every physics step it runs, so it is
on only while some robot asks for it and the model's own values are back once none does. Each robot's backend
votes from its own pre-step callback every step (`RammsMjNoSlip.h`); the votes are kept per robot, so two robots
releasing their brakes in either order leave it as it should be. At MuJoCo's default tolerance (1e-6) a braked
wheel's own friction row is not solved out and the robot still creeps. The pass converges more slowly the lighter
a braked wheel is against the load it carries; `Ramms.MuJoCo.BrakeNoSlipIterations` is the knob if a robot still
creeps with it on.

`Ramms.MuJoCo.Stop.NoSlipHoldsABrakedRobotOnASlope`, `...NoSlipIsPutBackOnRelease`,
`...NoSlipStaysOnUntilEveryRobotLetsGo` and `...AnUnderratedBrakeStillSlipsUnderNoSlip` run it on a small
compiled model (a braked box on four wheels on 12 deg).

## Choosing the engine per level

The same articulation assets run on either engine; the level picks which. Put an
**`ARammsPhysicsSettings`** actor in the level and set its **Engine**:

| Engine | at BeginPlay |
|---|---|
| **Auto** (default) | the level as placed: MuJoCo simulates what its `AAMjManager` compiles, Chaos what carries an active `URammsChaosArticulationComponent` (such a level must not also have an `AAMjManager`, or MuJoCo simulates that articulation too). A level with no settings actor behaves the same, so existing levels are unchanged |
| **MuJoCo** | spawns an `AAMjManager` when the level has none (and starts it unless `bStartMuJoCoRunning` is off), turns off every Chaos articulation component (also in articulations spawned later; one that `SwitchToChaos` adds still builds), exports each generated world exactly ([below](#generated-worlds-in-mujoco)), and, when the level has no static MuJoCo geometry (`UMjQuickConvertComponent` with Static, a heightfield, or an exported generated world) and `bMuJoCoGround` is on, adds a hidden static slab at the floor under the articulations so they have something to stand on |
| **Chaos** | removes every `AAMjManager` before it compiles and switches every articulation to Chaos (`SwitchToChaos`, starting in its `URammsMjSimControlComponent::InitialKeyframe` when it has one), including ones spawned later |

A run overrides the level with `-RammsPhysics=MuJoCo|Chaos|Auto` on the command line or the
`ramms.Physics.Engine` console variable (the command line wins); `URammsPhysicsEngineSubsystem::GetEngine()`
says which engine the level ended up on, and the log names it (`LogRammsPhysicsEngine: Chaos simulates the
level's 9 articulation(s)`).

Self-collision: Chaos never collides a joint's two bodies. MuJoCo filters the same pair only when the
parent moves; a body hinged to a base welded to the world (a cabinet's door, a bin's lid) collides with
it unless the MJCF `<exclude>`s the pair. RammsWorldGen's `Tools/simready_mjcf.py` writes those
`<exclude>`s, so its SimReady models open and close alike on both engines.

Tests and measurements are in ramms-sim's `Scripts/pie_tests/chaos_articulation/` and
`doc/chaos_physics_backend_plan.md`.

## Many recorded robots at once

`ARammsRobotReplay` plays what a simulation outside Unreal recorded of many robots of one kind: a hundred curb crossings
of ramms-sim's bench side by side, say, each on ground of its own. Nothing of it is simulated here. The robots look as the
one in the level does: every visible static mesh of that `AMjArticulation`, by the MuJoCo body it is on, is drawn as an
instance a recorded robot, so no mesh or material goes into the file. What is no static mesh (skeletal ones, what is made
as the level begins) is not drawn, and of a robot that has none nothing is.

In a level that is playing with a robot of that kind:

| Console | |
|---|---|
| `ramms.RobotReplay <file> [speed]` | plays the file beside the level's robot, in a loop, and shows all of it |
| `ramms.RobotReplay.Speed <x>` | times as fast as it was; 0: it stands still |
| `ramms.RobotReplay.Time <s>` | to that time of the recording |
| `ramms.RobotReplay.Stop` | the robots are gone, and the view is as before |

From a Blueprint: `PlayFile`, or place the actor and call `Load`. `Spacing` and `Columns` lay them out.

`mujoco/robot_host/recording.py` in ramms-sim writes the files, from anything with robots in MuJoCo; the format is in
`RammsRobotReplay.h`. `Scripts/curb_bench/curb_bench.py replay <run> --unreal` does it for a run of crossings, and plays it.

It is for the editor, and has not been tried in a packaged build: there a material is drawn on instances only if it was
saved with *Used with Instanced Static Meshes* on, and URLab's `M_MuJoCo_Master` is not. (The editor turns that on by
itself while it plays, so it may ask to save the material when it closes. There is no need to.) A file over 2 GB is not
read: that is about a thousand crossings.

Each frame moves every instance. A robot of 168 bodies and 516 meshes runs in the editor at 45 frames a second 36 at a
time, at 38 a hundred at a time and at 27 three hundred at a time; standing still, all of those run at 65 to 70.

## Generated worlds in MuJoCo

A RammsWorldGen level (an `ARammsWorldGenerator`) reaches MuJoCo exactly: **`ARammsMjWorldGenContributor`**
(a URLab `IMjSceneContributor`) turns the generator's collision shapes
(`ARammsWorldGenerator::GatherCollisionShapes`, see RammsWorldGen's README, "Collision shapes") into static
geoms on MuJoCo's world body, so what MuJoCo collides with is what Chaos collides with. A 15 cm curb face
stays a vertical 15 cm step; URLab's `AMjHeightfieldActor` would make it a slope one sample wide.

| Shape | MuJoCo |
|---|---|
| Box | `box` geom |
| Convex hull | `mesh` geom over a `<mesh>` of the hull's vertices (no faces: MuJoCo hulls them), shared by content hash, so identical props share one asset |
| Height grid (curb ramp flares, mounds) | `hfield` geom over an `<hfield>` with the grid's samples, shared by content; MuJoCo splits each cell along the same diagonal the grid does |
| Sphere, capsule | `sphere`, `capsule` geom |
| A hull flat to 0.01 mm | the thin `box` it fills (MuJoCo cannot hull a flat set) |

Positions, rotations and mesh vertices go through URLab's own conversion (`FMjPosition3::FromUnreal`,
`FMjQuatRot::FromUnreal`, `URLabAxisConv::UePositionToMj`: centimetres to metres, Unreal's Y mirrored).
Geoms are in collision group 3 (MuJoCo's viewers and `URammsMjCompiledGeomRenderer` leave it out); the level
already shows them. They never collide with each other (MuJoCo skips pairs welded to one body), so the cost is
the broadphase; the log gives counts and times per compile:

```
LogRammsMjWorldGen: <contributor>: exported <n> shapes as <n> geoms (<b> boxes, <m> meshes over <a> shared assets, <h> hfield geoms over <f> fields, <r> spheres/capsules, <z> flat hulls as boxes) in <t> ms (gather <g> ms)
LogRammsMjWorldGen: <contributor>: <n> world geoms in the compiled model; compiled and bound <t> ms after authoring
```

**Friction** is per surface (`SurfaceFriction`: asphalt, concrete and curb 1.0, brick 0.8, cobble 0.7, foliage
0.5, grass, dirt, gravel and wood 0.6, metal 0.5, mud 0.4, glass 0.4, water 0.3). The `Default` surface (a
shape no label or material names, which is most static meshes) and any surface the table does not list take
`DefaultFriction`, 1.0. All with priority 0 and MuJoCo's default solver parameters. Robot geoms keep their
tuning: a higher-priority one (the omni rollers) uses its own parameters outright, and an equal-priority one
takes the larger sliding friction of the pair, so a surface under the robot's own friction changes nothing.
Hard surfaces and `Default` are 1.0 because the flat slab this replaces was: a robot geom at 0.9 (RAMMP Gen2's
`collision` class, its drive links included) gets 1.0 there, as it did on the slab. A softer surface lowers a
contact only as far as the robot geom's own friction: RAMMP Gen1's geoms (1.0) and the omni rollers (priority 1)
see no change anywhere, and Gen2's 0.9 geoms see 0.9 on grass, cobble or brick instead of the slab's 1.0.

**When it is added.** `URammsPhysicsEngineSubsystem` places one per generator when the level runs on MuJoCo
(Engine MuJoCo, or Auto with an `AAMjManager` in the level, which the log says, since it changes what such a
level's manager compiles), unless `ARammsPhysicsSettings::bMuJoCoWorldShapes` is off or the level samples its
terrain with an `AMjHeightfieldActor` (the two together would round the curb faces again; remove the
heightfield). `ramms.mj.WorldShapes` overrides: 0 never, 1 as described, 2 always. An exported world is the
ground, so the flat slab is not added (`SuppliesGround` checks cheaply: the first piece or mesh with a shape
answers it). A placed contributor is kept as it is, and its generator gets no second one; a contributor with no
`Generator` exports every procedural piece in the level, so then no generator gets one. An actor MuJoCo already
has through a `UMjQuickConvertComponent` is never exported again.

**Regeneration.** The contributor binds the generator's `OnWorldGenerated` and recompiles the scene on the
next tick (`AAMjManager::CompileModel`: robots keep their state, a failed compile keeps the old model). A
recompile for any other reason reuses the authored spec, and a queued recompile that another compile already
served (the manager's first, another contributor's) is dropped. `ramms.mj.RecompileWorldShapes` re-exports and
recompiles by hand (after moving pieces in PIE, or changing the radius).

**Region.** `ExportRadius` (or `ramms.mj.WorldShapesRadius`, metres) keeps only what lies within that
distance in plan of the generator's suggested start: worth it for a large downtown.

**Overlay.** `ramms.mj.DrawWorldShapes 1` draws the geoms as MuJoCo compiled them (from `mjModel`, through
URLab's conversion back to Unreal) over the level: boxes green, meshes cyan, height fields yellow with
MuJoCo's cell diagonals, spheres and capsules magenta; `2` draws them over everything,
`ramms.mj.DrawWorldShapesRadius` (default 40 m around the view, 0 for all) limits them.

`Ramms.MuJoCo.WorldGenExport.MatchesChaos` compiles every piece kind, ground prisms and humps included
(and pitched, rolled and scaled pieces), and compares MuJoCo's own ray (`mj_ray`) with Chaos's trace of each
piece: within 2 mm. `Ramms.MuJoCo.WorldGenExport.NoDoubleExport` checks that no generator gets two
contributors (nor any, beside one with no `Generator`) and that quick-converted actors are left out.
`Ramms.MuJoCo.WorldGenExport.SeamContacts` sweeps a sphere, a wheel-like cylinder and a roller pad, 2 mm in,
across where two pavers meet. Separate geoms meeting at a seam give the far one's edge a contact whose normal
leans sideways (measured before the fix: 0.28 of the sphere's, 0.19 of the wheel's, all of the roller pad's), so
flush neighbours are exported as one geom (RammsWorldGen merges flush GroundPrisms parts and flush boxes): across
flush pavers the test requires no lean over 0.01, and at a 6 mm lip it requires the step to remain (sphere at
least 0.4, wheel 0.25, roller pad 0.9).

## The arm's target: frames, units and conversions

`URammsMjEndEffectorController` (`RammsMjEndEffectorController` in Python) runs the arm's IK on the physics
thread and takes its target in MuJoCo's convention. The rest of the Python surface (`MjBody.get_world_position`
and `get_world_rotation`, actor locations) is in Unreal's.

| | Unreal | The controller's target |
|---|---|---|
| Units | centimetres | metres |
| Axes | left-handed: X forward, Y right, Z up | right-handed: x forward, y **left** (Unreal's −Y), z up |
| Frame | the world | the arm's base frame with `bTrackBaseFrame` (the default), else the MuJoCo world (Unreal's world in metres, Y mirrored) |
| Point | | the `EndEffectorSiteName` site: on the Gen3 + 2F-85, `pinch`, between the fingertips, about 21 cm beyond `bracelet_link` |
| Rotation | `FQuat(X, Y, Z, W)` | MuJoCo `[w, x, y, z]` = `[W, −X, Y, −Z]` |

**The base frame** is the body the arm's root (`ArmRootBodyName`, `base_link`) is mounted on: the seat on the
RAMMP robots, so the target rides the seat as it moves. For an arm on its own (`gen3_2f85_fixed`) it is
`base_link` itself. The target is stored relative to that body and resolved against its pose every physics step.

**The calls** (Python names):
- `set_target_position(p)`: where the site should be, metres in the target frame (the table's Frame row). It
  keeps the target's orientation, so call it once `is_target_initialized()` is true. After an emergency stop or a
  power loss clears, call it without waiting: `is_target_initialized()` stays false until the arm is asked to
  move, and this call is the ask. It queues the position, and the next physics step takes the orientation from
  the pose the arm stands in. Ignored while `is_stop_held()`.
- `move_target_by(delta, rotator, local)`: adds `delta`, metres along the target frame's MuJoCo axes (with `local`,
  along the target's own axes, the gripper's), and turns the target by `rotator` about the same axes,
  right-handed: `roll` about x, `pitch` about y, `yaw` about z, applied as yaw · pitch · roll. A move is dropped
  while the target is unseeded: for one physics step after `resync_target_to_current_pose()`, a reset or the end
  of a stow. The first move after an emergency stop or a power loss only re-seeds the target where the arm stands.
- `resync_target_to_current_pose()`: the target from the site's measured pose, on the next physics step.

So on an unrotated base `move_target_by(unreal.Vector(0, 0.10, 0), unreal.Rotator(), False)` moves the gripper
10 cm toward Unreal's **−Y**, and an Unreal location divided by 100 given to `set_target_position` is wrong twice
over: its origin is the world's, not the base's, and its Y is mirrored. (With `track_base_frame` off only its Y is
wrong.)

**Unreal world location to target, and back.** Take the base frame's pose from its `MjBody` (it reads MuJoCo's
own pose, in Unreal's convention), put the point in that frame, then mirror Y and change units. With
`track_base_frame` off the target frame is the MuJoCo world, which URLab lays on Unreal's world: there is no base
pose to take out, and `target_frame_body` returns `None` for it.

```python
import unreal

def target_frame_body(arm, ctrl):
    """The body the controller's target is relative to: what the arm's root is mounted on, else the root.
    None when the target is in the MuJoCo world (track_base_frame off)."""
    if not ctrl.track_base_frame:
        return None
    root = next(arm.get_body(n) for n in arm.get_body_names() if n.endswith(ctrl.arm_root_body_name))
    parent = root.get_attach_parent()
    # URLab gives the world body a component too (MuJoCo body 0): an arm mounted there is an arm alone.
    mounted = isinstance(parent, unreal.MjBody) and parent != arm.get_body_by_mj_id(0)
    return parent if mounted else root

def world_to_target(base, location_cm):
    """Unreal world location (cm) -> the controller's target (m, MuJoCo axes; base frame, or world for None)."""
    p = location_cm
    if base is not None:
        p = base.get_world_rotation().unrotate_vector(location_cm - base.get_world_position())
    return unreal.Vector(p.x / 100.0, -p.y / 100.0, p.z / 100.0)

def target_to_world(base, target_m):
    """The controller's target (m) -> Unreal world location (cm)."""
    p = unreal.Vector(target_m.x * 100.0, -target_m.y * 100.0, target_m.z * 100.0)
    if base is None:
        return p
    return base.get_world_position() + base.get_world_rotation().rotate_vector(p)

ctrl = arm.get_component_by_class(unreal.RammsMjEndEffectorController)
base = target_frame_body(arm, ctrl)
goal = world_to_target(base, unreal.Vector(-20.0, 70.0, 110.0))
# Wait for the seed, except after a stop clears: then the target stays unseeded until this call asks the arm to move.
if ctrl.is_target_initialized():
    ctrl.set_target_position(goal)
```

Checked on `Map_GraspTestURL` (the arm alone) and on RAMMP Gen1 turned 35° (the arm on its seat): Unreal world
goals 10 cm away were reached within 0.4 cm across, with the gravity sag below on top (next paragraph). With
`track_base_frame` off, on `Map_GraspTestURL` (the arm's actor at (−85, 70, 70) cm), within 0.13 cm across.

A delta converts the same way without the translation: `unrotate_vector` it by the base's rotation (not with
`track_base_frame` off), mirror Y, divide by 100. A target converted once rides the base from then on, like any
target; to hold a point fixed in the world while the robot moves, convert it again every tick.

**Why the arm sits below its target.** The IK is proportional on the measured pose (`ctrl = qpos + StepGain · Δq`)
and the arm's position servos get no gravity compensation, so at rest each servo holds its link up only by
standing off its command, by τ_gravity / kp. The site settles 1-2 cm below its target near full reach, and more at
a lower `StepGain` (about 12 cm at 0.05 on `Map_GraspTestURL`). `resync_target_to_current_pose()` takes that
sagged pose as the new target, so each re-sync lowers the arm by the sag again. Gravity compensation is the
planned fix (`doc/mujoco_sim_roadmap.md` in ramms-sim, "Arm: gravity compensation").

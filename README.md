# Open Road Simulator

An open-ended soft-body vehicle physics sandbox. Drive, crash and break five
vehicles on a proving ground or a 1 km² open-world valley. Physics is
real, not animated: every vehicle body is a node/beam structure that bends,
crumples and tears, and damage feeds back into handling and engine
performance.

* **Simulation core: Go** (`sim/`). All physics and vehicle logic.
* **Presentation: Unreal Engine 5** (`unreal/OpenRoad/`). Rendering,
  terrain and prop visuals, cameras, HUD/menus, procedural audio and input.
* **Bridge: a plain C ABI.** The Go core is built as a shared library
  (`-buildmode=c-shared`). A small UE5 C++ plugin loads it at runtime.
  Unreal does not run Go code itself; the plugin's C++ only forwards inputs
  and reads back simulation state.

```
┌──────────────── Unreal Engine 5 (C++) ─────────────────┐
│ GameMode → WorldActor (steps sim, builds terrain/props)  │
│ PlayerController (input, menu) → VehiclePawn (mesh from  │
│ simulated nodes, wheels, 4 cameras, synth audio) → HUD   │
└───────────────┬─────────────────────────────────────────┘
                │ openroad.h  (C ABI, POD structs, caller-owned buffers)
┌───────────────▼──────────── libopenroad (Go) ────────────┐
│ world      fixed 2000 Hz stepping, parallel islands      │
│ vehicle    assembly, steering, ABS/TCS, damage model     │
│ softbody   nodes/beams, plasticity, fracture, contact    │
│ tire       combined-slip magic formula + bristle model   │
│ powertrain engine, clutch, gearbox, open/locked/LSD diffs│
│ env        heightfield, surfaces, props, maps            │
└──────────────────────────────────────────────────────────┘
```

## Physics overview

| System | Implementation |
|---|---|
| Soft body | ~100–130 point masses and 600–850 beams per vehicle, generated procedurally from a body shape. Beams have stiffness, **implicit** damping (stable at any damping value), a plastic yield force with strain hardening (metal stays bent), and break by force or by tearing. Crumple zones, a stronger safety cell, breakable bumper mounts, and engine and radiator nodes are all built in. |
| Integration | Symplectic Euler at 2000 Hz. |
| Suspension | Each wheel has a real travel degree of freedom with its own unsprung mass: spring with preload, separate bump and rebound damping with a digressive knee, progressive, damped bump stops, a hydraulic top-out stop on rebound, and anti-roll bars. Two geometries: **independent** (camber gain) and **solid axle** (both wheels tilt together). The wheel mounts to a small cluster of chassis nodes. Its orientation comes from a shape-matched frame of that cluster, so a bent chassis really misaligns the wheel. |
| Tires | Normalized magic-formula curve with a friction ellipse for combined slip, load sensitivity, camber loss, rolling resistance, and surface-specific grip, peak slip and falloff. Off-road tires grip better on loose ground. A bristle (brush) model takes over at low speed so parked cars hold on slopes. |
| Surfaces | Asphalt, concrete, dirt, gravel, grass, mud and sand. Grip, slip behavior and rolling resistance differ per surface. Loose surfaces add small-scale bumps that the suspension feels. |
| Powertrain | Torque curve, engine friction and braking, idle controller, rev limiter, launch clutch or converter creep, manual and automatic gearboxes with a shift schedule, and FWD/RWD/AWD with open, locked or torque-sensing LSD differentials (front, rear and center). Clutch, diffs and brakes are solved as clamped velocity constraints, so the driveline stays stable even locked in first gear. |
| Damage | Per-part plastic work and broken beams for every panel and the structure: bumpers, hood, trunk / tailgate, roof and pillars, four doors, fenders, quarters, the **chassis** in three zones (front rails and crumple zone, the cabin floor and sills, rear rails), engine and radiator. Doors, hood and trunk are separate two-layer panels that dent on their own; fenders and quarters are body skin that dents apart from the rails. **Contact stops** keep the exterior out of the interior: a door skin can dent in about 7 cm, then bears on the cabin cross structure; the hood crumples down onto the engine block. The structure report measures chassis bend and cabin intrusion. Consequences: a bent front chassis bends the steering rack (less lock), a crushed door jams (you climb out the other side), crushed bodywork pressed onto a tyre rubs and slows it (and can cut it), a hood whose latch has torn blows open at speed. Wheel corners track bent arms (toe/camber), spring and damper damage, flats and collapse. A damaged radiator leaks coolant, the engine overheats, loses power and misfires, and can eventually seize. |
| Engine | Every combustion vehicle (and any added later: it is built from the engine's name, size and mass, never per model) gets an engine that is its own soft-body assembly, laid out from its engine type (inline-six, V8, twin-turbo V6, transverse or truck diesel, cab-over twin). Its components have their own nodes, mass and material: an iron or aluminium **block** that bends under a heavy squeeze and **cracks** (beams that fail in compression, not only in tension), an eight-node **cylinder head** per bank held down by head-bolt/gasket beams, a thin steel **oil pan** with a sump, an **intake manifold**, steel **exhaust manifolds** on studs, the **accessory drive** (timing cover, pulleys, belt, water pump, alternator, fan) on brackets at the front, the **gearbox** and bellhousing behind the block on its own mount, **coolant hoses** to the radiator, and the crushable **radiator**. Contact stops carry the crash into them from every side: the nose and radiator into the accessory drive and the block, the block into the firewall, the inner fenders into the sides of the engine, the hood down onto the heads, intake and pulleys; the pan meets the ground, and blows straight onto the engine load it through its own colliding nodes. Each component's damage is its own plastic work and broken beams, so it depends on how hard and from where the engine is hit; a light knock leaves it alone. **What you see is what the physics did:** every engine component is drawn on an eight-node deformation cage, so a bent block, a head crushed by the hood, a dented pan or a pushed-in pulley end is drawn bent; parts torn off fall away as debris. Consequences: a holed radiator, torn hose or thrown belt (stopped water pump) loses coolant and overheats the engine; a bent head or a lifted, shifted or crushed gasket loses compression (misfire, less power, steam); a cracked intake leaks air; a torn exhaust manifold costs a little power; a cracked block or a dented or torn-off pan leaks oil (blue smoke), and an engine run dry wears and seizes; a cracked or misaligned bellhousing makes the clutch slip, a torn-off one drives nothing; overload on the block bends rods inside. A wrecked or seized engine stops and cannot be restarted. The damage panel lists every component, how far the castings are bent and any loss of drive. |
| Collisions | Nodes collide with the terrain and static props (boxes, ramps, walls, trees, poles). Vehicles collide with each other via nodes against skin triangles plus volumetric node spheres. |
| Multithreading | Each frame, vehicles that can't touch are split into islands. Each island runs all its substeps on its own goroutine, so there is no per-substep barrier. The results are bit-identical to stepping each vehicle alone. |

### Vehicles

| Id | Vehicle | Character |
|---|---|---|
| `sedan` | Meridian 2.8 Sedan | 1980s family car: soft, lots of roll, RWD, solid rear axle, 4-speed auto |
| `sports` | Vanta GT | 300 kW coupe: stiff, wide tires, LSD, downforce, light structure |
| `pickup` | Hauler 1500 | V8, body-on-frame (strong), leaf-sprung solid rear axle, open bed |
| `suv` | Ridgeback 4x4 | Solid axles with 30 cm travel, AWD with LSD center and rear, mud tires |
| `van` | Courier Van | FWD diesel, tall, rolls a lot, thin panels |
| `sparrow` | Sparrow Microtruck | Three-wheel cab-over microtruck: 650 kg, 0.66 L twin, one front wheel; agile, twitchy and tippy |
| `relic` | Halcyon '58 Saloon | Late-1950s two-door: soft springs, 3.4 L iron six, three-speed automatic, skinny tyres, drum brakes. Locked until the Campaign is complete |

The **Sparrow** is a light three-wheeler with a box-shaped front: a short
flat hood, an upright square fascia with a slatted grille between square
inset headlamps, and a full-width bumper with wrap-around corners and
indicators. The box nose is real soft-body structure (flat hood and
fender panels, a square bumper station), so it crumples, dents and sheds
its grille, lamps and bumper like any other nose. Its single front wheel is
simulated as two narrow wheels a few centimetres apart, so the existing
suspension, driveline, damage and grab systems work unchanged. It leans
hard and can tip over. With *Speed-sensitive steering* on (the default),
steering lock is also capped at about 0.42 g of cornering. That keeps it on
its wheels at any speed: it leans and briefly lifts a wheel on turn-in.
Switch the assist off and a hard swerve at 40 km/h rolls it over. A
secret mission unlocks a permanent tuned version: wide-track rear axle,
stickier tyres, firmer springs and sharper steering.

Measured with `orsim` on the proving ground (asphalt, assists on):

| | 0–100 km/h | 100–0 km/h (ABS) | Max lateral (r=22 m) |
|---|---|---|---|
| Sedan | 9.2 s | 37.9 m | 0.94 g |
| Sports | 5.7 s | 33.1 m | 1.06 g |
| Pickup | 8.3 s | 42.0 m | 0.81 g |
| SUV | 9.0 s | 45.0 m | 0.75 g |
| Van | 12.4 s | 41.7 m | 0.79 g |

### Maps

* **`proving_ground`**: compact test map (the prototype). Asphalt pad with
  a table-top jump, a drop kicker, a platform with ramps, speed bumps, a
  washboard, an articulation course, curbs, a crash wall, offset barriers,
  a pole and an angled wall, plus strips of every surface type.
* **`valley`**: 1 km × 1 km open world. Rolling hills and a big ridge, an
  asphalt ring road (grade-limited to 10%), dirt and gravel tracks, a
  forest of ~2500 trees, an industrial estate with warehouses, containers
  and a loading dock, a parking lot, a small town, a muddy lowland, a sand
  patch, and the proving ground at the center.

## Play it in your browser (no Unreal needed)

```sh
./play.sh                              # proving ground, sedan
./play.sh -map valley -vehicle suv     # open world
```

This starts the Go simulation and opens `http://localhost:8080`. The
browser renders the world with WebGL and sends your controls to Go. You only
need Go installed; there is no C++ and nothing else to download. Press
**Ctrl+C** in the terminal to quit. (Code: `sim/cmd/orplay`.)

### Campaign mode

When the game opens you choose **Campaign** or **Free Roam** (the
Campaign is also in the Tab menu, and `http://localhost:8080/#campaign`
opens it directly). Four missions, played in order, tell the story of the
Halcyon '58:

| # | Mission | Vehicle | Goal |
|---|---|---|---|
| 1 | Cargo Delivery | Sparrow Microtruck without its cage | Drive 16 loose cardboard boxes from the village to the industrial depot. Each box is its own soft body: they slide, stack, collide with each other and the bed, and bounce out on bumps. At least 12 must arrive; three stars with at most one lost. |
| 2 | **Parts Run** (new) | Hauler 1500 | The depot foreman, pleased with the delivery, hands over what the Halcyon's owner has hunted for years: original parts for the old saloon. Six crates loose in the Hauler's bed, from the depot to Mira's restoration garage downtown, before it closes in five minutes. At least five must arrive; three stars for every crate in under 2:30. |
| 3 | Checkpoint Challenge | Halcyon '58 Saloon (lent) | Drive through eight glowing arches in order: round four city blocks, out on the west road, over the river bridge and down a country road. The HUD shows `CHECKPOINT n/8` and points to the next arch. An arch counts only when the car passes through it forwards, within its width, and only when it is the next one; driven-through arches turn green. |
| 4 | **Homecoming** (new) | Halcyon '58 Saloon (restored, lent) | Night. Take the restored Halcyon from Mira's garage back to its owner in the village, through nine arches: out of the city, over the river bridge, down the country road. Keep the damage under 10 % or the mission fails (the HUD shows it); three stars under 3 % and 2:30. |

Stars (up to 3 per mission) depend on the load delivered, the time and, in
Homecoming, the damage; progress, stars and personal bests are saved, and
finished missions can be replayed. New achievements: *Parts Runner* (every
crate) and *Mint Condition* (Homecoming under 3 % damage). The
**Halcyon** is locked in free roam (it can't be spawned, entered or carried
over by changing map) until Homecoming is won; then it is yours. A save from
before the new missions keeps everything: missions already done stay open
and a Halcyon already earned stays yours. A failed or abandoned mission puts
you back in the Meridian. Records of earlier campaign missions are removed
from old save files.

### Tasks and achievements

* **Tasks** (Tab → Tasks, or the main menu): every map has its own board,
  built from the map itself: drive to its furthest named places, reach a
  speed its roads allow, cover 2 km, refuel at one of its petrol stations,
  clear its table-top jump, or stop from 80 km/h within 40 m. (The old
  drift task is gone, and its saved records are no longer shown.) The objective shows on the HUD; tasks complete
  automatically, are saved with their best time and can be repeated.
* **Achievements** (main menu or Tab): driving achievements (distance, top
  speed, air time, maps explored, a wreck, fuel pumped, tasks done), the
  campaign's and the secret ones. Each is checked against the simulation,
  announced once when earned and saved; the page shows how far along you are.

### Challenges

Tab → Challenges, or the main menu (`#challenges` opens the page). Each
challenge loads its map, gives you its car on the start line and saves
your best time and medal (bronze, silver, gold). Recovering the car ends the
run. There are no drift challenges.

| Challenge | Map, car | Goal | Gold |
|---|---|---|---|
| Circuit Time Attack | Circuit, Vanta GT | One lap from the grid through the arches placed every 380 m round the track. | under 2:10 |
| Quarter Mile | Drag strip, Hauler 1500 V8 | 402 m from a standing start; the clock starts when the car moves; split at 201 m. | under 16.3 s |
| Mountain Pass Race | Mountain, Kestrel KX Classic | Race a rival up the serpentine from the valley to the top arch. The rival is a ghost car on the HUD and in the world, driving the pass at a quick, tidy pace. Arrive first to win; your lead decides the medal. | lead over 10 s |

### Nitro and hazard lights

* **Nitro: ` (the Ё key on a Russian layout).** Switches the nitro on or
  off. While it is on and you are on the throttle, the engine makes 60 %
  more torque, so the car really accelerates harder (it goes through the
  normal powertrain and tyres). A bottle lasts about 6 s of boost and
  refills over about 45 s while switched off; an empty bottle switches
  itself off. Electric motors have none. You see blue flames from the
  exhaust and a nitro bar on the dashboard. On Mac keyboards, where the
  Ё key reports itself differently (IntlBackslash), it works too. The
  "Nitro ON / off" message appears on the left, under the vehicle panel,
  so it no longer covers the controls help (status messages, toasts and the
  achievement pop-up all moved clear of it).
* **Hazard lights: ' (the Э key).** Every turn signal blinks together, at
  any speed, parked or driving, until you press it again (or a turn signal
  key). The dashboard shows both arrows. It's a client-side light: other
  cars' state is not saved.

### Missions

Tab → 🗺 Missions, or the main menu (`#jobs` opens the page): nine
standalone missions, each with its own briefing, goals and reward, its
own vehicle and map. Routes follow the maps' real roads: glowing arches
count when driven through in order; a stop zone needs you to stand still
for a moment. Stars come from the time (and the cargo); records are saved
and every mission can be replayed.

| Mission | Kind | Vehicle, map | Goals | Reward |
|---|---|---|---|---|
| Market Morning | Delivery | Hauler 1500, Open World | Ten loose crates from the village farm to the city market; at least 8 must arrive. | Harvest Orange paint, *Market Gardener* |
| Rush Hour Courier | City | Pico hatchback, City | Stop at four addresses in order within 4:00. | Courier Yellow paint, *Signed For* |
| Three-Wheel Trial | Three wheels | Sparrow, Off-road park | Every arch of the long dirt trail without rolling it. | Sparrow Teal paint, *Tripod* |
| Beat the Clock | Time trial | Vanta GT, Metro City | 1.8 km of expressway within 1:15. | Chrono Silver paint, *Against the Clock* |
| Valley Express | Long route | Ridgeback 4x4, Open World | Three stages: forest track, ridge trail, north road to the city. | Valley Green paint, *Long Hauler* |
| Emergency Call | City | Sentinel fire engine, Metro City | Reach the fire and stop at the scene within 2:00. | Signal Red paint, *First Responder* |

The paints are chosen in Tab → Cosmetics.

**The Arden missions** are played in order, and finishing all three earns
the **Arden Vireo** (sedan, estate and hatchback) for free roam; the first
one also earns the black Vireo V6 on its own:

1. **Escape**: you're in the *Hauler 1500 'Rust Bucket'*, a thirty-year-old
   pickup with faded paint and rust everywhere but a breathed-on V8, and the
   black *Arden Vireo V6 'Shadow'* (an early-2000s sedan) is after you. Get
   out of the industrial estate, through the city and up the forest track
   to the finish. The sedan is a full soft-body car driven by a determined
   driver: it follows the road at the speed the bends allow, closes in on
   the straights and sits on your tail; it can be outrun, shaken off,
   crashed or left stuck (then it rejoins the road behind you). If it stays
   within 6 m of you for 3 seconds you're caught and the mission fails;
   reach the finish and the black sedan is unlocked in your garage. (This
   replaces the earlier first Arden missions, the flatbed crate delivery
   and The Last Train; their old save records are removed.)
2. **Three-Wheeled Adventure**: the Sparrow up the old airstrip road and
   along the new depot road, over the new river bridge, to the depot.
3. **The Long Road**: 4.5 km of the motorway ring in the Meridian sedan,
   in three stages.

Cargo stays in a bed while the bed's walls hold it: a box can no longer
slip through a pickup's tailgate or sides under hard acceleration, but it
can still bounce out over the top, slide off a flatbed, or fall out once
the tailgate is torn off.

### Arden Vireo (sedan, estate, hatchback)

A fictional early-2000s family car (1.8 L 16-valve four, front-wheel
drive, four-speed automatic, 1210–1320 kg) in three bodies, each generated
with its own geometry and soft-body structure: the **sedan** with a
separate boot, the **estate** with a long roof, load bay, roof rails and
tall lamps in the rear pillars, the **hatchback** with a short tail,
raked tailgate and roof spoiler. Each body has its own grille (chrome
oval, three-bar oval, black mesh) and interior trim (grey, two-tone beige,
dark), swept clear-lens headlamps with projector bulbs, fog lamps, and its
own tail lamps. Headlamps, indicators (the hazard lights too), brake and
tail lamps work. The doors, bonnet, boot or tailgate, bumpers, lamps,
mirrors, engine and the cabin's seats, dashboard and column are separate
parts that bend, break and come off as in every other car. Locked until
the three Arden missions are complete (the garage says so).

**Arden Vireo V6 'Shadow'**: the sedan body in gloss black with
blacked-out trim, a black mesh grille with a thin red line, a boot spoiler
and black leather with red inserts; a 2.5 L V6, lowered sport suspension,
wider tyres and bigger brakes. It is the pursuer in the Arden mission
Escape, and yours (in the garage) once you have got away from it.

### The new river bridge

Open World has a new **depot road** from the village straight to the
industrial depot. It crosses the river on its own bridge, so the Sparrow
(and everything else) no longer has to ford the river and drown its
engine on the way to the depot. Like all the map's bridges it is
generated from the road: a concrete deck flush with the road at both ends,
approach ramps and railings. **Every bridge now also stands on concrete
piers** (a pair of columns under a cross beam every 9 m wherever the deck
is well above the ground). The Cargo Delivery campaign mission is
unchanged; the route now has a proper bridge.

### Aircraft

**F2** (or Tab → ✈ Fly the plane, or `http://localhost:8080/#fly`) puts the
*Skylark trainer*, a light two-seat high-wing plane, at the start of the
map's runway: the airstrip on **Open World**, otherwise the longest clear,
straight paved road of at least 450 m with room to climb away beyond it
(Metro City, Highway, Drag Strip and Circuit have one; the other maps
don't). Your car stays where you left it, with the handbrake on.

* **Controls:** W / S move the throttle lever (it stays where you put it);
  ↓ pulls the nose up and ↑ pushes it down (as in a flight sim); A / D (or
  ← / →) roll; Q / E rudder and nose-wheel steering; Space brakes; C changes
  camera (chase, or the cockpit with its panel, seats, yokes and pilot);
  Enter climbs out when stopped on the ground and gets back in beside the
  plane; R puts a new plane on the runway.
* **Flying:** full throttle, rotate at about 110 km/h, climb at around
  150 km/h. Bank to turn. To land: power off, line up, come down gently,
  flare just above the runway and brake. The *Aviator* achievement is for
  taking off and landing in one piece.
* **Soft body.** The plane is a node-and-beam soft body like the cars:
  fuselage frames, the cabin, the engine on its mount, two wings (four
  nodes per section, spar caps, a strut), tailplane, fin and three gear
  legs, each part with its own beams and its own mounts. Collisions with
  the ground, buildings, trees and props deform it through the node
  contacts, and the damage follows the force: a normal landing leaves it
  untouched, a hard one bends or breaks the gear legs, a wing tip caught on
  the ground bends that wing, a dive into the ground crushes the cabin.
  Parts can tear off (they fall away on their own). The HUD lists each
  part's condition.
* **Flight physics.** Lift from the angle of attack with a stall above 15°,
  induced and parasitic drag, sideslip, pitch/roll/yaw moments with
  damping, thrust that fades with speed; the forces are handed to the
  structure as a rigid body's acceleration field, so an intact plane flies
  cleanly. Damage changes how it flies: a bent wing loses lift and the
  plane rolls towards it, a damaged tail loses pitch stability and elevator,
  a damaged fin the rudder; a propeller strike or a wrecked engine stops
  the engine. At the map's edge the plane is turned back. It doesn't
  collide with cars.

**Air traffic.** On every map but the proving ground and the haunted
forest, aircraft (Skylarks and the twin-engined *Heron 40* commuter
airliner) cross the sky now and then, high up, each on its own course,
height and speed. **Every aircraft in the game is a soft body**: each
flight is the same node-and-beam airframe as the player's plane, flown by
its crew (an autopilot that holds course, height and speed through the
controls). High in clear air its contact search is skipped, which keeps it
cheap; anything low down or near buildings collides and deforms as usual.
Very rarely (about one flight in 18, never twice within ten minutes, and
only as it passes near you) one gets into trouble: an engine fire, a wing
failure or a tail failure, chosen at random, applied as damage to that
part of its airframe. A MAYDAY toast, then it spirals down, burning or
smoking, hits the ground somewhere nearby and breaks up, its wings, tail
and fuselage bending and tearing with the impact, and stays as a wreck for
ten minutes.

### Fixes in this update

* **Freezes while driving.** The physics loop held the world lock for up
  to 200 substeps at a time whenever the machine fell behind (traffic,
  several cars, crash debris, a slower computer), and each frame needs
  that lock once per vehicle, so it queued behind one such batch every
  time: with three busy cars the game dropped to 14 frames a second, with
  six to 6 (a quarter of a second per frame). Physics now runs in short
  slices and lets a waiting frame go first; with ten busy cars frames
  still come back in about 13 ms. If the computer cannot keep up, the
  simulation runs in slow motion instead of freezing the controls.
* **Throttle that did nothing.** Each `./play.sh` opens a new browser tab,
  and an old tab reconnects by itself when the server restarts; both sent
  their keys every frame, so the idle tab kept overwriting the driver's
  throttle and brake (the car crawled, braked weakly or not at all). The
  server now takes the controls from the tab with keyboard focus.
* **Sluggish launches.** Pulling away, the automatic read the spinning
  driven wheels as road speed: it shifted into second at walking pace,
  bogged down, shifted back, and every shift cut the drive. It now shifts
  on road speed. Traction control held an 80 % throttle cut for seconds
  whenever a tyre spun; it now trims the throttle in proportion to the
  wheelspin. A hatchback covers 0-56 km/h in 5 s instead of 0-43.
* **Less work per step.** The damage report counted every part's beams by
  scanning all of them, 100 times a second; the counts are now kept.

* **Sparrow (three-wheeler).** Its front is now **one full wheel** on the
  centreline (it was drawn as two small wheels side by side); it is still
  built as two halves at the same point so suspension, damage and
  driveline work as before. It turns properly at town speeds: the steering
  assist that keeps it from tipping now allows for the tyre's slip angle,
  and instead of only a fixed cap it watches the cornering and the lean
  actually measured and eases the lock off when the car leans hard. The
  rear axle has a mild limited-slip differential: with the open one, the
  inner rear wheel lifted in a corner spun up and slammed back down,
  jerking the car about. Stability control, which braked a front half that
  stood on the centreline (no effect), now brakes the whole front wheel
  and cuts the power when the tail steps out; leaning hard, it brakes and
  cuts the power before a wheel lifts far. And for every vehicle: a wheel
  lying on its sidewall (the car on its side) no longer drives, brakes or
  steers. A still-spinning wheel used to shove an overturned car round
  and round, faster and faster, battering it. The physics step is fixed
  (2000 Hz), so a low frame rate doesn't change it.
* **Cargo.** Boxes resting in a bed (or on the boxes under them) are held
  by static friction: their sliding against the bed dies away unless a
  real jolt sets them moving. That hold followed the bed's rotation without
  pushing back on the vehicle, which made a turning microtruck spin itself
  up, so it now pushes nothing back. An overturned bed holds nothing (it
  used to grab boxes lying on the ground beside it). Tested along the new
  depot road with the world stepped in 0.1 s chunks (a 10 FPS lag): 14 of
  16 boxes arrive. Three stars in Cargo Delivery now allow one lost box.
* **The depot road** had a village fence across it and ran into the
  industrial estate's warehouse wall; the fences and hay bales now leave
  gaps where roads run, and the road joins the estate's own access road.
* **Engines.** Dropping into a low gear at speed no longer over-revs an
  engine: that drove a 5.0 V8 to tens of thousands of rpm, wrecked it, and
  the seized engine locked the driven wheels ("damage for no reason"). The
  gearbox now refuses a downshift that would over-rev the engine (with a
  message), and a slipper clutch lets go if the wheels drag the engine past
  its limiter anyway. An engine swap now comes with a final drive matched
  to the new engine's peak-power rpm, and a clutch strong enough for it.
  Engines keep their own character: a weaker engine is still slower.
* **Buildings.** Every pitched roof stood upside down (the two slabs
  tilted the wrong way, a V with the eaves above the ridge); they now meet
  at the ridge. Buildings and houses get windows: a row per storey of
  framed, glazed windows on every wall.

### Traffic performance

Dense AI traffic used to slow the game down badly: every traffic car near
the player ran its full soft-body physics at 2000 Hz, and every car's
nodes were sent to the browser every frame. Now:

* **Physics level of detail.** A traffic car runs its soft-body physics
  only where it could soon touch you: within 40 m, or closing in fast
  enough to get there within 3 seconds (at most four of them at once).
  Every other car glides along its lane, driven by the same driver (lanes,
  lights, gaps, overtaking, braking), which costs next to nothing; it
  switches back to full physics well before it can reach you, so crashes
  with traffic are as physical as ever.
* **Network.** Gliding and parked cars keep their shape, so the frame
  carries only their pose; the browser keeps each car's shape, rebuilds its
  mesh only when its look changes, and draws it with one matrix. A browser
  that lacks a shape asks for it and gets it in the next frame.

Measured with 24 traffic cars on Open World (per 1/60 s of game time):
physics 31.6 → 8.9 ms (what remains is the player's own car), frame
handling 17.8 → 3.9 ms, so the game runs in real time again.

### Bridges

Where a road crosses a river the channel is carved into the terrain, so
every bridge carries the road over the whole carved stretch: the deck
follows the road's own path and height profile, rises into a gentle arch
only where it would pass too close to the water, meets the road flush at
both ends with a short approach ramp, and has railings. The ground is kept
below the deck so no bank pokes through it. Every bridge is tested both ways
at 30 km/h with the saloon, the low sports car and the three-wheeled Sparrow.

### What's in the sandbox

* **Detachable parts:** doors, hood, trunk, tailgate or hatch, bumpers, grille,
  headlights, taillights, mirrors, plates, exhaust, extras (spoiler, spare
  wheel, bull bar, roof rack, sport bar) and the wheels. Each one is its own
  node/beam assembly with breakable fasteners. When a crash breaks them, the
  piece becomes an independent body that falls, bounces and collides.
* **Five unique interiors and grilles.** The cockpit camera has a live
  steering wheel, gauges and pedals, and the glass is translucent.
* **Nine maps**, including a 2 km open world with a city, forest, village,
  rivers and bridges, ponds, hills, an airstrip and hidden spots. Every map
  except the proving ground hides the secret achievement "Reach the End of
  the World" at its edge barrier.
* **Crash test dummies:** press **M** to spawn a ragdoll dummy (up to 12).
* **Dummies in the seat:** press **V** to put the same dummy in your
  vehicle's driver's seat, and **V** again to take it out. **Shift+V** fills
  the next free seat (passenger, then the rear seats on four-door cars with
  room for legs). Each dummy is posed from that vehicle's own seat, wheel
  and pedal geometry, and scaled to fit the cabin (from 0.73× in the low
  sports car to full size in the pickup, SUV and van). A belt-like spring
  holds the pelvis and chest; weaker springs hold the head and limbs. It
  stays seated through driving, cornering and jumps, and in a crash the
  head and arms are thrown forward before it settles back. It moves with
  the car's structure (it follows the seat even when the body bends),
  doesn't collide with its own car's skin, and is removed with the car.
* **Day and night:** a full day lasts 24 real minutes. Set the time in
  the menu (*Simulation → Time of day*). At night, headlights and street
  lamps light the world.
* **Secrets:** three hidden missions in the open world. Nothing marks them
  on the map. The menu's *Secrets* section shows only a riddle for each one
  until you find it. Five secret achievements stay hidden as "???" until
  unlocked, and their names are not even sent to the client.
* **Forest of the Forgotten** (map `forgotten_forest`): endless night and
  thick fog. You arrive in the Ridgeback. Press **Enter** to get out and
  walk (WASD, Shift to run, drag the mouse to look, a weak hand torch).
  Five abandoned cars wait in the clearings:
  * **Approached on foot:** they are only wrecks. Their lights flicker,
    they creak, and the screen edges darken. Nothing attacks.
  * **Climbing in:** press **Enter** at the door. Sit in the cold, silent
    car. Once per visit, after a few seconds, there is a 17.5% chance the
    engine starts by itself. After a try, that car stays cold for 40 s.
  * **A car that starts** runs on borrowed time (75 s), then dies again.
    From then on you can repair it: stop and hold **B** inside it or next
    to it. Its condition rises a few percent per second. At 35% the major
    body damage is mended.
  * **At 50% it is bound:** it always starts and has no time limit. It is
    saved and waits for you in later sessions as an alternative to the
    Ridgeback, but it never feels right. It is down on power, misfires,
    the steering pulls by itself, and the engine sometimes falters.

  Vehicle switching, teleporting and parking are disabled in this mode,
  and ghost cars can't be recovered or respawned: they must be repaired
  by hand.
* **FPS counter:** a real measured frame rate. Toggle it with **F** or in
  the menu.
* **Interaction mode (O, browser client):** press **O**, point at a vehicle
  and hold the left mouse button to grab what is under the cursor:
  * a bolt-on part (door, hood, trunk, bumper, mirror, light, grille, plate,
    exhaust or extra), highlighted in yellow;
  * a wheel;
  * a loose part or a dummy;
  * the whole vehicle, by holding **Shift**.

  Moving the mouse moves the hand, the mouse wheel changes the distance and
  **Q/E** rotate the held object. Releasing the button drops it. Everything
  is driven by spring forces, never teleporting, so mass and inertia matter
  and held objects swing. Pull a part hard enough and its fasteners shear,
  after which you keep holding the torn-off piece. Pull strength (0.5–10×)
  is set with **[ ]** or the menu slider. Every key is rebindable in the
  menu under *Controls*, and the choice is saved in the browser. A panel
  shows what is under the cursor, what is held, its mass and the pull force.

<details><summary>Spoilers: the secret missions</summary>

| Mission | How to find it | Goal | Reward |
|---|---|---|---|
| Night Courier | At night, a contact waits in the far east corner of the industrial estate. Stop next to them. | Take the package to a downtown back street within 5 minutes. Avoid main roads (highways and avenues; crossing one is fine). Don't let damage rise more than 20%. | *Midnight Courier* paint (navy with a cyan underglow at night). **Night Owl** achievement if you take no damage. |
| The Sparrow Challenge | Drive the Sparrow 10 km. A feather then appears at an alley mouth on the south edge of downtown, visible only from the Sparrow. | Alley weave, ramp onto the garage roofs, plank bridge, ramp down, in 34 s, Sparrow only. | Permanent Sparrow upgrade and the **Bird of Prey** achievement. |
| Ghost Ride | At night, drive east on the western highway at over 130 km/h. A faint gate appears on the road. | Beat the ghost to the city: 23.5 s with one hidden checkpoint. Well driven, the sports car makes it with about a second to spare. | *Spectral Flames* exhaust and the **Invisible Driver** achievement. |

Other achievements: **Sparrow Enthusiast** (drive the Sparrow 50 km) and
**Secret Hunter** (complete all three missions). Progress is saved in
`progress.json` next to `achievements.json` in the user config folder.
Teleporting, recovering or repairing the vehicle, switching vehicle and
changing map all cancel a running mission. The menu also has an
*Abandon mission* button.

Each mission is checked by a test in which an autopilot drives the real
physics through it (`sim/missions/drive_test.go`).
</details>

## Building

Developer flags for `orplay`:
* `-profile DIR` keeps achievements and progress in DIR instead of the
  user config folder.
* `-dev` enables the `goto` and `launch` test commands.

### 1. Simulation core (Go 1.23+)

```sh
cd sim
go test ./...                 # all physics unit/integration tests
go run ./cmd/orsim -scenario all -vehicle all   # scripted test drives
go run ./cmd/orsim -scenario crash -vehicle sedan -speed 60 -png crash.png  # wireframe snapshot
go run ./cmd/orsim -bench 16  # performance
```

### 2. Shared library and C ABI test

```sh
scripts/build_lib.sh    # builds build/<Platform>/libopenroad.* and installs it into the UE plugin
scripts/test_capi.sh    # builds the library and runs a pure-C smoke test against it
```

macOS and Linux need only Go and a C compiler. **Windows:** cgo needs gcc, so
run the script from an MSYS2/MinGW-w64 shell. It produces `openroad.dll`,
which UE loads at runtime (no import library needed).

### 3. Unreal Engine 5 (5.4 or newer)

1. Run `scripts/build_lib.sh` first. The plugin loads the library from
   `Plugins/OpenRoadSim/Source/ThirdParty/OpenRoadLib/<Platform>/`.
2. Right-click `unreal/OpenRoad/OpenRoad.uproject` and choose *Generate project
   files* (or open it directly and let the editor compile the C++ modules).
3. Press Play. No `.umap` or other binary assets are required. The game mode
   spawns the world actor, which builds terrain, props, sun, sky and fog
   from the simulation. To choose the map, place an `OpenRoadWorldActor` in
   any level and set `MapName`, or switch maps from the in-game menu.

If vehicles or terrain render inside-out on your platform, enter
`ors.FlipWinding 1` in the console (see "Status" below).

## Controls

| Action | Keyboard | Gamepad |
|---|---|---|
| Throttle / brake | W / S (or arrows) | RT / LT |
| Steer | A / D | Left stick |
| Handbrake | Space | B |
| Clutch (manual) | Left Shift | X |
| Shift up / down | E / Q | RB / LB |
| Camera: chase, cockpit, hood, free | C (mouse to look) | Back button, right stick |
| Free camera | WASD, Q/E, Shift = fast | |
| Recover upright here / respawn | R / Backspace | Y |
| Switch vehicle | J (vehicle selection menu) or the Tab menu | |
| Refuel (hold, stopped at a petrol station pump) | Y | |
| Get out and walk / get into a vehicle (at its door) | Enter (stop first); on foot: WASD, Shift to run, mouse to look | |
| Hitch / unhitch the trailer (trucks) | K | |
| Headlights on / off; high beams | L; Shift+L | |
| Emergency lights (fire engine, police Aoba) | N | |
| Lighting channel (headlights, high beams, rear, interior, dashboard, extra) | U | |
| Intensity of the selected channel (0 = off, 9 = maximum; on the headlight channels 0 also switches them off) | 0–9 (top row or keypad) | |
| Dump truck tipper: raise (green) / lower (red) | Get out, walk to the control panel on the left of the chassis and click the button | |
| Turn signals left / right (press again to cancel) | Z / X | |
| Hazard lights on / off | ' (Э) | |
| Nitro on / off | ` (Ё) | |
| Fly the plane (see *Aircraft*) | F2 | |
| Horn (hold) | H | |
| Ignition on / off | I | |
| Park a crash target 15 m ahead | G | |
| Auto/manual gearbox, diff lock | T, ; | |
| Pause physics | P | |
| Interaction mode: grab / pull / carry (browser) | O, left mouse, wheel, Q/E, Shift = whole vehicle, [ ] strength | |
| Menu (vehicles, maps, teleport, cameras, settings) | Tab / M / Esc | Start |
| Toggle help | F1 | |

**Cabin structure and physical interior.** The cabin has a real
skeleton under its trim:
* **Floor tunnel:** a spine of nodes braced to both sills.
* **Cross-car beam:** a steel tube behind the dashboard, running from
  A-pillar to A-pillar and propped on the tunnel.
* **Roll cage:** when fitted, it is real tubing between the floor and the
  roof, and stiffens the roof.

The interior is soft body too. The dashboard, the steering column, every
seat and the centre console are their own node/beam assemblies, bolted to
the skeleton with breakable mounts. Their frames yield and stay bent, and
the bolts tear when overloaded. What happens depends on the direction and
force of the impact:
* **Rear impact:** the seat backs bend at the recliners.
* **Severe frontal impact:** the crushed front pushes the steering
  intermediate shaft, so the column telescopes back towards the driver.
* **Side impact:** the door caves in onto the cabin cross structure (which
  gives way plastically) and then onto the seat beside it.

Torn-loose seats stay caged inside the cabin. The decor and the crash test
dummies ride on these nodes, so you see the damage on the model.
Indicators that used to be estimated from damage percentages are now
measured from the structure:
* **Steering rack:** the front cross member squeezed or shifted.
* **Jammed doors:** the opening skewed or squeezed, the door bent, or its
  latch out of line.
* **Lost steering:** the column torn loose or its shaft broken.

The damage diagram shows the interior inside the cabin outline.

**Engine.** The engine is a stiff block in the soft body: eight corner
nodes around its two mass nodes, with beams yielding at about 20× the
force of body panels, and collision faces, so other vehicles hit a hard
block. When the nose crumples far enough it meets the block, and the block
is driven back into the firewall and the cabin structure. The mounts
yield and tear. Engine damage comes from the block's own deformation (it
can crack), torn or yielded mounts, how far the engine has been shoved
out of place, and blows to the block. A damaged engine loses power,
misfires and knocks. A cracked block leaks its oil in about half a minute
(red OIL lamp); run dry, the engine wears and seizes. A stalled (not
seized) engine restarts when you press the throttle. Smoke comes only
from real faults: white steam from a holed radiator or an overheating
engine, blue-grey smoke from burning oil, black smoke from heavy
misfiring under load. The engine sound follows its state each frame:
silent when stopped, clean when healthy, knocking, rattling and
misfiring in proportion to the damage, and clean again after a repair.

**Wheel-arch liners.** Every wheel arch has a plastic liner over the
tyre: its own small node/beam shell, clipped to the arch structure. It
rides on the body, so a crushed fender or bent rail pushes it into the
wheel. The plastic dents and stays dented, cracks when stretched, and
pieces or the whole liner fall out as loose parts once their clips fail.
The tyre is a solid for the liner: a liner that ends up inside the tyre
is pushed out and dragged by the tread, and the wheel feels the
reaction (load into the suspension, a braking torque). A liner left
hanging is torn up and ripped out by the spinning wheel. A collapsed
suspension corner lets the wheel ride up past its bump stop into the
liner. In normal driving (full lock, bumps, full suspension travel) the
tyres never touch their liners. The damage diagram shows each liner as a
bar above its wheel, and liners can be removed in the Disassembly tab.

**Headlights.** Each vehicle has its own light switch: L turns the
headlights on and off, Shift+L the high beams, and the number keys still
set the intensity of the selected channel. The switch stays with the
vehicle: a car you park with its lights on keeps them on, and AI traffic
drives with dipped lights after dark. Getting into a vehicle at night
turns its lights on. Lamps that are torn off or removed light nothing,
and without a battery the lights are dead. Every lamp unit is built in its
own frame, so swept-back and slanted headlamps face forward with the car.

**Stability control.** ESC (on by default, in the menu's driving settings
with ABS and traction control) compares the yaw rate with what the
steering asks for. It brakes the outer front wheel against a spin or the
inner rear against a plough, and eases the throttle. It stays out of the
way below 30 km/h and while the handbrake is pulled.

**Dump truck.** The Ironside 9000 Tipper (`truck_dump`) has a hydraulic
tipping body: its own node/beam box hinged to the frame at the rear,
pushed up by a ram from the frame behind the cab, resting on pads on the
rails when lowered. It arrives loaded with about 3.6 t of rock (separate
loose bodies that shift, slide and tumble). The controls are two real
buttons on a yellow panel on the left of the chassis, ahead of the rear
wheels. Get out (Enter), walk up to the panel and click the **green**
button to raise the body to about 54° in 12 s, or the **red** one to lower
it. The pump runs off the engine, so the engine must be running. The
buttons push in and light up while their movement runs, and they can't be
pressed from the cab. The tailgate unlatches as the body rises and the
load slides out. Recovering the truck (R) reloads it.

**Fuel.** Every vehicle has a petrol or diesel tank sized to it: about
30 L for the Sparrow, 60 L for a family car and over 200 L for trucks.
The engine burns fuel according to the power it makes. Idling costs about
1 L/h, the Meridian sedan cruises at roughly 9 L/100 km, and flat out it
burns 40+ L/h. The dashboard shows a fuel gauge, the current consumption
and a flashing low-fuel warning. Cars with a spare gauge on the cluster
show the fuel needle in the cockpit too.

When fuel is low, the HUD points to the nearest petrol station and gives
its distance. Near empty the engine sputters, and an empty tank stops it.

Every map except the Forest of the Forgotten has petrol stations beside
its roads. Stop at a pump and hold **Y** to fill up at 1.5 L/s.

Recovering the car (R) does not refill the tank; the menu (Tab → Fuel)
has an emergency delivery of 15 L. Fuel use can be set to off, realistic,
game (6×, the default) or fast (15×). Consumption follows the power the
engine makes: about 1 L/h idling, 9 L/100 km for the sedan at 50 km/h
(realistic) and 25–40 L/h flat out. At the realistic rate a tank lasts
600 km, so a session hardly moves the gauge; the game rate makes a tank
last one to two hours of driving. Traffic cars never run dry.

**Customization.** In the J menu, every vehicle opens a full-screen
customizer before you drive it. It has a large 3D preview you can drag to
rotate and scroll to zoom, the specifications, and the parts in four tabs:
* Mechanical: engine tunes and swaps, gearbox, chassis, suspension,
  drivetrain, wheels and tyres, exhaust
* Body: bumpers, hood, doors, headlights, taillights, spoiler, mirrors,
  body kit, rear body
* Interior: seats, dashboard, roll cage
* Equipment: roof accessories and cargo

Each vehicle only offers the parts that suit it. Every part changes the
real vehicle and its physics: power, weight, gearing, ride height, grip,
downforce, part strength. Bolt-on parts are detachable in crashes. Parts
that need another part first are greyed out (✕) with the reason.

Save as many configurations per vehicle as you like, and create, update,
rename, duplicate, delete and load them. They are kept in the browser and
survive restarts.

**Disassembly.** The customizer's **Disassembly** tab lists every
removable component of the vehicle, by category, each with Remove /
Install:
* body panels: hood, trunk lid or tailgate, every door, both bumpers, wing
  and side panels, the roof
* lights: each headlight and taillight
* glass and mirrors
* grille, number plates, exhaust, and every bolt-on extra (wings, bars,
  racks, ladders)
* each wheel
* springs, dampers and anti-roll bars, per axle
* radiator, battery, air intake, the engine itself
* seats, dashboard, steering wheel, headliner, interior trim

It also shows the vehicle's mass, power, and installed and removed counts.
"Strip to the chassis" removes everything except the running gear.

A removed component really leaves the soft body: its nodes, mass and
collisions go, it vanishes from the model, and what was under it is
exposed. Parts held on only by it go too, so nothing floats. The systems
it belonged to stop working:
* a missing wheel leaves that corner on its mount, and a missing driven
  wheel spins the open differential
* without springs the axle sits on its bump stops; without dampers it
  bounces
* without the radiator the engine overheats
* without the battery or the engine nothing runs
* without the air intake the engine runs rough
* without the steering wheel nothing steers
* removed lights lose their lighting channel
* without seats there is nowhere for a dummy to sit

Removals are saved with the configuration, and removed parts never count
as damage. For extreme builds the engine slot also has "Stage 3 race
build" (×2 torque) and "Unlimited" (×4).

**Paint.** The customizer's **Paint** tab changes the body colour and the
colour of each panel (hood, roof, doors, fenders, quarters, bumpers,
trunk), and lets you draw on the car: click or drag on the 3D preview
with the brush, eraser, stripe, rectangle, circle, text, number, symbol
or pattern tools. Layers can be selected and moved by dragging, resized,
rotated, recoloured, re-ordered, duplicated or deleted, with undo, and
*Mirror* repeats a drawing on the other side. Drawings are projected onto
the car's skin at rest, so they stay on their panel when it dents or
falls off. Paint is saved with each configuration and goes on the car
when you drive it. Named **paint designs** are saved separately and can
be applied to any vehicle.

**Kestrel Aoba** is a fictional early-1990s Japanese four-door family
sedan: a rounded aero body, flush headlamps, a full-width tail-lamp band,
a 2.2 L front-drive four and a grey cloth dashboard. It has fourteen
configurations: Stock, Comfort, Luxury, Sport, Street, Drift, Track,
Rally, Drag, Off-road, Sleeper, Taxi, Police and Custom. They differ in
engine (1.8 L to big-turbo V6), gearbox, FWD/RWD/AWD drivetrain, springs
and ride height, wheels and tyres, weight, and equipment such as a taxi
sign or a police light bar (N) with a push bar. In tests, 0–100 km/h ranges
from 12.3 s (Taxi) to 4.3 s (Track).

**Kestrel Tora** is a 1990s Japanese compact family in four bodies on one
platform:
* **Hatchback:** 3 doors.
* **Wagon:** 5 doors, long roof.
* **Pickup:** 2 doors, a separate open bed with a detachable tailgate, a
  leaf-sprung rear axle and RWD. Its cargo options include a 350 kg
  strapped payload that loads the rear suspension and can break loose in
  a crash.
* **Off-road:** a lifted short-wheelbase 4x4 with solid axles and
  all-terrain tyres.

**On foot.** On any map, stop and press **Enter** to get out. Walk with
WASD (Shift to run) and look around with the mouse. Walk up to any
vehicle's door and press Enter to drive it: the one you left, a parked car,
or a traffic car, which its driver then gives up to you. Choosing a vehicle
in a menu while on foot puts it in front of you and you get in.

**Traffic.** Turn it on in the menu (Tab → TRAFFIC). It is off by default.

Settings, saved in the browser:
* on/off
* density (low, medium, high, very high)
* maximum vehicles (1–24, default 10)
* vehicle variety: cars only; cars, vans and pickups; or everything,
  including trucks, buses and sports cars
* speed (slow, normal, fast)
* respawning

Traffic cars are normal soft-body vehicles: they deform, shed parts and
take engine and wheel damage. Their drivers only work the controls.
Drivers:
* follow the road network: lanes, speed limits, curves and gradients,
  adjusted to the surface's grip
* keep a safe gap to anything ahead, the player included
* stop at red lights and give way at junctions
* turn at intersections and overtake on multi-lane roads
* back out when stuck and stop after a crash
* keep driving if a crashed car still works; a wreck stays where it is

To save CPU, cars only exist near the player. The nearest few are fully
simulated; undamaged cars far away glide along their lanes and switch back
to full physics as they approach. Cars leaving the area, out-of-sight
wrecks and hopelessly stuck cars are replaced.

New vehicles appear mostly in traffic but can all be driven:
* Pico 1.3 Hatchback
* Meridian 2.8 Estate
* Metrolink City Bus

**New maps,** grouped by category in the menu:
* **Metro City** (city driving): downtown, midtown, suburbs, an
  industrial district and an expressway.
* **Highway:** a 9 km three-lane motorway loop with slip roads, a town and
  a service area.
* **Drag strip:** quarter- and half-mile lanes, Christmas tree, timing
  boards and a return road.
* **Drift park:** skid pad with clipping points, a 2 km drift loop with
  tyre walls, and a figure-eight.
* **Rally stages:** gravel, tarmac, forest-dirt and mud stages, with a
  service park.
* **Circuit:** a 4 km track with pit lane, garages, starting grid, kerbs
  and grandstands.
* **Badlands** (off-road): trails, a canyon, mud flats, dunes and a river
  ford.

Every map now has painted lane lines. City avenue crossings have working
traffic lights, zebra crossings and stop lines.

**Kestrel KX.** Kestrel is a fictional Japanese maker. Its KX sports
coupe comes in two generations, the last two cards in the J menu:

* **KX Classic** (1989–1996): wedge coupe with pop-up headlights.
* **KX Modern** (2002–2009): fixed projector or LED headlights.

Clicking either opens a full-screen showroom. Drag the 3D preview to rotate
it, scroll to zoom, and press Esc to go back. The showroom has nine
configurations: Stock, Street, Sport, Drift, Track, Rally, Drag, Off-road
and Custom.

Change any part and it becomes a custom build. Each generation has these
part slots:
* engine
* chassis (standard, widebody, lightweight, reinforced)
* rear body
* front bumper
* headlights
* spoiler
* hood
* suspension
* gearbox
* drivetrain (open, limited-slip or welded rear diff, or AWD)
* wheels and tyres
* interior (buckets, half or full cage)
* extra lights

Each option changes the real vehicle: torque curve and mass, the
soft-body shape, springs, dampers, anti-roll bars, ride height, steering
lock, gear ratios, differentials, tyre size and grip, downforce and drag,
and the bolt-on parts. Parts that don't fit together are greyed out with
the reason, and the server refuses incompatible builds. Every
configuration is a normal soft-body vehicle: it deforms, sheds parts, and
takes engine and wheel damage.

**Lighting.** There are six channels, each with an intensity from 0 (off)
to 9:
* headlights
* high beams
* rear lights (brake lights are always brighter)
* interior light
* dashboard
* extra lights (fog lamps, light pods, light bars)

The number keys **0–9** (top row or keypad) set the selected channel's
intensity: 0 switches it off, 9 is maximum. The headlights are selected
at first; **U** moves to the next channel the vehicle has, wrapping round.
Number keys don't switch vehicles: use the J or Tab menu.

The KX Classic's pop-up pods swing up when the headlights or high beams
are on. They light the road only once fully raised, and they come off with
the lamp units in a crash.

**Trucks and the trailer.** Three of the vehicles are trucks:
* **Brennan C75 Box Truck** (cab-over): the cab sits over the engine and the
  front axle, with a flat front and a 5 m cargo box.
* **Ironside 9000 Flatbed** (conventional): the engine sits under a long
  hood, with a dropside bed behind the cab.
* **Sentinel Fire Engine**: a cab-over crew cab for six, equipment lockers,
  a pump panel, a roof ladder, a hose reel and emergency lights (**N**).

All three are built by the same soft-body generator as the cars. They are
heavy (7.5–12.5 t), and their steering limits cornering force so they don't
tip over. Each has a tow hitch behind its frame.

The **Tandem Dropside Trailer** is spawned separately: from the J menu (the
last card) or from the Tab menu. It parks behind you, standing on its jockey
wheel with its parking brake on. It has its own body, two axles with
suspension, collisions and damage.

Reverse a truck until the hitch is within a metre of the trailer's
coupling eye and press **K**: the eye is drawn onto the hitch and held by a
ball joint. The trailer then pulls, pushes, turns and articulates with the
truck, brakes when the truck brakes, and its lamps flash with the truck's
turn signals. Press **K** again to unhitch it.

Cars cannot hitch the trailer. A hard enough crash tears the trailer off the
hitch. Recovering the truck (R) leaves the trailer where it stands.

**Vehicle selection (J)** shows every vehicle with a rendered preview and
its engine, power, drivetrain and weight. Choose with the arrow keys (or
A/D, W/S, or the mouse) and press Enter or click to drive it here; J or Esc
closes the menu. **Turn signals** flash amber at the corners of the head-
and taillights, with a ticking relay and green arrows on the HUD and on the
cockpit's instrument cluster. Each vehicle has its own **horn**. With the
**ignition** off the engine stops and cannot run at any throttle; switching
it back on cranks the starter. Recovering (R) keeps the key where it is.
**Engines:** every vehicle has its own engine under the hood: a straight-six
(Meridian, Ridgeback), a V8 with a chrome air cleaner (Hauler), a twin-turbo
V6 with intercooler (Vanta GT), a transverse turbodiesel (Courier Van) and,
on the cab-over Sparrow, a small twin under the bed. Each sits with its
radiator, fan, battery, coolant tank, brake booster and air box. Tear the
hood off (interaction mode, or a crash) to see it. The engine rides on the
engine's physics nodes, so a hard frontal crash shoves it back, and the fan
turns with the engine and stops when the ignition is off.

H used to toggle the help panel (now F1 only) and X used to repair ghost
cars in Forest mode (now B); both can be rebound in the menu.

With the automatic gearbox, hold the brake at a standstill to engage
reverse (the brake pedal then works as the throttle). The menu also has a
time-scale slider for slow-motion crashes.

## Repository layout

```
sim/                    Go module openroad/sim
  mathx/                vectors, quaternions, rotation extraction
  softbody/             node/beam solver, plasticity, fracture, contact
  tire/                 tire force model
  powertrain/           engine, clutch, gearbox, differentials
  env/                  terrain, surfaces, props, map generators
  vehicle/              body generator, wheels/suspension, vehicle defs, damage
  world/                world stepping, islands, vehicle-vehicle contact, cargo
  campaign/             campaign missions, checkpoints, unlocks
  challenges/           time trials and the mountain race
  jobs/                 the Missions board and the Arden missions
  aircraft/             soft-body aircraft, flight model, gear, air traffic
  tasks/                per-map task board
  career/               driving record and achievement conditions
  capi/                 C ABI (openroad.h) + cgo exports + C smoke test
  cmd/orsim/            headless scenarios, benchmark, PNG snapshots
unreal/OpenRoad/        UE5 project
  Plugins/OpenRoadSim/  bridge plugin: library loader, world actor, vehicle
                        pawn, controller, Slate HUD/menu, synth audio
scripts/                build_lib.sh, test_capi.sh
```

## Status

**Verified on this machine** (macOS, Apple M4, Go 1.27):

* `go test -race ./...` passes. That covers the math; soft-body free fall,
  resting, plastic crush, fracture and contact; tire curves and slope
  holding; driveline locking, open/locked/LSD diffs, brakes and auto
  shifting; terrain, ramps, collisions and road grades; all five vehicles
  settling at ride height; acceleration, ABS vs locked braking, surface
  braking, body roll, drivetrain layouts, frontal crash deformation, severe
  crash engine and radiator damage, toe damage pulling the car, washboard
  and jump stability, reset; and the world tests (spawn/step caps,
  vehicle-to-vehicle crash with momentum conservation, parallel islands
  identical to solo runs, time scale and pause).
* The C ABI works from pure C (`scripts/test_capi.sh`), and the plugin's
  dynamic-binding table resolves all 31 exports against the real library.
* Performance: one vehicle runs at about 21× real time, and 16 vehicles at
  about 3.6× real time (2000 Hz physics, 10 cores).

**Not verified:** the Unreal C++ (plugin, pawn, HUD, audio, world
actor). Unreal Engine is not installed on the development machine, so that
code has never been compiled or run. It targets the UE 5.4 API and was
written carefully, but expect to fix some compile errors on first build.
The triangle winding convention after the left-handed mirror is a
reasoned default; `ors.FlipWinding` flips it if needed.

**Known limitations / next steps**

* No body self-collision. A node can only collide with the world and with
  other vehicles.
* Wheels are rigid discs on deformable mounts. The tire itself is not a
  node/beam structure.
* Doors bend but don't open or detach. Bumpers can tear off.
* Vehicle visuals are flat-shaded panels built from the physics skin. A
  production version would skin a detailed mesh to the nodes ("flexbody").
* Props are static. There are no movable cones or barrels yet.

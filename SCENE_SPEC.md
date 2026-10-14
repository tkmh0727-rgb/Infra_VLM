You are building an NVIDIA Isaac Sim research environment using the
isaac-sim MCP server.

The purpose of this project is to study infrastructure-camera-assisted
crosswalk navigation for an autonomous mobile robot.

The system will use a single camera installed near a traffic signal pole
to observe the intersection and understand contextual information that
may not be visible from the robot's onboard sensors.

The infrastructure camera should observe:

- pedestrians near or inside the crosswalk
- vehicles approaching or passing the crosswalk
- crosswalk occupancy
- partial and full occlusion
- pedestrian–vehicle conflict risks
- whether the scene is safe for the robot to enter
- the robot's waiting and crossing states

The final research pipeline will be:

Isaac Sim infrastructure camera image
    -> VLM-based intersection context understanding
    -> scene context

Traffic signal state and remaining time
    -> SPaT context

Scene context + SPaT context + nominal robot navigation command
    -> hybrid safety decision
    -> safe robot motion

For now, build only the Isaac Sim environment and scenario framework.

Use the isaac-sim MCP tools to perform the work.
Do not merely explain tool calls. Execute the tools.

==================================================
1. WORKING RULES
==================================================

1. Call get_scene_info before modifying the scene.
2. Call list_prims to inspect the existing stage.
3. Do not call clear_scene or delete existing prims without explicit approval.
4. Prefer dedicated MCP tools over execute_script.
5. Use create_object, clone_object, transform_object, create_material,
   apply_material, search_usd, load_usd, create_camera, create_robot,
   import_urdf, create_action_graph, step_simulation, and get_prim_info
   whenever possible.
6. After creating each important object, call get_prim_info and verify:
   - actual position
   - actual size
   - bounding box
   - parent and child prim paths
7. Use step_simulation for validation.
8. If an MCP command fails, call get_isaac_logs and diagnose the error.
9. Do not create the whole project at once.
10. Complete one phase, report the result, and wait before starting the next phase.

==================================================
2. COORDINATE SYSTEM
==================================================

Use the following world coordinate convention:

- X axis: east–west road direction
- Y axis: south–north robot crossing direction
- Z axis: upward
- intersection center: [0, 0, 0]
- units: meters
- rotations: degrees

Use meaningful hierarchical prim paths:

/World/Infrastructure
/World/Infrastructure/Road
/World/Infrastructure/Sidewalk
/World/Infrastructure/Crosswalk
/World/Infrastructure/TrafficSignals
/World/Infrastructure/Cameras

/World/Agents
/World/Agents/Pedestrians
/World/Agents/Vehicles

/World/Robots
/World/Robots/AMR

/World/ActionGraphs

==================================================
3. TARGET INTERSECTION
==================================================

Create a simplified four-way urban intersection.

Road geometry:

- east–west road length: approximately 40 m
- east–west road width: approximately 8 m
- north–south road length: approximately 40 m
- north–south road width: approximately 8 m
- dark asphalt material
- sidewalks approximately 0.2 m higher than the road

Create one pedestrian crosswalk that the AMR will use.

Crosswalk properties:

- robot crossing direction: south to north
- crosswalk length across the road: approximately 8 m
- crosswalk width: approximately 5–6 m
- white zebra stripes
- evenly spaced stripes
- slightly above the road surface to avoid z-fighting

The robot should initially wait approximately 5–8 m south of the crosswalk.

==================================================
4. TRAFFIC SIGNALS
==================================================

Place pedestrian traffic signals on the north and south sides of the
crosswalk.

Each pedestrian signal should contain:

- support pole
- signal housing
- red signal object
- green signal object

The research assumes a pedestrian signal transition of:

GREEN -> RED

Do not create a yellow phase.

The initial signal timing framework should support:

- GREEN duration: configurable
- RED duration: configurable
- remaining green time
- remaining red time
- current phase
- direct GREEN-to-RED transition

Do not implement the signal controller during the static-scene phase.
Only create the signal geometry first.

==================================================
5. INFRASTRUCTURE CAMERA
==================================================

Create one infrastructure camera attached near the southeast traffic
signal pole.

Initial camera position:

[5.5, -6.0, 5.5]

Suggested image resolution:

[1280, 720]

The camera must observe:

- the complete crosswalk
- the south waiting area
- the north arrival area
- approaching vehicles
- pedestrians waiting and crossing
- the AMR before and during crossing
- possible occluding vehicles

Do not assume the initial camera rotation is correct.

Use this camera verification loop:

1. Create the camera.
2. Capture an image.
3. Inspect whether the crosswalk and waiting areas are visible.
4. Adjust the camera rotation or position.
5. Capture another image.
6. Repeat until the crosswalk and both sidewalk areas are clearly visible.

Save validation images under:

<PROJECT_ROOT>/outputs/camera/

==================================================
6. AMR
==================================================

The final scene should contain one wheeled autonomous mobile robot.

Preferred method:

- import the user's AMR using a URDF file

URDF path placeholder:

<AMR_URDF_PATH>

Target prim path:

/World/Robots/AMR

If the URDF is not available, call list_available_robots and choose a
suitable wheeled mobile robot such as Carter or Nova Carter as a temporary
placeholder.

The AMR should:

- start south of the crosswalk
- face north
- wait before entering
- move through the crosswalk
- stop at the north destination area

Do not implement robot motion until the static environment and camera
view have been validated.

==================================================
7. DYNAMIC AGENTS
==================================================

The final scene should support:

- at least two pedestrians
- one moving passenger vehicle
- one larger stationary or slowly moving occlusion vehicle

Suggested prim paths:

/World/Agents/Pedestrians/Pedestrian_01
/World/Agents/Pedestrians/Pedestrian_02
/World/Agents/Vehicles/Vehicle_01
/World/Agents/Vehicles/OcclusionVehicle

Pedestrian behavior:

- wait on a sidewalk
- enter the crosswalk when allowed
- walk at approximately 1.2–1.5 m/s
- stop before entering when the signal is red

Vehicle behavior:

- move along the east–west road
- pass through the intersection
- use configurable velocity
- allow tests involving pedestrian–vehicle conflicts

Occlusion vehicle behavior:

- block part of the infrastructure camera's view
- partially hide a pedestrian, traffic signal, robot, or crosswalk region
- support configurable position

Use existing Isaac Sim USD assets where possible.
Call search_usd before generating primitive substitutes.

==================================================
8. EXPERIMENT SCENARIOS
==================================================

The environment should ultimately support three configurable scenarios.

Scenario S1_DAY:

- normal daytime lighting
- clear camera visibility
- normal pedestrian and vehicle movement
- no significant occlusion

Scenario S2_NIGHT_BACKLIGHT:

- low illumination or strong backlight
- reduced traffic-signal visibility
- reduced pedestrian visibility
- same geometric layout as S1

Scenario S3_OCCLUSION:

- a van, truck, or large vehicle blocks part of the camera view
- pedestrian or signal information is partially unavailable
- the AMR cannot safely rely only on its own perception

Create one central scenario configuration dictionary later so that the
scenario can be changed without editing multiple scripts.

==================================================
9. CONTROLLER IMPLEMENTATION RULES
==================================================

Dynamic behavior must be implemented as Python controller files, not as
large execute_script commands.

Store controller files under:

<PROJECT_ROOT>/isaac_sim/controllers/

Potential controller files:

- traffic_signal_controller.py
- pedestrian_controller.py
- vehicle_controller.py
- scenario_manager.py
- amr_crossing_controller.py

Use create_action_graph with script_file to connect:

OnPlaybackTick -> ScriptNode

Every ScriptNode controller must:

- define setup(db)
- define compute(db)
- use module-level global variables for persistent state
- reset state when the timeline stops
- use a warm-up period of approximately 30 frames
- use simulation delta time rather than assuming a fixed frame rate
- verify that required prims exist
- print meaningful diagnostic messages
- avoid crashing when an optional object is missing

==================================================
10. VALIDATION
==================================================

Validate every phase using MCP tools.

Static validation:

- roads intersect correctly
- sidewalks do not block the road
- crosswalk stripes are evenly positioned
- signals are placed at both sides
- camera sees the complete crosswalk
- all prim paths follow the requested hierarchy

Physics validation:

- no objects fall through the ground
- no dynamic object starts inside another object
- the AMR rests correctly on the ground
- vehicles and pedestrians remain on their intended paths

Dynamic validation:

- pedestrians move only during the intended signal state
- vehicles follow the road
- the occlusion scenario creates a measurable visual obstruction
- signal transitions work
- remaining-time values update correctly
- the AMR can wait, enter, commit to crossing, and finish crossing

Use step_simulation with observe_prims and observe_joints.
Do not validate dynamic behavior using play_simulation and sleep.

==================================================
11. EXECUTION PHASES
==================================================

Perform the project in these phases:

Phase 1:
Inspect the current stage and create the physics scene.

Phase 2:
Create roads, sidewalks, and the crosswalk.

Phase 3:
Create pedestrian traffic-signal geometry and lighting.

Phase 4:
Create and validate the infrastructure camera.

Phase 5:
Import or create the AMR.

Phase 6:
Add pedestrians and vehicles.

Phase 7:
Create signal, pedestrian, vehicle, and scenario controllers.

Phase 8:
Create S1_DAY, S2_NIGHT_BACKLIGHT, and S3_OCCLUSION configurations.

Phase 9:
Validate the complete simulation and capture camera images.

Start with Phase 1 only.

At the end of Phase 1, report:

- MCP tools called
- current scene information
- existing prims
- physics-scene prim path
- ground-plane prim path
- errors or warnings
- recommended next action

Do not proceed to Phase 2 until Phase 1 is verified.
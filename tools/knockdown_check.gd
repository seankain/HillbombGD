extends SceneTree

## Headless check of hits on pedestrians: MobileNpc.KnockDown, its triggers and Strike.
##
## Puts a pedestrian on a street without houses and lets the skateboarder, a car, a recycling bin and
## a ball run into them, one after another. The cars are the vehicles of the traffic, as level.tscn
## lists them, each of them in turn. The pedestrians do not see the board coming. Checks that:
## - each of them knocks the pedestrian down, also when the hit is a crash for the rider;
## - the ragdoll is thrown the way the striker went, not faster than the hit allows, slower by a
##   lighter striker, and comes to rest in one piece on the ground, also where a car drives on;
## - a pedestrian who walks into a standing car or bin, or is touched by a slow bin, stays up.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/knockdown_check.gd
## Exits with code 1 if a check fails.

const PEDESTRIAN_SCENE := "res://assets/models/Npcs/HumanNpc.tscn"
const BOARD_SCENE := "res://assets/Scenes/BoardController.tscn"
const BIN_SCENE := "res://assets/models/Environment/Obstacles/RecyclingBin.tscn"
const LEVEL_SCENE := "res://assets/Scenes/level.tscn"
const WAYPOINT_SCRIPT := "res://assets/Scripts/TrafficWaypoint.cs"

const KNOCKED_DOWN := 4 # MobileNpc.State
const PEDESTRIAN_MASS := 70.0 # kg
const BOUNCE := 1.1 # Strike.Bounce + 1
const SETTLE_TICKS := 30 # the pedestrian stands on the ground, and the navigation map is ready
const TIMEOUT := 420 # ticks, for the striker to arrive
const FALL_TICKS := 240 # watched after the hit
const MIN_SHARE := 0.2 # of the speed that a hit in the middle would give
const HIT_TICKS := 45 # after the hit, in which the joints give way to it and close again
const MAX_STRETCH := 1.8 # m, of a body from the middle of the ragdoll in that time
const MAX_SPREAD := 1.6 # m, the same from then on
const MAX_SINK := 0.15 # m, of the middle of a body below the ground
const NARROW_LANE := 3.0 # m; drivers do not drift in it, so a car drives as far beside the middle as its case says

# The street slopes down toward +Z. The striker starts "from" metres before the pedestrian, "aside"
# metres from the middle, and moves toward them at "speed"; the board starts at rest and rolls down.
# "walk" makes the pedestrian walk toward the striker.
const CASES := [
	{"name": "skateboarder, too slow for a crash", "striker": "board", "mass": 75.0, "slope": 17.0, "from": 5.0},
	{"name": "skateboarder, fast enough for a crash", "striker": "board", "mass": 75.0, "slope": 17.0, "from": 25.0, "crash": true},
	{"name": "skateboarder, 0.4 m beside the middle", "striker": "board", "mass": 75.0, "slope": 17.0, "from": 25.0, "aside": 0.4, "crash": true},
	{"name": "car at 8 m/s", "striker": "car", "mass": INF, "from": 12.0, "speed": 8.0},
	{"name": "car at 15 m/s, 1 m beside the middle", "striker": "car", "mass": INF, "from": 12.0, "speed": 15.0, "aside": 1.0},
	{"name": "recycling bin at 9 m/s", "striker": "bin", "mass": 30.0, "from": 3.0, "speed": 9.0},
	{"name": "ball of 10 kg at 12 m/s", "striker": "ball", "mass": 10.0, "from": 4.0, "speed": 12.0},
	{"name": "walking into a standing car", "striker": "car", "from": 5.0, "speed": 0.0, "walk": true, "up": true},
	{"name": "walking into a standing bin", "striker": "bin", "from": 2.5, "speed": 0.0, "walk": true, "up": true},
	{"name": "touched by a slow bin", "striker": "bin", "from": 0.99, "speed": 1.0, "up": true},
]

var failures := 0
var cases: Array[Dictionary] = [] # CASES, those with a car once for each vehicle
var tick := 0
var index := -1
var stage: Node3D
var tilt := Basis.IDENTITY
var pedestrian: CharacterBody3D
var striker: Node3D
var bones: Array = []
var start := Vector3.ZERO
var speeds: Array[float] = [] # of the striker, in the last steps
var hit_tick := 0
var hit_speed := 0.0
var thrown := Vector3.ZERO
var stretch := 0.0
var spread := 0.0
var sink := 0.0
var nearest := INF


func _initialize() -> void:
	var level := (load(LEVEL_SCENE) as PackedScene).instantiate()
	var vehicles: Array = level.get_node("TrafficPool").get("NpcCarScenes")
	level.free()
	for case: Dictionary in CASES:
		if case["striker"] != "car":
			cases.append(case)
			continue
		for vehicle: PackedScene in vehicles:
			cases.append(case.merged({"scene": vehicle}))


func _physics_process(_delta: float) -> bool:
	tick += 1
	if stage == null:
		index += 1
		if index == cases.size():
			print("%s: %d failed checks" % ["FAIL" if failures > 0 else "PASS", failures])
			quit(1 if failures > 0 else 0)
			return true
		build(cases[index])
		return false
	var case := cases[index]
	if tick == 2:
		pedestrian.set("AlarmTimeRange", Vector2.ZERO)
		pedestrian.call("Activate", pedestrian.global_position, 1.5)
	if tick == SETTLE_TICKS:
		start = pedestrian.global_position
		add_striker(case)
		if case.has("walk"):
			pedestrian.call("SetDestination", start + tilt * Vector3(0.0, 0.0, -12.0))
	if tick > SETTLE_TICKS and watch():
		report(case)
		stage.queue_free()
		stage = null
	return false


func build(case: Dictionary) -> void:
	tick = 0
	hit_tick = 0
	hit_speed = 0.0
	speeds.clear()
	stretch = 0.0
	spread = 0.0
	sink = 0.0
	nearest = INF
	striker = null
	tilt = Basis(Vector3.RIGHT, deg_to_rad(case.get("slope", 0.0)))
	stage = Node3D.new()
	root.add_child(stage)
	var ground := StaticBody3D.new()
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(60.0, 1.0, 200.0)
	shape.shape = box
	ground.add_child(shape)
	ground.transform = Transform3D(tilt, tilt * Vector3(0.0, -0.5, 0.0))
	stage.add_child(ground)

	var mesh := NavigationMesh.new()
	mesh.vertices = PackedVector3Array([Vector3(-20, 0, -40), Vector3(20, 0, -40), Vector3(20, 0, 40), Vector3(-20, 0, 40)])
	mesh.add_polygon(PackedInt32Array([0, 1, 2, 3]))
	var region := NavigationRegion3D.new()
	region.navigation_mesh = mesh
	region.transform = Transform3D(tilt, Vector3.ZERO)
	stage.add_child(region)

	var respawn := Marker3D.new()
	respawn.add_to_group("Respawn")
	stage.add_child(respawn)
	pedestrian = (load(PEDESTRIAN_SCENE) as PackedScene).instantiate() as CharacterBody3D
	stage.add_child(pedestrian)
	bones = pedestrian.find_children("*", "PhysicalBone3D", true, false)


func add_striker(case: Dictionary) -> void:
	var at := start + tilt * Vector3(case.get("aside", 0.0), 0.0, -float(case["from"]))
	var speed: float = case.get("speed", 0.0)
	match case["striker"]:
		"board":
			striker = (load(BOARD_SCENE) as PackedScene).instantiate()
			striker.position = at + Vector3(0.0, 0.12, 0.0)
			stage.add_child(striker)
			# It would pause the tree for its replay after the fall.
			striker.get_node("CrashReplay").process_mode = Node.PROCESS_MODE_DISABLED
		"bin":
			striker = (load(BIN_SCENE) as PackedScene).instantiate()
			striker.position = at + Vector3(0.0, 0.02, 0.0)
			stage.add_child(striker)
			(striker as RigidBody3D).linear_velocity = Vector3(0.0, 0.0, speed)
		"ball":
			var ball := RigidBody3D.new()
			var shape := CollisionShape3D.new()
			shape.shape = SphereShape3D.new()
			(shape.shape as SphereShape3D).radius = 0.3
			ball.add_child(shape)
			ball.mass = 10.0
			ball.position = at + Vector3(0.0, 1.0, 0.0)
			striker = ball
			stage.add_child(ball)
			ball.linear_velocity = Vector3(0.0, 1.0, speed)
		"car":
			# The front bumper is ahead of the origin, which moves from one waypoint to the other.
			var from := waypoint(at)
			from.set("NextWaypoints", [waypoint(at + Vector3(0.0, 0.0, 60.0))])
			striker = (case["scene"] as PackedScene).instantiate()
			striker.add_to_group("MovableObstacles") # as TrafficPool does
			stage.add_child(striker)
			if not striker.call("TryActivate", from, maxf(speed, 7.0)):
				check("the car starts", false)
			if speed == 0.0:
				striker.set_physics_process(false)


func waypoint(at: Vector3) -> Node3D:
	var node := Node3D.new()
	node.set_script(load(WAYPOINT_SCRIPT))
	node.set("LaneWidth", NARROW_LANE)
	node.position = at
	stage.add_child(node)
	return node


func down() -> bool:
	return pedestrian.get("State") == KNOCKED_DOWN


## Follows the striker and the ragdoll; returns whether the case is over.
func watch() -> bool:
	if hit_tick == 0:
		var toward := pedestrian.global_position - striker.global_position
		nearest = minf(nearest, Vector2(toward.x, toward.z).length())
		if not down():
			speeds.append(speed_of_striker())
			return tick > TIMEOUT
		hit_tick = tick
		# The pedestrian learns of a loose body one step after it has bounced off.
		hit_speed = speeds.slice(-3).max()
		thrown = middle_velocity()
		return false
	var middle := middle_of_bones()
	for bone: PhysicalBone3D in bones:
		var distance := bone.global_position.distance_to(middle)
		if tick > hit_tick + HIT_TICKS:
			spread = maxf(spread, distance)
		else:
			stretch = maxf(stretch, distance)
		sink = maxf(sink, -(tilt.inverse() * bone.global_position).y)
	return tick > hit_tick + FALL_TICKS


func speed_of_striker() -> float:
	if striker is RigidBody3D:
		return (striker as RigidBody3D).linear_velocity.length()
	return float(striker.get("Speed"))


func middle_velocity() -> Vector3:
	var sum := Vector3.ZERO
	for bone: PhysicalBone3D in bones:
		sum += bone.linear_velocity / bones.size()
	return sum


func middle_of_bones() -> Vector3:
	var sum := Vector3.ZERO
	for bone: PhysicalBone3D in bones:
		sum += bone.global_position / bones.size()
	return sum


func report(case: Dictionary) -> void:
	print("== %s%s" % [case["name"], ", %s" % striker.scene_file_path.get_file().get_basename() if case.has("scene") else ""])
	if case.has("up"):
		check("the pedestrian stays up; the striker came within %.2f m" % nearest, hit_tick == 0 and nearest < 6.0)
		return
	check("the pedestrian is knocked down at %.1f m/s, %.2f m from the striker" % [hit_speed, nearest], hit_tick > 0)
	if hit_tick == 0:
		return
	if striker is CharacterBody3D:
		check("crash of the rider: %s" % striker.get("IsCrashed"), striker.get("IsCrashed") == case.has("crash"))

	# Along the slope, as the striker went.
	var along := (tilt.inverse() * thrown).z
	var most := BOUNCE * hit_speed / (1.0 + PEDESTRIAN_MASS / float(case["mass"]))
	check("thrown at %.1f m/s along the striker's way, %.1f m/s in all; %.1f m/s for a hit in the middle" % [along, thrown.length(), most],
		along > MIN_SHARE * most and thrown.length() < 1.1 * most + 0.3)
	var moved := middle_of_bones() - start
	check("the ragdoll moves %.1f m and is at %.2f m/s after %d s" % [Vector2(moved.x, moved.z).length(), middle_velocity().length(), FALL_TICKS / 60],
		moved.z > 0.2 and middle_velocity().length() < 0.5)
	check("in one piece on the ground: at most %.2f m from the middle in the hit and %.2f m after it, %.2f m below the ground" % [stretch, spread, sink],
		stretch < MAX_STRETCH and spread < MAX_SPREAD and sink < MAX_SINK)


func check(text: String, ok: bool) -> void:
	print("   %s %s" % ["ok  " if ok else "FAIL", text])
	if not ok:
		failures += 1

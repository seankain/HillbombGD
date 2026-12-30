extends SceneTree

## Headless check of the obstacles: ObstacleSpawnPoint, ObstacleBudget, ObstaclePool, their placement by
## HillChunk and ChunkCycler, BoardController.PushObstacles and the crash into a static obstacle.
##
## Lets the board ride through level.tscn, without cars and pedestrians, and knocks the movable
## obstacles of passed chunks about. Checks that:
## - placed obstacles stand on their chunk's spawn points, one on each, only where the point and the
##   budget allow them, turned no more than the point allows, and do not slide down the slope; the
##   static ones do not move at all;
## - stored obstacles are hidden and out of the physics space;
## - a recycled chunk has obstacles at rest on its points, although the old ones were in motion, and
##   none was created for it;
## - Reset puts the obstacles of all chunks back on spawn points;
## - the pool is large enough for all spawn points at once, other than those beside a grindable;
## - a chunk seed gives the same obstacles again after others have been placed, and another seed
##   gives others, on a street without parked cars;
## - a chunk gets as many obstacles of each scene as its budget says, from the least to the largest
##   number;
## - they are more common at the locations with a larger weight in their budget.
##
## Then lets the board roll down a slope into each of the movable obstacles and checks that:
## - it knocks the obstacle away and rolls on, slower, on the ground, without a crash and without a
##   gain of momentum;
## - a hit on a bin at more than CRASH_SPEED ends in a crash, one on a traffic cone or a construction
##   drum does not;
## - a bin against a wall stops the board and is not pressed into the wall.
##
## Then lets it roll into a streetlight and into a tree and checks that they do not move, that a hit
## in the middle is a crash in front of them, that the board rolls past after touching their edge, and
## that it passes without a contact as close to them as the rider is slim.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/obstacle_check.gd
## Exits with code 1 if a check fails.

const LEVEL := "res://assets/Scenes/level.tscn"
const BOARD_SCENE := "res://assets/Scenes/BoardController.tscn"
const BIN_SCENE := "res://assets/models/Environment/Obstacles/RecyclingBin.tscn"
const TRASH_SCENE := "res://assets/models/Environment/Obstacles/TrashBin.tscn"
const CONE_SCENE := "res://assets/models/Environment/Obstacles/TrafficCone.tscn"
const DRUM_SCENE := "res://assets/models/Environment/Obstacles/ConstructionDrum.tscn"
const LIGHT_SCENE := "res://assets/models/Environment/Obstacles/StreetLight.tscn"
const TREE_SCENE := "res://assets/models/Environment/Obstacles/tree1.tscn"

const RUN_SEED := 7
const REST_TICKS := 120 # after the start, before the obstacles are checked for sliding
const RECYCLES := 3
const RIDE_TIMEOUT := 3000 # ticks
const DRAWN_SEEDS := 200 # chunk seeds whose obstacles are compared
const MARGIN := 0.5 # m, HillChunk.ObstacleMargin
const LOCATION_WEIGHTS: Array[String] = ["RoadEdgeWeight", "SidewalkWeight", "KerbWeight", "CornerWeight"] # by ObstacleLocation
const POSITION_TOLERANCE := 0.002 # m
const TURN_TOLERANCE := 0.1 # degrees
const REST_TOLERANCE := 0.02 # m, settling on the collision hull
const REST_SPEED := 0.05 # m/s and rad/s

const BOARD_MASS := 75.0 # kg, BoardController.Mass
const CRASH_SPEED := 21.0 # m/s, straight at the bin, for 30 kg, 75 kg and the threshold of 450 kg m/s
const RIDE_HEIGHT := 0.2 # m, at most, between the slope and the board's origin on the ground
const WALL_THICKNESS := 2.0 # m
const HIT_TIMEOUT := 900 # ticks
const PAST := 2.0 # m, behind which the board has passed an obstacle that it does not touch
# The board starts at rest and reaches the obstacle "at" metres down the slope; "ticks" are watched after it.
# The obstacle is a recycling bin or else the "movable" or "static" one. A "fast" hit would be a crash with a bin.
# The middle of a "static" obstacle's collision shape is "aside" metres from the board's line. On a "miss" the
# board passes it, with a few centimetres between it and the rider's shape, 0.25 m in radius.
const HITS := [
	{"name": "hit in the middle of the bin", "slope": 17.0, "at": 17.0, "ticks": 120},
	{"name": "hit off the middle, the bin turned as on the left of the street", "slope": 17.0, "at": 17.0, "ticks": 120, "aside": 0.3, "turn": 90.0},
	{"name": "hit fast enough to crash", "slope": 30.0, "at": 59.0, "ticks": 30, "crash": true},
	{"name": "bin against a wall", "slope": 17.0, "at": 4.0, "ticks": 240, "wall": true},
	{"name": "hit off the middle of a trash bin", "slope": 17.0, "at": 17.0, "ticks": 120, "movable": TRASH_SCENE, "aside": 0.3},
	{"name": "hit in the middle of a traffic cone", "slope": 17.0, "at": 17.0, "ticks": 120, "movable": CONE_SCENE},
	{"name": "fast hit on a traffic cone", "slope": 30.0, "at": 80.0, "ticks": 60, "movable": CONE_SCENE, "aside": 0.2, "fast": true},
	{"name": "hit in the middle of a construction drum", "slope": 17.0, "at": 17.0, "ticks": 120, "movable": DRUM_SCENE},
	{"name": "fast hit on a construction drum", "slope": 30.0, "at": 80.0, "ticks": 60, "movable": DRUM_SCENE, "aside": 0.2, "fast": true},
	{"name": "hit in the middle of a streetlight", "slope": 17.0, "at": 17.0, "ticks": 30, "static": LIGHT_SCENE, "crash": true},
	{"name": "hit on the edge of a streetlight", "slope": 17.0, "at": 17.0, "ticks": 60, "static": LIGHT_SCENE, "aside": 0.33},
	{"name": "past a streetlight, 0.42 m beside its middle", "slope": 17.0, "at": 17.0, "static": LIGHT_SCENE, "aside": 0.42, "miss": true},
	{"name": "hit in the middle of a tree, turned as on the left of the street", "slope": 17.0, "at": 17.0, "ticks": 30, "static": TREE_SCENE, "turn": 90.0, "crash": true},
	{"name": "hit on the edge of a tree, turned as on the right", "slope": 17.0, "at": 17.0, "ticks": 60, "static": TREE_SCENE, "turn": -90.0, "aside": 0.53},
	{"name": "past a tree, 0.64 m beside its middle", "slope": 17.0, "at": 17.0, "static": TREE_SCENE, "aside": 0.64, "miss": true},
]

var failures := 0
var tick := 0
var phase := "ride"

var level: Node
var cycler: Node
var pool: Node3D
var board: CharacterBody3D
var chunks: Array[Node3D] = []
var chunk_position := {}
var recycles := 0
var recheck := {}
var fastest := {}
var obstacle_count := 0

var stage: Node3D
var hit_index := -1
var struck: PhysicsBody3D # the obstacle that the board hits
var tilt := Basis.IDENTITY
var wall_front := INF
var hit_tick := 0
var hit_at := Vector3.ZERO # of the obstacle, along the slope
var speed_before := 0.0
var speed_after := 0.0
var momentum_after := 0.0
var highest := 0.0
var crashed_at := 0
var watching := false


func _initialize() -> void:
	level = (load(LEVEL) as PackedScene).instantiate()
	cycler = level.get_node("HillChunks")
	cycler.set("RunSeed", RUN_SEED)
	cycler.set("TrafficPool", null)
	pool = level.get_node("ObstaclePool") as Node3D
	board = level.get_node("BoardController") as CharacterBody3D
	for chunk in cycler.get_children():
		chunks.append(chunk as Node3D)
		(chunk.get("PedestrianSpawner") as Node).process_mode = Node.PROCESS_MODE_DISABLED
	root.add_child(level)

	# Runs after the board in every physics step.
	var source := GDScript.new()
	source.source_code = "extends Node\nsignal stepped\nfunc _physics_process(_delta: float) -> void:\n\tstepped.emit()\n"
	source.reload()
	var probe := Node.new()
	probe.set_script(source)
	probe.process_physics_priority = 200
	root.add_child(probe)
	probe.connect("stepped", _after_physics_step)


func _physics_process(_delta: float) -> bool:
	tick += 1
	match phase:
		"ride":
			run_ride()
		"reset":
			run_reset()
		"hits":
			return run_hits()
	return false


func placed(parent: Node) -> Array:
	return parent.get_children().filter(func(node: Node) -> bool: return node is PhysicsBody3D and node.get("ObstacleType") != null)


func obstacles() -> Array:
	var all := placed(pool)
	for chunk in chunks:
		all.append_array(placed(chunk))
	return all


func movable(among: Array) -> Array:
	return among.filter(func(node: Node) -> bool: return node is RigidBody3D)


func spawn_points(chunk: Node) -> Array:
	return chunk.find_children("*", "Marker3D", true, false).filter(func(node: Node) -> bool: return node.get("MaxTurnDeg") != null)


## The spawn points that the parked cars, the lanes and the grindables of the chunk leave free.
func free_points(chunk: Node) -> Array:
	return spawn_points(chunk).filter(func(point: Node3D) -> bool: return chunk.get("StreetLayout").call("IsFree", point.global_position, MARGIN))


## The spawn point nearest to an obstacle and how far the obstacle stands from it and is turned.
func placement(chunk: Node, obstacle: Node3D) -> Dictionary:
	var nearest: Node3D
	for point: Node3D in spawn_points(chunk):
		if nearest == null or point.global_position.distance_to(obstacle.global_position) < nearest.global_position.distance_to(obstacle.global_position):
			nearest = point
	var relative := nearest.global_transform.affine_inverse() * obstacle.global_transform
	return {
		"point": nearest,
		"distance": relative.origin.length(),
		"tilt": rad_to_deg(relative.basis.y.angle_to(Vector3.UP)),
		"turn": absf(rad_to_deg(relative.basis.get_euler().y)),
	}


## The budget of a chunk for the scene of an obstacle.
func budget_of(chunk: Node, scene_path: String) -> Resource:
	for budget: Resource in chunk.get("ObstacleBudgets"):
		if (budget.get("Scene") as PackedScene).resource_path == scene_path:
			return budget
	return null


## How common the obstacles of a budget are at a spawn point.
func weight_at(budget: Resource, point: Node) -> float:
	return budget.get(LOCATION_WEIGHTS[point.get("Location")])


## Whether a spawn point is for obstacles of this type and scene, and their budget for its location.
func allows(chunk: Node, point: Node, obstacle: Node) -> bool:
	var scenes: Array = point.get("Scenes")
	var budget := budget_of(chunk, obstacle.scene_file_path)
	return budget != null and weight_at(budget, point) > 0.0 and point.get("ObstacleType") == obstacle.get("ObstacleType") and (scenes.is_empty()
		or scenes.any(func(scene: PackedScene) -> bool: return scene.resource_path == obstacle.scene_file_path))


func check_placement(title: String, only: Array[Node3D], tolerance: float) -> void:
	var count := 0
	var points := 0
	var distance := 0.0
	var tilted := 0.0
	var turned_over := 0.0
	var speed := 0.0
	var fixed := 0
	var fixed_distance := 0.0
	var misplaced := 0
	var taken := {}
	for chunk in only:
		points += spawn_points(chunk).size()
		for obstacle: PhysicsBody3D in placed(chunk):
			var found := placement(chunk, obstacle)
			count += 1
			taken[found["point"]] = true
			if not allows(chunk, found["point"], obstacle):
				misplaced += 1
			if obstacle is StaticBody3D:
				fixed += 1
				fixed_distance = maxf(fixed_distance, found["distance"])
			distance = maxf(distance, found["distance"])
			tilted = maxf(tilted, found["tilt"])
			turned_over = maxf(turned_over, found["turn"] - float((found["point"] as Node).get("MaxTurnDeg")))
			if obstacle is RigidBody3D:
				speed = maxf(speed, maxf(obstacle.linear_velocity.length(), obstacle.angular_velocity.length()))
	check("%s: %d obstacles, %d of them static, on %d of %d spawn points, %d on a point that does not allow them" % [
		title, count, fixed, taken.size(), points, misplaced],
		fixed > 0 and count > fixed and taken.size() == count and misplaced == 0)
	check("%s: at most %.4f m from their points, tilted %.2f deg, %.2f deg past the allowed turn, moving at %.3f" % [
		title, distance, tilted, maxf(turned_over, 0.0), speed],
		distance < tolerance and fixed_distance < POSITION_TOLERANCE and tilted < 1.0 and turned_over < TURN_TOLERANCE and speed < REST_SPEED)


func check_stored(title: String) -> void:
	var stored := placed(pool)
	var shown := stored.filter(func(node: Node) -> bool: return (node as Node3D).visible)
	var solid := stored.filter(func(node: Node) -> bool: return PhysicsServer3D.body_get_space((node as PhysicsBody3D).get_rid()).is_valid())
	check("%s: %d stored, %d of them visible, %d in the physics space" % [title, stored.size(), shown.size(), solid.size()],
		shown.is_empty() and solid.is_empty())
	check("%s: %d obstacles in all (%d at the start)" % [title, obstacles().size(), obstacle_count], obstacles().size() == obstacle_count)


func fastest_of(bodies: Array) -> float:
	var speed := 0.0
	for body: RigidBody3D in movable(bodies):
		speed = maxf(speed, body.linear_velocity.length())
	return speed


## Throws the movable obstacles of a chunk at 7.7 m/s, whatever they weigh, and makes them tumble.
func knock(chunk: Node) -> void:
	for obstacle: RigidBody3D in movable(placed(chunk)):
		var velocity := Vector3(2.0 if obstacle.global_position.x < 0.0 else -2.0, 3.33, 6.67)
		obstacle.apply_impulse(obstacle.mass * velocity, Vector3(0.0, 1.5 * obstacle.center_of_mass.y, 0.2))


func run_ride() -> void:
	if tick == 1:
		for chunk in chunks:
			chunk_position[chunk] = chunk.global_position
		obstacle_count = obstacles().size()
		print("== start")
		var bodies := movable(obstacles())
		var known := bodies.filter(func(node: Node) -> bool: return (node as RigidBody3D).get_collision_exceptions().has(board))
		check("%d of %d movable obstacles leave the board's body out of their collisions" % [known.size(), bodies.size()],
			bodies.size() > 0 and known.size() == bodies.size())
		check_placement("placed", chunks, POSITION_TOLERANCE)
		check_stored("pool")
		return
	if tick == REST_TICKS:
		check_placement("after %d steps" % REST_TICKS, chunks, REST_TOLERANCE)

	for chunk in chunks:
		if chunk.get("Passed") and tick % 60 == 0:
			knock(chunk)
		if chunk.global_position.distance_to(chunk_position[chunk]) > 1.0:
			chunk_position[chunk] = chunk.global_position
			recycles += 1
			recheck[chunk] = tick + 10
			print("== %s recycled after %d steps, its obstacles moving at up to %.1f m/s" % [chunk.name, tick, fastest[chunk]])
			check("they were in motion", fastest[chunk] > 1.0)
			check_placement("placed", [chunk], POSITION_TOLERANCE)
			check_stored("pool")
		if recheck.get(chunk, 0) == tick:
			check_placement("10 steps later", [chunk], REST_TOLERANCE)
			if recycles >= RECYCLES:
				for other in chunks:
					knock(other)
				phase = "reset"
				tick = 0
				return
		fastest[chunk] = fastest_of(placed(chunk))
	if tick > RIDE_TIMEOUT:
		check("%d chunks recycled within %d steps (%d were)" % [RECYCLES, RIDE_TIMEOUT, recycles], false)
		start_hits()


func run_reset() -> void:
	match tick:
		15:
			print("== reset with obstacles moving at up to %.1f m/s" % fastest_of(obstacles()))
			check_static_unmoved()
			var event := InputEventAction.new()
			event.action = "Reset"
			event.pressed = true
			Input.parse_input_event(event)
		18:
			check_placement("placed", chunks, POSITION_TOLERANCE)
			check_stored("pool")
		30:
			check_placement("12 steps later", chunks, REST_TOLERANCE)

			print("== seeds")
			check_seeds()

			print("== every free spawn point in use")
			for chunk in chunks:
				chunk.get("StreetLayout").set("Patterns", [])
				for budget: Resource in chunk.get("ObstacleBudgets"):
					budget.set("MinPerChunk", 100)
			cycler.call("ResetChunks")
			var points := 0
			var count := 0
			for chunk in chunks:
				points += free_points(chunk).size()
				count += placed(chunk).size()
			check("the pool serves all of them: %d obstacles on %d points" % [count, points], count == points)
			start_hits()


## The movable obstacles have been knocked about, some of them against the static ones.
func check_static_unmoved() -> void:
	var count := 0
	var distance := 0.0
	for chunk in chunks:
		for obstacle: PhysicsBody3D in placed(chunk):
			if obstacle is StaticBody3D:
				count += 1
				distance = maxf(distance, placement(chunk, obstacle)["distance"])
	check("%d static obstacles at most %.4f m from their points" % [count, distance], count > 0 and distance < POSITION_TOLERANCE)


## Which obstacles a chunk seed puts in the first chunk, by the points' names, with their turns.
func layout(chunk_seed: int) -> Dictionary:
	chunks[0].call("PlaceObstacles", pool, chunk_seed)
	var result := {}
	for obstacle: PhysicsBody3D in placed(chunks[0]):
		var found := placement(chunks[0], obstacle)
		result[(found["point"] as Node).name] = [obstacle.scene_file_path, snappedf(found["turn"], 0.001)]
	return result


## What DRAWN_SEEDS chunk seeds put in the first chunk, in two rounds.
func check_seeds() -> void:
	var chunk := chunks[0]
	chunk.get("StreetLayout").set("Patterns", [])
	chunk.call("RegenerateStreet", 0)
	var layouts: Array[Dictionary] = []
	var different := 0
	var repeated := 0
	var misplaced := 0
	var numbers := {} # by scene, of the obstacles in each layout
	var at_location := {} # by scene, then by location
	for chunk_seed in DRAWN_SEEDS:
		var first := layout(chunk_seed)
		different += 0 if layouts.has(first) else 1
		layouts.append(first)
		var number := {}
		for obstacle: PhysicsBody3D in placed(chunk):
			var point: Node = placement(chunk, obstacle)["point"]
			var scene := obstacle.scene_file_path
			number[scene] = number.get(scene, 0) + 1
			var locations: Dictionary = at_location.get_or_add(scene, {})
			locations[point.get("Location")] = locations.get(point.get("Location"), 0) + 1
			misplaced += 0 if allows(chunk, point, obstacle) else 1
		for budget: Resource in chunk.get("ObstacleBudgets"):
			var scene := (budget.get("Scene") as PackedScene).resource_path
			(numbers.get_or_add(scene, []) as Array).append(number.get(scene, 0))
	for chunk_seed in DRAWN_SEEDS:
		repeated += 1 if layout(chunk_seed) == layouts[chunk_seed] else 0
	check("%d chunk seeds place %d different sets of obstacles" % [DRAWN_SEEDS, different], different == DRAWN_SEEDS)
	check("%d of them place the same obstacles in a second round" % repeated, repeated == DRAWN_SEEDS)
	check("%d of the obstacles stand where the point or the budget does not allow them" % misplaced, misplaced == 0)
	for budget: Resource in chunk.get("ObstacleBudgets"):
		var scene := (budget.get("Scene") as PackedScene).resource_path
		check("%s: %d to %d in a chunk, with a budget of %d to %d" % [
			scene.get_file(), numbers[scene].min(), numbers[scene].max(), budget.get("MinPerChunk"), budget.get("MaxPerChunk")],
			numbers[scene].min() == budget.get("MinPerChunk") and numbers[scene].max() == budget.get("MaxPerChunk"))
		check_locations(chunk, budget, at_location[scene])


## How often each spawn point of a location is taken by the obstacles of a budget.
func check_locations(chunk: Node, budget: Resource, taken: Dictionary) -> void:
	var sample := (budget.get("Scene") as PackedScene).instantiate()
	var type: int = sample.get("ObstacleType")
	sample.free()
	var points := {}
	for point: Node in free_points(chunk):
		if point.get("ObstacleType") == type:
			points[point.get("Location")] = points.get(point.get("Location"), 0) + 1
	var shares: Array = []
	for location: int in points:
		shares.append([budget.get(LOCATION_WEIGHTS[location]), float(taken.get(location, 0)) / points[location] / DRAWN_SEEDS, location])
	shares.sort()
	var ordered := true
	for i in range(1, shares.size()):
		ordered = ordered and (shares[i][0] == shares[i - 1][0] or shares[i][1] > shares[i - 1][1])
	check("a point has one in %s of the chunks" % ", ".join(shares.map(func(entry: Array) -> String:
		return "%.0f %% (%s %.1f)" % [100.0 * entry[1], LOCATION_WEIGHTS[entry[2]], entry[0]])), ordered)


func start_hits() -> void:
	level.queue_free()
	phase = "hits"
	tick = 0


func run_hits() -> bool:
	if stage != null:
		if watching and tick <= HIT_TIMEOUT:
			return false
		# The next hit is built in the next step, when this board is gone: a bin looks for the board.
		report_hit(HITS[hit_index])
		stage.queue_free()
		stage = null
		return false
	hit_index += 1
	if hit_index < HITS.size():
		build_hit(HITS[hit_index])
		return false
	print("%s: %d failed checks" % ["FAIL" if failures > 0 else "PASS", failures])
	quit(1 if failures > 0 else 0)
	return true


func build_hit(hit: Dictionary) -> void:
	tilt = Basis(Vector3.RIGHT, deg_to_rad(hit["slope"])) # +Z runs down the slope
	stage = Node3D.new()
	root.add_child(stage)
	add_box(Vector3(40.0, 1.0, 400.0), Transform3D(tilt, tilt * Vector3(0.0, -0.5, 180.0)))
	var respawn := Marker3D.new()
	respawn.add_to_group("Respawn")
	stage.add_child(respawn)

	board = (load(BOARD_SCENE) as PackedScene).instantiate() as CharacterBody3D
	board.position = Vector3(0.0, 0.12, 0.0)
	stage.add_child(board)
	# It would pause the tree for its replay after the fall.
	board.get_node("CrashReplay").process_mode = Node.PROCESS_MODE_DISABLED

	# After the board, as in the level, where the pool creates the obstacles.
	struck = (load(hit.get("static", hit.get("movable", BIN_SCENE))) as PackedScene).instantiate() as PhysicsBody3D
	var start := Vector3(hit.get("aside", 0.0), 0.0, hit["at"])
	var turned := Basis(Vector3.UP, deg_to_rad(hit.get("turn", 0.0)))
	# A static obstacle stands upright, a movable one at a right angle to the slope.
	var ground := Basis.IDENTITY if hit.has("static") else tilt
	if hit.has("static"):
		start.x -= (turned * (struck.get_node("CollisionShape3D") as Node3D).position).x
	struck.transform = Transform3D(ground * turned, tilt * start)
	stage.add_child(struck)

	wall_front = INF
	if hit.has("wall"):
		# Upright, as the houses are, and touching the bin's back.
		var back := tilt * (start + Vector3(0.0, 0.0, 0.5))
		wall_front = back.z
		add_box(Vector3(10.0, 6.0, WALL_THICKNESS), Transform3D(Basis.IDENTITY, back + Vector3(0.0, 1.0, 0.5 * WALL_THICKNESS)))

	tick = 0
	hit_tick = 0
	speed_before = 0.0
	speed_after = 0.0
	momentum_after = 0.0
	highest = 0.0
	crashed_at = 0
	watching = true


func add_box(size: Vector3, at: Transform3D) -> void:
	var body := StaticBody3D.new()
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = size
	shape.shape = box
	body.add_child(shape)
	body.transform = at
	stage.add_child(body)


## The motion model keeps the board's speed at a static obstacle: only the contact shows the hit.
func touches_static() -> bool:
	if struck is not StaticBody3D:
		return false
	for i in board.get_slide_collision_count():
		if board.get_slide_collision(i).get_collider() == struck:
			return true
	return false


## Follows the board and the obstacle. An impulse shows in the physics server's state at once.
func _after_physics_step() -> void:
	if not watching:
		return
	var speed: float = board.get("Speed")
	var state := PhysicsServer3D.body_get_direct_state(struck.get_rid())
	if hit_tick == 0 and (speed < speed_before - 0.1 or touches_static()):
		hit_tick = tick
		hit_at = tilt.inverse() * state.transform.origin
		speed_after = speed
		if struck is RigidBody3D:
			momentum_after = BOARD_MASS * speed + struck.mass * (tilt.inverse() * state.linear_velocity).z
	if hit_tick == 0:
		speed_before = speed
		watching = way_past() < PAST
		return
	if board.get("IsCrashed"):
		crashed_at = tick if crashed_at == 0 else crashed_at
	else:
		highest = maxf(highest, (tilt.inverse() * board.global_position).y)
	if tick >= hit_tick + int(HITS[hit_index]["ticks"]):
		watching = false


## Metres along the slope that the board is past the obstacle.
func way_past() -> float:
	return (tilt.inverse() * (board.global_position - struck.global_position)).z


func report_hit(hit: Dictionary) -> void:
	print("== %s" % hit["name"])
	if hit.has("miss"):
		check("the board passes at %.1f m/s without a contact: %.2f m past it" % [speed_before, way_past()], hit_tick == 0 and way_past() >= PAST)
		return
	check("the board reaches the obstacle at %.1f m/s" % speed_before, hit_tick > 0)
	if hit_tick == 0:
		return
	var moved := (tilt.inverse() * struck.global_position).distance_to(hit_at)
	if hit.has("static"):
		report_static_hit(hit, moved)
		return
	if hit.has("crash"):
		check("crash %d steps after the hit" % (crashed_at - hit_tick), speed_before > CRASH_SPEED and crashed_at > 0 and crashed_at - hit_tick < 2)
		check("the bin moves %.1f m" % moved, moved > 1.0)
		return

	if hit.has("fast"):
		check("with a bin it would be a crash, from %.1f m/s" % CRASH_SPEED, speed_before > CRASH_SPEED)
	check("no crash", crashed_at == 0)
	check("the board stays on the slope: %.2f m at most" % highest, highest < RIDE_HEIGHT)
	if hit.has("wall"):
		var centre := struck.to_global((struck as RigidBody3D).center_of_mass)
		check("the bin moves %.2f m and stays in front of the wall: centre %.2f m before it" % [moved, wall_front - centre.z],
			moved < 0.3 and centre.z < wall_front)
		check("the board stops: %.2f m/s, %.2f m before the wall" % [board.velocity.length(), wall_front - board.global_position.z],
			board.velocity.length() < 0.5 and board.global_position.z < wall_front)
		return

	var loss := 1.0 - speed_after / speed_before
	check("the board loses %.0f %% of its speed" % (100.0 * loss), loss > 0.03 and loss < 0.5)
	check("momentum down the slope: %.0f kg m/s before the hit, %.0f after it" % [BOARD_MASS * speed_before, momentum_after],
		momentum_after < 1.01 * BOARD_MASS * speed_before)
	check("the obstacle moves %.1f m" % moved, moved > 1.0)


func report_static_hit(hit: Dictionary, moved: float) -> void:
	check("the obstacle moves %.4f m" % moved, moved < 0.0001)
	var past := (tilt.inverse() * board.global_position).z - hit_at.z
	if hit.has("crash"):
		check("crash %d steps after the hit" % (crashed_at - hit_tick), crashed_at > 0 and crashed_at - hit_tick < 2)
		check("the board stays in front of it: %.2f m past it" % past, past < 0.0)
		return
	check("no crash", crashed_at == 0)
	check("the board stays on the slope: %.2f m at most" % highest, highest < RIDE_HEIGHT)
	check("the board rolls on: %.2f m past it" % past, past > 1.0)


func check(text: String, ok: bool) -> void:
	print("   %s %s" % ["ok  " if ok else "FAIL", text])
	if not ok:
		failures += 1

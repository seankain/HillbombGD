extends "res://tools/ride_check.gd"

## Headless check of the board without its rider, after a crash, when cars run into it
## (BoardController.GiveWayToCars).
##
## Builds a street whose road is as thin as that of level.tscn: level, down a slope and level again.
## The cars are the vehicles of the traffic, as level.tscn lists them. Checks that:
## - a car knocks a board that lies on the road away and then drives over it, up and down the street,
##   on the slope and where it begins and ends: the board never gets below the road, and comes to rest
##   on it, behind the car. A car whose shape is hollow may leave a board that lies across its way
##   where it is: so short along that way, the board can get past the bumper within a step;
## - so does the board of a rider who crashes head-on into a car, and after a reset the rider crashes
##   into the same car again;
## - a board that the windshield of a car hits, as after a crash in a jump, stays on the car.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/loose_board_check.gd
## Exits with code 1 if a check fails.

const LEVEL := "res://assets/Scenes/level.tscn"
const WAYPOINT_SCRIPT := "res://assets/Scripts/TrafficWaypoint.cs"

const LANE := 8.0 # m, from board to board
const NARROW_LANE := 3.0 # m, in which drivers do not drift from side to side
const CELL := 5.0 # m, of the road's triangles
const SLOPE_END := 40.0 # m along Z; the slope begins at 0
const ROAD_END := 100.0 # m, before the slope and behind it
const SPEEDS := [5.0, 10.0, 18.0] # m/s; the last one is the highest that drivers of the traffic reach
const HEADINGS := [0.0, 40.0, 90.0] # degrees, of the board from the way of the car
const ACROSS := 90.0

# Where the board lies, along Z, and which way the car drives.
const PLACES := [
	{"name": "up the slope", "at": 25.0, "way": -1.0},
	{"name": "up, where the slope begins", "at": SLOPE_END + 1.5, "way": -1.0},
	{"name": "up, over the crest", "at": 1.5, "way": -1.0},
	{"name": "down the slope", "at": 15.0, "way": 1.0},
	{"name": "down, over the crest", "at": -1.5, "way": 1.0},
	{"name": "down, where the slope ends", "at": SLOPE_END - 1.5, "way": 1.0},
]

const ORIGIN_HEIGHT := 0.1 # m, of the board's origin above the road
const START_GAP := 2.0 # m, from the bumper to the board
const PASS_STEPS := 240 # after which the slowest car has driven over the board, and the board lies still
const REST_SPEED := 0.1 # m/s
const MIN_HEIGHT := 0.03 # m, of the origin above the road; a little lower than ORIGIN_HEIGHT across a bend
const MAX_HEIGHT := 0.2 # m, the same, at rest
const MIN_THROW := 1.0 # m, that the slowest car knocks a board away

const RIDER_AT := 1.5 # m along Z, where the rider starts
const RIDER_ROLL := 16.0 # m, until the car comes
const CAR_SPEED := 10.0 # m/s
const CRASH_STEPS := 120 # for the car to arrive
const HOOD_HEIGHT := 2.0 # m above the road, of the board that the windshield hits
const HOOD_SPEED := 12.0 # m/s
const HOOD_STEPS := 60
const MIN_ON_CAR := 1.3 # m above the road


var vehicles: Array = []


func run_checks() -> void:
	var level := (load(LEVEL) as PackedScene).instantiate()
	vehicles = level.get_node("TrafficPool").get("NpcCarScenes")
	level.free()
	for vehicle: PackedScene in vehicles:
		await check_runs_over(vehicle)
	await check_crash()
	await check_hood()


func check_runs_over(vehicle: PackedScene) -> void:
	print("== %s" % name_of(vehicle))
	await clear_stage()
	var cases := []
	for place: Dictionary in PLACES:
		for speed: float in SPEEDS:
			for heading: float in HEADINGS:
				cases.append({"place": place, "speed": speed, "heading": heading})
	add_road(cases.size())
	for i in cases.size():
		cases[i]["board"] = add_loose_board()
	await physics_frame
	for i in cases.size():
		var case: Dictionary = cases[i]
		let_go(case["board"])
		put_on_road(case["board"], LANE * i, case["place"]["at"], case["place"]["way"], case["heading"])
		var car := add_car(vehicle, i)
		case["car"] = car
		drive(car, LANE * i, case["place"]["at"] - case["place"]["way"] * (START_GAP + float(car.get("FrontLength"))), case["place"]["way"], case["speed"])

	await watch(cases, PASS_STEPS)
	for place: Dictionary in PLACES:
		report(place["name"], cases.filter(func(case: Dictionary) -> bool: return case["place"] == place))


## Whether the boards have stayed above the road, been knocked away and driven over, and lie on the road.
func report(title: String, cases: Array) -> void:
	var lowest := INF
	var highest := 0.0
	var fastest := 0.0
	var shortest := INF
	var farthest := 0.0
	var behind := 0
	var left := 0
	for case: Dictionary in cases:
		var each: CharacterBody3D = case["board"]
		var moved: float = (each.global_position.z - case["place"]["at"]) * case["place"]["way"]
		lowest = minf(lowest, case["lowest"])
		highest = maxf(highest, height_above_road(each))
		fastest = maxf(fastest, each.velocity.length())
		if moved < MIN_THROW and case["heading"] == ACROSS and is_hollow(case["car"]):
			left += 1
		else:
			shortest = minf(shortest, moved)
			farthest = maxf(farthest, moved)
		behind += 1 if is_behind(each, case["car"]) else 0
	check("%s: %d of %d boards behind the car, %d knocked %.1f to %.1f m away, %d left where they lay across its way; their origins %.2f m above the road at least, %.2f m at most in the end" % [
		title, behind, cases.size(), cases.size() - left, shortest, farthest, left, lowest, highest],
		behind == cases.size() and shortest > MIN_THROW and lowest > MIN_HEIGHT and highest < MAX_HEIGHT and fastest < REST_SPEED)


func check_crash() -> void:
	print("== a rider crashes head-on into a car at %.0f m/s" % CAR_SPEED)
	await clear_stage()
	add_road(vehicles.size())
	var cases := []
	for i in vehicles.size():
		var rider := add_board(Vector3(LANE * i, road_height(RIDER_AT) + 0.11, RIDER_AT))
		rider.set("HoldBailUntilRespawn", true)
		cases.append({"board": rider, "car": add_car(vehicles[i], i)})
	await crash(cases)
	for case: Dictionary in cases:
		case["first"] = case["board"].get("IsCrashed")
	await watch(cases, PASS_STEPS)
	for case: Dictionary in cases:
		var height := height_above_road(case["board"])
		check("%s: crashed %s; board behind the car %s, %.2f m above the road, at least %.2f m before" % [
			name_of(case["car"]), case["first"], is_behind(case["board"], case["car"]), height, case["lowest"]],
			case["first"] and is_behind(case["board"], case["car"]) and case["lowest"] > MIN_HEIGHT and height < MAX_HEIGHT)

	var respawn := get_first_node_in_group("Respawn") as Node3D
	for i in cases.size():
		respawn.global_position = Vector3(LANE * i, road_height(RIDER_AT) + 0.11, RIDER_AT)
		cases[i]["board"].call("Respawn")
	await physics_frame
	var riding := cases.filter(func(case: Dictionary) -> bool: return not case["board"].get("IsCrashed")).size()
	await crash(cases)
	var again := cases.filter(func(case: Dictionary) -> bool: return case["board"].get("IsCrashed")).size()
	check("after a reset %d of %d ride, and %d crash into the same car again" % [riding, cases.size(), again],
		riding == cases.size() and again == cases.size())


## Lets the riders roll down the slope and drives the cars toward them.
func crash(cases: Array) -> void:
	while cases.any(func(case: Dictionary) -> bool: return case["board"].global_position.z < RIDER_AT + RIDER_ROLL):
		await physics_frame
	for i in cases.size():
		var car: Node3D = cases[i]["car"]
		drive(car, LANE * i, cases[i]["board"].global_position.z + START_GAP + 4.0 + float(car.get("FrontLength")), -1.0, CAR_SPEED)
	for step in CRASH_STEPS:
		await physics_frame
		if cases.all(func(case: Dictionary) -> bool: return case["board"].get("IsCrashed")):
			return


func check_hood() -> void:
	print("== a board %.1f m above the road is hit by the windshield of a car at %.0f m/s" % [HOOD_HEIGHT, HOOD_SPEED])
	await clear_stage()
	add_road(vehicles.size())
	var boards: Array[CharacterBody3D] = []
	var cars: Array[Node3D] = []
	for i in vehicles.size():
		board = add_loose_board()
		boards.append(board)
		cars.append(add_car(vehicles[i], i))
		drive(cars[i], LANE * i, SLOPE_END - 2.0, -1.0, HOOD_SPEED)
	await run(10)
	for i in vehicles.size():
		let_go(boards[i])
		boards[i].global_transform = cars[i].global_transform * Transform3D(Basis.IDENTITY, Vector3(0.0, HOOD_HEIGHT, 1.0 - float(cars[i].get("FrontLength"))))
	await run(HOOD_STEPS)
	for i in vehicles.size():
		var seen := cars[i].global_transform.affine_inverse() * boards[i].global_position
		check("%s: the board lies %.2f m above the road, %.1f m behind the bumper" % [name_of(cars[i]), seen.y, seen.z + float(cars[i].get("FrontLength"))],
			seen.y > MIN_ON_CAR and seen.z > -float(cars[i].get("FrontLength")) and seen.z < float(cars[i].get("RearLength")))


## Runs some physics steps and notes the lowest place of each board above the road.
func watch(cases: Array, count: int) -> void:
	for case: Dictionary in cases:
		case["lowest"] = INF
	for step in count:
		await physics_frame
		for case: Dictionary in cases:
			case["lowest"] = minf(case["lowest"], height_above_road(case["board"]))


func is_behind(loose: Node3D, car: Node3D) -> bool:
	return (car.global_transform.affine_inverse() * loose.global_position).z > float(car.get("RearLength"))


func is_hollow(car: Node3D) -> bool:
	return car.find_children("*", "CollisionShape3D", true, false).any(
		func(each: CollisionShape3D) -> bool: return each.shape is ConcavePolygonShape3D)


func name_of(vehicle: Variant) -> String:
	var path: String = vehicle.resource_path if vehicle is PackedScene else vehicle.scene_file_path
	return path.get_file().get_basename()


# ── The street ──

func road_height(z: float) -> float:
	return -clampf(z, 0.0, SLOPE_END) * tan(deg_to_rad(STREET_SLOPE))


func road_normal(z: float) -> Vector3:
	return Vector3.UP.rotated(Vector3.RIGHT, deg_to_rad(STREET_SLOPE) if z > 0.0 and z < SLOPE_END else 0.0)


func height_above_road(body: Node3D) -> float:
	return body.global_position.y - road_height(body.global_position.z)


## A road for some lanes: triangles, which are solid from above only.
func add_road(lanes: int) -> void:
	var faces := PackedVector3Array()
	for i in range(-1, ceili(lanes * LANE / CELL) + 1):
		for j in range(-roundi(ROAD_END / CELL), roundi((SLOPE_END + ROAD_END) / CELL)):
			var corners := [Vector2(i, j), Vector2(i + 1, j), Vector2(i + 1, j + 1), Vector2(i, j), Vector2(i + 1, j + 1), Vector2(i, j + 1)]
			for corner: Vector2 in corners:
				faces.append(Vector3(corner.x * CELL, road_height(corner.y * CELL), corner.y * CELL))
	var mesh := ConcavePolygonShape3D.new()
	mesh.set_faces(faces)
	var shape := CollisionShape3D.new()
	shape.shape = mesh
	var road := StaticBody3D.new()
	road.add_child(shape)
	stage.add_child(road)


# ── The boards and the cars ──

func add_loose_board() -> CharacterBody3D:
	var loose := add_board(Vector3(0.0, 50.0, -50.0))
	loose.set("HoldBailUntilRespawn", true)
	loose.get_node("CameraController").process_mode = Node.PROCESS_MODE_DISABLED
	return loose


## Starts a bail and takes the ragdoll away, so that the board is alone.
func let_go(loose: CharacterBody3D) -> void:
	loose.call("EnterCrash", Vector3.ZERO)
	loose.get_node("RiderRagdoll").call("Deactivate")
	loose.velocity = Vector3.ZERO


func put_on_road(loose: CharacterBody3D, x: float, z: float, way: float, heading: float) -> void:
	var normal := road_normal(z)
	var along := Vector3(0.0, 0.0, way).slide(normal).normalized()
	loose.global_basis = Basis.looking_at(along.rotated(normal, deg_to_rad(heading)), normal)
	loose.global_position = Vector3(x, road_height(z), z) + ORIGIN_HEIGHT * normal


func add_car(vehicle: PackedScene, driver_seed: int) -> Node3D:
	var car := vehicle.instantiate() as Node3D
	stage.add_child(car)
	(car.get("_rng") as RandomNumberGenerator).seed = driver_seed
	return car


## Drives a car from a place along the road, at a constant speed, with waypoints where the slope changes.
func drive(car: Node3D, x: float, from: float, way: float, speed: float) -> void:
	var stops := [from]
	for bend: float in ([0.0, SLOPE_END] if way > 0.0 else [SLOPE_END, 0.0]):
		if (bend - from) * way > 0.0:
			stops.append(bend)
	stops.append(SLOPE_END + ROAD_END if way > 0.0 else -ROAD_END)
	var next: Node3D = null
	stops.reverse()
	for stop: float in stops:
		var waypoint := Node3D.new()
		waypoint.set_script(load(WAYPOINT_SCRIPT))
		waypoint.position = Vector3(x, road_height(stop), stop)
		stage.add_child(waypoint)
		waypoint.set("LaneWidth", NARROW_LANE)
		waypoint.set("NextWaypoints", [next] if next != null else [])
		next = waypoint
	if not car.call("TryActivate", next, speed):
		check("%s can start" % name_of(car), false)

extends SceneTree

## Headless check of the spacing of the traffic: NpcCar, TrafficSimulator, TrafficSpawner and TrafficPool.
##
## Runs level.tscn without pedestrians and obstacles for SECONDS of game time and measures the
## speeds of the cars and the gaps between them ten times per second. The board does not roll; it is either left at the start,
## so that the traffic builds up, or moved down the street at RIDE_SPEED, so that chunks are recycled.
## Checks that:
## - every vehicle of the pool appears, about as often as another, and its scene has its measures;
## - the bodies of the cars have the paints of the pool, not all the same one;
## - no two cars overlap, in a lane or across lanes;
## - cars in a lane keep their distance bumper to bumper, standing and moving;
## - cars do not drive in trains;
## - cars do not jump, not even when they appear, and they brake and accelerate no harder than a car can;
## - no car passes a red light, and each signal lights the lens of its state and no other;
## - the wheels of the cars stay on the road, also where the slope begins and ends;
## - cars do not drive as if on rails: in LOOKAHEAD seconds they leave the straight line they were
##   on, but they stay in the lane, which bends and narrows beside parked cars;
## - no car touches a parked one;
## - no car stands still for longer than the lights can hold it;
## - no car appears near the board, or so that it comes up to the board before there is time to react.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/traffic_check.gd -- [ride] [seed=N] [seconds=N]
## Exits with code 1 if a check fails.

const LEVEL := "res://assets/Scenes/level.tscn"

const SECONDS := 240 # without the argument seconds=N
const TICKS_PER_SECOND := 60
const SAMPLE_TICKS := 6 # between two measurements of speeds and gaps
const RIDE_SPEED := 18.0 # m/s
const RIDE_SLOPE := 29.245 / 123.68 # of the chunks, start to end
const CHUNK_LENGTH := 123.68 # m
const MAX_SWING := 0.1 # m, by which the front of a car may swing out of its lane in a bend
const MAX_WHEEL_GAP := 0.15 # m, above or below the road, where the slope begins or ends below a car turned by 20 degrees
const USUAL_WHEEL_GAP := 0.03 # m, for 95 % of the wheels
const ROAD_MIN_NORMAL_Y := 0.9

const MEASURE_ERROR := 0.05 # m, between a vehicle and what its scene says of it
const MIN_SHAPE_DEPTH := 0.05 # m below the road, see NpcCar in docs/TrafficSystem.md
const MIN_VEHICLE_SHARE := 1.0 / 3.0 # of the appearances that a vehicle would have if all had as many
const PAINT_SHADER := "res://assets/materials/vehicle_paint.gdshader"
const MIN_PAINTS := 4 # on the cars of the pool; fewer than one pool in a million draws less of its 8 paints

const LANE_OFFSET := 3.0 # m across, at most, between cars in the same lane
const MIN_GAP := 1.5 # m, bumper to bumper
const MOVING := 4.0 # m/s
const MIN_HEADWAY := 0.8 # s, bumper to bumper, behind a car while moving
const TRAIN_HEADWAY := 1.5 # s, cars closer than that are in one train
const TRAIN_CARS := 3 # cars that make a train
const MAX_TRAIN_SHARE := 0.05 # of the moving cars' time
const QUEUE_GAP := 6.0 # m, bumper to bumper, at most, in a standing queue
const MAX_STEP := 0.5 # m, in a physics step
const MAX_BRAKING := 10.0 # m/s2, with what the bends at the waypoints add
const RED := 2 # TrafficLightState.Red
const LENSES := ["GreenLens", "YellowLens", "RedLens"] # of a TrafficLight, by TrafficLightState
const LOOKAHEAD := 2.0 # s, about what a player has to react to an oncoming car
const MIN_DRIFT := 0.3 # m across, after LOOKAHEAD, in one of four cases
const MAX_STANDING := 22.0 # s, one cycle of the lights
const MIN_BOARD_DISTANCE := 40.0 # m, TrafficSpawner.MinPlayerDistance
const MIN_BOARD_TIME := 2.0 # s, TrafficSpawner.MinPlayerTime less what a driver may be faster than the spawner's speed

var failures := 0
var tick := 0
var ride := false
var run_seed := 1
var seconds := SECONDS

var level: Node
var board: CharacterBody3D
var cars: Array[Node3D] = []
var body_of := {} # by car, its Body
var vehicles := {} # by the name of its scene, how many cars of a vehicle appeared
var rids: Array[RID] = [] # of the cars and the board
var signals: Array[Node] = []

var last_position := {}
var last_sample := {}
var last_speed := {}
var last_passed := {}
var passed_before := {} # some waypoints before the last one, as far back as a car is long
var standing := {}
var appeared: Array[Node3D] = [] # since the last physics step

var smallest_gap := INF
var smallest_gap_at := ""
var overlaps := 0 # car pairs, in samples
var overlap_pairs := {}
var followers := 0 # in samples, as the ones below
var close_followers := 0
var headways: Array[float] = []
var moving_cars := 0
var train_cars := 0
var longest_train := 0
var jumps := 0
var hardest_braking := 0.0
var hardest_acceleration := 0.0
var lines_passed := 0
var red_lights_run := 0
var states_shown := {} # of the signals
var wrong_lenses := 0 # signals, in samples
var longest_stand := 0.0
var most_cars := 0
var samples := 0
var car_samples := 0
var tracks := {}
var drifts: Array[float] = []
var speed_errors: Array[float] = []
var edge_gap := INF # m, from a car to the edge of its lane
var parked := {} # by chunk, what its parked cars take up of the ground, and where the chunk was then
var parked_gap := INF
var passes := 0 # of parked cars, in samples
var wheel_gaps: Array[float] = [] # m, between wheels and road
var crossing_samples := 0
var longest_queue := 0
var speeds := 0.0
var appearances := 0
var closest_appearance := INF # m, to the board
var near_appearances := 0
var soonest_arrival := INF # s, at the board, had both kept their velocities
var early_arrivals := 0


## The space that a vehicle takes up, model and collision shapes together, along and across its heading.
class Body:
	var front := 0.0 # m, from the origin to the front bumper
	var rear := 0.0
	var half_width := 0.0
	var bottom := INF # m, of the collision shapes, above the origin
	var wheels: Array[Vector3] = [] # from the origin to where the tyres touch the road

	func extend(box: AABB) -> void:
		front = maxf(front, -box.position.z)
		rear = maxf(rear, box.end.z)
		half_width = maxf(half_width, maxf(-box.position.x, box.end.x))

	func wheelbase() -> float:
		var places := wheels.map(func(wheel: Vector3) -> float: return wheel.z)
		return places.max() - places.min()


func _initialize() -> void:
	for argument in OS.get_cmdline_user_args():
		if argument == "ride":
			ride = true
		elif argument.begins_with("seed="):
			run_seed = int(argument.trim_prefix("seed="))
		elif argument.begins_with("seconds="):
			seconds = int(argument.trim_prefix("seconds="))

	level = (load(LEVEL) as PackedScene).instantiate()
	var cycler := level.get_node("HillChunks")
	cycler.set("RunSeed", run_seed)
	cycler.set("ObstaclePool", null)
	board = level.get_node("BoardController") as CharacterBody3D
	board.disable_mode = CollisionObject3D.DISABLE_MODE_KEEP_ACTIVE
	board.process_mode = Node.PROCESS_MODE_DISABLED
	for chunk in cycler.get_children():
		(chunk.get("PedestrianSpawner") as Node).process_mode = Node.PROCESS_MODE_DISABLED
	root.add_child(level)

	# Runs after the cars in every physics step.
	var source := GDScript.new()
	source.source_code = "extends Node\nsignal stepped\nfunc _physics_process(_delta: float) -> void:\n\tstepped.emit()\n"
	source.reload()
	var probe := Node.new()
	probe.set_script(source)
	probe.process_physics_priority = 200
	root.add_child(probe)
	probe.connect("stepped", _after_physics_step)


func _physics_process(delta: float) -> bool:
	tick += 1
	if tick == 1:
		start()
	if ride:
		board.velocity = Vector3(0.0, -RIDE_SLOPE, 1.0) * RIDE_SPEED
		board.global_position += board.velocity * delta
	if tick > seconds * TICKS_PER_SECOND:
		finish()
		quit(1 if failures > 0 else 0)
		return true
	return false


func start() -> void:
	var pool := level.get_node("TrafficPool")
	var measured := {}
	for car: Node3D in pool.get_children():
		cars.append(car)
		car.visibility_changed.connect(forget.bind(car))
		rids.append((car as CollisionObject3D).get_rid())
		if not measured.has(vehicle(car)):
			measured[vehicle(car)] = measure_body(car)
			vehicles[vehicle(car)] = 0
		body_of[car] = measured[vehicle(car)]
	check_paints((pool.get("Paints") as ColorPalette).colors)
	rids.append(board.get_rid())
	signals = level.find_children("*", "res://assets/Scripts/TrafficLight.cs", true, false)

	# The game draws these seeds by the clock.
	var generator := RandomNumberGenerator.new()
	generator.seed = run_seed
	(pool.get("_rng") as RandomNumberGenerator).seed = generator.randi()
	for car in cars:
		(car.get("_rng") as RandomNumberGenerator).seed = generator.randi()
	for chunk in level.get_node("HillChunks").get_children():
		if chunk.get("Spawner") != null:
			((chunk.get("Spawner") as Node).get("_rng") as RandomNumberGenerator).seed = generator.randi()


## The name of the scene of a car.
func vehicle(car: Node3D) -> String:
	return car.scene_file_path.get_file().get_basename()


func measure_body(car: Node3D) -> Body:
	var body := Body.new()
	var to_car := car.global_transform.affine_inverse()
	for mesh: MeshInstance3D in car.find_children("*", "MeshInstance3D", true, false):
		var box := to_car * mesh.global_transform * mesh.get_aabb()
		body.extend(box)
		if mesh.name.begins_with("Tire"):
			body.wheels.append(Vector3(box.get_center().x, box.position.y, box.get_center().z))
	for shape: CollisionShape3D in car.find_children("*", "CollisionShape3D", true, false):
		var box := to_car * shape.global_transform * shape.shape.get_debug_mesh().get_aabb()
		body.extend(box)
		body.bottom = minf(body.bottom, box.position.y)
	var measures := {"FrontLength": body.front, "RearLength": body.rear, "Wheelbase": body.wheelbase(), "Width": 2.0 * body.half_width}
	check("%s: %.2f m ahead of its origin, %.2f m behind, %.2f m between the axles, %.2f m wide, as its scene says" % (
		[vehicle(car)] + measures.values()),
		measures.keys().all(func(measure: String) -> bool: return absf(car.get(measure) - measures[measure]) < MEASURE_ERROR))
	check("%s: its collision shapes reach %.2f m below the road" % [vehicle(car), -body.bottom], body.bottom < -MIN_SHAPE_DEPTH)
	return body


func check_paints(paints: PackedColorArray) -> void:
	var painted := 0
	var seen := {}
	for car in cars:
		var body := car.find_child("Car", true, false) as MeshInstance3D
		var paint: Variant = body.get_instance_shader_parameter("paint")
		if (body.get_active_material(0) as ShaderMaterial).shader.resource_path == PAINT_SHADER and paint is Color and paints.has(paint):
			painted += 1
			seen[paint] = true
	check("%d of %d cars have one of the %d paints, %d different ones in all" % [painted, cars.size(), paints.size(), seen.size()],
		painted == cars.size() and seen.size() >= MIN_PAINTS)


## A car can return to the pool and leave it again between two physics steps.
func forget(car: Node3D) -> void:
	last_position.erase(car)
	last_sample.erase(car)
	last_speed.erase(car)
	last_passed.erase(car)
	passed_before.erase(car)
	tracks.erase(car)
	standing.erase(car)
	appeared.erase(car)
	if car.visible:
		appeared.append(car)


## Where the cars that came out of the pool are seen first.
func measure_appearances() -> void:
	for car in appeared:
		var to_board := board.global_position - car.global_position
		var distance := to_board.length()
		appearances += 1
		vehicles[vehicle(car)] += 1
		closest_appearance = minf(closest_appearance, distance)
		near_appearances += 1 if distance < MIN_BOARD_DISTANCE - MAX_STEP else 0

		var from := (car.get("CurrentWaypoint") as Node3D).global_position
		var direction := from.direction_to((car.get("TargetWaypoint") as Node3D).global_position)
		var closing := (direction * float(car.get("CruiseSpeed")) - board.velocity).dot(to_board) / distance
		if closing > 0.0:
			soonest_arrival = minf(soonest_arrival, distance / closing)
			early_arrivals += 1 if distance / closing < MIN_BOARD_TIME else 0
	appeared.clear()


func _after_physics_step() -> void:
	measure_appearances()

	var active: Array[Node3D] = []
	for car in cars:
		if car.visible:
			active.append(car)
			if last_position.has(car) and car.global_position.distance_to(last_position[car]) > MAX_STEP:
				jumps += 1
				last_sample.erase(car)
			last_position[car] = car.global_position
			watch_light(car)
	if tick % SAMPLE_TICKS != 0:
		return

	var speed := {}
	for car in active:
		speed[car] = measure_speed(car)
		speeds += speed[car]
		measure_drift(car, speed[car])
		measure_edge_gap(car)
		measure_parked_gap(car)
		measure_wheels(car)
		if absf(heading(car).x) > 0.7:
			crossing_samples += 1
	samples += 1
	car_samples += active.size()
	most_cars = maxi(most_cars, active.size())
	measure_spacing(active, speed)
	watch_signals()


## How far a car is from where it would be, had it gone on as it did LOOKAHEAD seconds ago.
func measure_drift(car: Node3D, speed: float) -> void:
	var from := flat((car.get("CurrentWaypoint") as Node3D).global_position)
	var along := from.direction_to(flat((car.get("TargetWaypoint") as Node3D).global_position))
	var track: Array = tracks.get_or_add(car, [])
	track.append([flat(car.global_position), speed])
	if track.size() <= int(LOOKAHEAD * TICKS_PER_SECOND / SAMPLE_TICKS):
		return
	var before: Array = track.pop_front()
	var next: Array = track[0]
	if before[1] > MOVING and speed > MOVING:
		var velocity: Vector2 = (next[0] - before[0]) * TICKS_PER_SECOND / SAMPLE_TICKS
		var error: Vector2 = flat(car.global_position) - before[0] - velocity * LOOKAHEAD
		drifts.append(absf(error.cross(along)))
		speed_errors.append(absf(error.dot(along)))


## How far the corners of a car are from the edges of its lane. In a bend some are still in the part
## of the lane before the last waypoint, or already in the one behind the next.
func measure_edge_gap(car: Node3D) -> void:
	var way: Array[Node3D] = [car.get("CurrentWaypoint"), car.get("TargetWaypoint")]
	for before: Node3D in passed_before.get(car, []):
		# The chunk behind a car can have been moved to the front.
		if before.global_position.distance_to(way[0].global_position) > CHUNK_LENGTH:
			break
		way.push_front(before)
	if not (way[-1].get("NextWaypoints") as Array).is_empty():
		way.append(way[-1].get("NextWaypoints")[0])
	for corner in corners(car):
		var gap := -INF
		for i in way.size() - 1:
			var from := flat(way[i].global_position)
			var to := flat(way[i + 1].global_position)
			# The first and the last part go on in a straight line.
			var part := clampf((corner - from).dot(to - from) / from.distance_squared_to(to),
				0.0 if i > 0 else -INF, 1.0 if i < way.size() - 2 else INF)
			var half_lane := 0.5 * lerpf(way[i].get("LaneWidth"), way[i + 1].get("LaneWidth"), clampf(part, 0.0, 1.0))
			gap = maxf(gap, half_lane - corner.distance_to(from.lerp(to, part)))
		edge_gap = minf(edge_gap, gap)


func measure_parked_gap(car: Node3D) -> void:
	for chunk in level.get_node("HillChunks").get_children():
		if chunk.get("StreetLayout") == null:
			continue
		if not parked.has(chunk) or parked[chunk]["at"] != (chunk as Node3D).global_position:
			parked[chunk] = {"at": (chunk as Node3D).global_position, "cars": parked_cars(chunk.get("StreetLayout"))}
		for ground: Array[Vector2] in parked[chunk]["cars"]:
			if ground[0].distance_to(flat(car.global_position)) > 15.0:
				continue
			var apart := -INF
			var along := ground[0].direction_to(ground[1])
			for axis: Vector2 in [heading(car), heading(car).orthogonal(), along, along.orthogonal()]:
				var body := extent(corners(car), axis)
				var other := extent(ground, axis)
				apart = maxf(apart, maxf(other.x - body.y, body.x - other.y))
			passes += 1
			parked_gap = minf(parked_gap, apart)


## How far the wheels of a car are above or below the road.
func measure_wheels(car: Node3D) -> void:
	for wheel: Vector3 in body_of[car].wheels:
		var at := car.to_global(wheel)
		var query := PhysicsRayQueryParameters3D.create(at + 2.0 * Vector3.UP, at + 20.0 * Vector3.DOWN)
		query.exclude = rids
		var road := root.world_3d.direct_space_state.intersect_ray(query)
		# Behind the first chunk and beyond the last one is nothing, or the steep end of a slab.
		if not road.is_empty() and road["normal"].y > ROAD_MIN_NORMAL_Y:
			wheel_gaps.append(absf(at.y - road["position"].y))


## The corners of the ground below the parked cars of a street, seen from above. Each car has two
## collision hulls, the one of its body first.
func parked_cars(street: Node3D) -> Array:
	var cars := []
	var shapes := street.get_node("ParkedCars").get_children()
	for i in int(street.get("ParkedCarCount")):
		var points: PackedVector3Array = ((shapes[2 * i] as CollisionShape3D).shape as ConvexPolygonShape3D).points
		var ground: Array[Vector2] = []
		for corner: int in [0, 1, 4, 5]:
			ground.append(flat(street.to_global(points[corner])))
		cars.append(ground)
	return cars


## Cars may pass a line on yellow, if they cannot stop, but not on red.
func watch_light(car: Node3D) -> void:
	var passed: Node = car.get("CurrentWaypoint")
	if last_passed.get(car, passed) != passed:
		passed_before[car] = ([last_passed[car]] + passed_before.get(car, [])).slice(0, 4)
		if passed.get("IsStopLine") and passed.get("StopLight") != null:
			lines_passed += 1
			if (passed.get("StopLight") as Node).get("State") == RED:
				red_lights_run += 1
	last_passed[car] = passed


## Whether each signal lights the lens of its state and no other.
func watch_signals() -> void:
	for light in signals:
		var state: int = light.get("State")
		var lit := LENSES.filter(func(lens: String) -> bool:
			return (light.get(lens) as MeshInstance3D).get_active_material(0) == light.get("LitMaterial"))
		states_shown[state] = true
		if lit != [LENSES[state]]:
			wrong_lenses += 1


func measure_speed(car: Node3D) -> float:
	var interval := float(SAMPLE_TICKS) / TICKS_PER_SECOND
	var speed: float = last_speed.get(car, 0.0)
	if last_sample.has(car):
		speed = car.global_position.distance_to(last_sample[car]) / interval
		if last_speed.has(car):
			hardest_braking = maxf(hardest_braking, (last_speed[car] - speed) / interval)
			hardest_acceleration = maxf(hardest_acceleration, (speed - last_speed[car]) / interval)
		last_speed[car] = speed
	last_sample[car] = car.global_position
	standing[car] = standing.get(car, 0.0) + interval if speed < 0.1 else 0.0
	longest_stand = maxf(longest_stand, standing[car])
	return speed


func measure_spacing(active: Array[Node3D], speed: Dictionary) -> void:
	var leader := {}
	var gap_to_leader := {}
	for car in active:
		var forward := heading(car)
		for other in active:
			if other == car:
				continue
			var offset := flat(other.global_position - car.global_position)
			if offset.length() > 60.0:
				continue
			if car.get_instance_id() < other.get_instance_id() and overlap(car, other):
				overlaps += 1
				overlap_pairs[[car, other]] = true
			var along := offset.dot(forward)
			if along <= 0.0 or absf(offset.cross(forward)) > LANE_OFFSET or heading(other).dot(forward) < 0.9:
				continue
			var gap: float = along - body_of[car].front - body_of[other].rear
			if gap < gap_to_leader.get(car, INF):
				gap_to_leader[car] = gap
				leader[car] = other

	var in_train := {}
	for car: Node3D in leader:
		var gap: float = gap_to_leader[car]
		followers += 1
		if gap < MIN_GAP:
			close_followers += 1
		if gap < smallest_gap:
			smallest_gap = gap
			smallest_gap_at = "after %.1f s at %.1f m/s behind %.1f m/s" % [
				float(tick) / TICKS_PER_SECOND, speed[car], speed[leader[car]]]
		if speed[car] > MOVING:
			headways.append(gap / speed[car])
			if gap / speed[car] < TRAIN_HEADWAY and speed[leader[car]] > MOVING:
				in_train[car] = leader[car]

	var members := {}
	for car: Node3D in in_train:
		var train: Array[Node3D] = [car]
		while in_train.has(train[-1]) and not train.has(in_train[train[-1]]):
			train.append(in_train[train[-1]])
		longest_train = maxi(longest_train, train.size())
		if train.size() >= TRAIN_CARS:
			for member in train:
				members[member] = true
	train_cars += members.size()

	for car: Node3D in leader:
		var queue := 1
		var last := car
		while leader.has(last) and gap_to_leader[last] < QUEUE_GAP and speed[last] < 0.5 and queue <= cars.size():
			last = leader[last]
			queue += 1
		longest_queue = maxi(longest_queue, queue)
	moving_cars += active.filter(func(car: Node3D) -> bool: return speed[car] > MOVING).size()


func flat(vector: Vector3) -> Vector2:
	return Vector2(vector.x, vector.z)


func heading(car: Node3D) -> Vector2:
	return flat(-car.global_basis.z).normalized()


## Whether the bodies of two cars overlap, seen from above.
func overlap(a: Node3D, b: Node3D) -> bool:
	var corners_a := corners(a)
	var corners_b := corners(b)
	for axis: Vector2 in [heading(a), heading(a).orthogonal(), heading(b), heading(b).orthogonal()]:
		var range_a := extent(corners_a, axis)
		var range_b := extent(corners_b, axis)
		if range_a.y <= range_b.x or range_b.y <= range_a.x:
			return false
	return true


func corners(car: Node3D) -> Array[Vector2]:
	var at := flat(car.global_position)
	var forward := heading(car)
	var body: Body = body_of[car]
	var side := forward.orthogonal() * body.half_width
	var front := at + forward * body.front
	var rear := at - forward * body.rear
	return [front + side, front - side, rear + side, rear - side]


func extent(points: Array[Vector2], axis: Vector2) -> Vector2:
	var result := Vector2(INF, -INF)
	for point in points:
		result.x = minf(result.x, point.dot(axis))
		result.y = maxf(result.y, point.dot(axis))
	return result


func finish() -> void:
	print("== %s, seed %d, %d s: at most %d cars, on average %.1f on the street and %.1f on cross streets, at %.1f m/s" % [
		"ride" if ride else "board at the start", run_seed, seconds, most_cars, float(car_samples - crossing_samples) / samples,
		float(crossing_samples) / samples, speeds / maxi(car_samples, 1)])
	check("%d pairs of cars overlapped, for %.1f s in all" % [overlap_pairs.size(), float(overlaps) * SAMPLE_TICKS / TICKS_PER_SECOND], overlaps == 0)
	check("smallest gap in a lane %.2f m (%s); %.1f %% of followers closer than %.1f m" % [
		smallest_gap, smallest_gap_at, 100.0 * close_followers / maxi(followers, 1), MIN_GAP], smallest_gap >= MIN_GAP)
	headways.sort()
	if headways.is_empty():
		check("cars followed each other", false)
	else:
		check("moving followers: headway %.2f s at the least, %.2f s for 5 %%, %.2f s at the median" % [
			headways[0], headways[headways.size() / 20], headways[headways.size() / 2]], headways[0] >= MIN_HEADWAY)
	check("trains of %d or more cars: %.1f %% of the driving time, the longest had %d cars" % [
		TRAIN_CARS, 100.0 * train_cars / maxi(moving_cars, 1), longest_train], train_cars <= MAX_TRAIN_SHARE * moving_cars)
	check("%d jumps; braked at up to %.1f m/s2, accelerated at up to %.1f m/s2" % [jumps, hardest_braking, hardest_acceleration],
		jumps == 0 and hardest_braking <= MAX_BRAKING and hardest_acceleration <= MAX_BRAKING)
	check("%d stop lines passed, %d of them on red" % [lines_passed, red_lights_run], lines_passed > 0 and red_lights_run == 0)
	check("%d signals showed %d states, %d times with another lens than that of the state" % [
		signals.size(), states_shown.size(), wrong_lenses], states_shown.size() == 3 and wrong_lenses == 0)
	drifts.sort()
	speed_errors.sort()
	check("%.0f s later cars were %.2f m beside their straight line at the median, %.2f m for 25 %%, %.2f m for 5 %%" % [
		LOOKAHEAD, share(drifts, 0.5), share(drifts, 0.25), share(drifts, 0.05)], share(drifts, 0.25) >= MIN_DRIFT)
	# Mostly the work of the lights, so it is no measure of the drivers.
	print("        and %.2f m along it at the median, %.2f m for 25 %%, %.2f m for 5 %%" % [
		share(speed_errors, 0.5), share(speed_errors, 0.25), share(speed_errors, 0.05)])
	wheel_gaps.sort()
	check("%d wheels: %.3f m off the road at the most, %.3f m for 5 %%" % [wheel_gaps.size(), share(wheel_gaps, 0.0), share(wheel_gaps, 0.05)],
		not wheel_gaps.is_empty() and share(wheel_gaps, 0.0) < MAX_WHEEL_GAP and share(wheel_gaps, 0.05) < USUAL_WHEEL_GAP)
	check("cars stayed %.2f m away from the edges of their lanes at the least" % edge_gap, edge_gap > -MAX_SWING)
	check("they passed parked cars at %.2f m at the least" % parked_gap if passes > 0 else "they passed no parked car", parked_gap > 0.0)
	check("longest stand %.1f s; longest standing queue %d cars" % [longest_stand, longest_queue], longest_stand <= MAX_STANDING)
	check("%d cars appeared, the closest %.1f m from the board; %d closer than %.0f m" % [
		appearances, closest_appearance, near_appearances, MIN_BOARD_DISTANCE], appearances > 0 and near_appearances == 0)
	check("they were %s" % vehicles, vehicles.values().min() >= MIN_VEHICLE_SHARE * appearances / vehicles.size())
	check("the soonest would have come up to the board in %.1f s; %d in less than %.1f s" % [
		soonest_arrival, early_arrivals, MIN_BOARD_TIME], early_arrivals == 0)


## The value that a share of the sorted values reaches.
func share(sorted: Array[float], part: float) -> float:
	return sorted[int((sorted.size() - 1) * (1.0 - part))] if not sorted.is_empty() else 0.0


func check(what: String, passed: bool) -> void:
	print(("  ok    " if passed else "  FAIL  ") + what)
	if not passed:
		failures += 1

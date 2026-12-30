extends "res://tools/ride_check.gd"

## Headless check of the street layouts: StreetLayout, StreetPattern, ParkingBay and GrindSpot in
## HillChunk.tscn. The planner behind them has unit tests of its own in tests/Street.Tests.
##
## Lays out the street of a chunk in level.tscn, without traffic and pedestrians, from many chunk seeds.
## Checks that:
## - every pattern occurs, about as often as its weight says;
## - every vehicle of the layout is parked, each about equally often;
## - parked cars stand on the road and touch neither each other nor anything else, such as the kerb, the
##   rail or an obstacle;
## - both lanes are clear over their whole width, end where the scene has them and keep their heights;
## - each grindable gets into every place on the kerbs, keeps its height above the road there and its
##   collision shape, and nothing is in the way of its rider;
## - a seed gives the same layout again after others;
## - no nodes are created any more once the street has had each layout.
##
## Then lets boards roll down the street from a standstill. Checks that:
## - a board that rolls into a parked car fast crashes in front of it;
## - a slow one stops there, on the road, without a crash, and rolls on once the rider turns away;
## - one that keeps to the lanes passes the whole row;
## - one that rolls onto a grindable, on either side of the street, grinds along it to its end.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/street_check.gd
## Exits with code 1 if a check fails.

const LEVEL := "res://assets/Scenes/level.tscn"
const CHUNK := "res://assets/Scenes/HillChunk.tscn"

const PARALLEL := 1 # ParkingKind
const PERPENDICULAR := 2

const DRAWS := 1000 # chunk seeds whose patterns are counted
const SHARE_TOLERANCE := 0.05 # of the chunks, or of the parked cars
const SEEDS := 150 # chunk seeds whose layouts are looked at
const ON_ROAD := 0.02 # m, between the road and the bottom of a parked car
const LIFT := 0.2 # m, by which shapes are held above the road to look for what they touch
const LANE_STEP := 0.5 # m, between the places at which a lane is looked at
const LANE_HEIGHT := 1.0 # m, that has to be clear above a lane
const LANE_SPARE := 0.1 # m, of the lane's width, which can end at the kerb
const HEIGHT_TOLERANCE := 0.01 # m

const KERB_HEIGHT := 0.52 # m, above the road, between the driveways
const GRIND_WIDTH := 1.0 # m, that has to be clear around the line of a grindable
const GRIND_HEIGHT := 1.8 # m, that has to be clear above the kerb there
const LINE_TOLERANCE := 0.06 # m, between the line of a grindable and the top of its shape
const LEDGE := 5.0 # m, from which a board rolls onto a grindable; it needs 4 m/s to grind
const GRIND_STEPS := 420

const CRASH_SPEED := 6.0 # m/s, for 75 kg and the threshold of 450 kg m/s
const RIDE_HEIGHT := 0.2 # m, at most, between the road and the board's origin on the ground
# The board starts "from" metres above the first parked car of a side and rolls to its middle.
const HITS := [
	{"name": "fast into the side of a car", "side": "Oncoming", "kind": PERPENDICULAR, "from": 22.0, "crash": true},
	{"name": "slowly into the side of a car", "side": "Oncoming", "kind": PERPENDICULAR, "from": 1.5},
	{"name": "fast into the rear of a car", "side": "Outgoing", "kind": PARALLEL, "from": 11.0, "crash": true},
	{"name": "slowly into the rear of a car", "side": "Outgoing", "kind": PARALLEL, "from": 1.5},
	{"name": "fast into the front of a car", "side": "Oncoming", "kind": PARALLEL, "from": 11.0, "crash": true},
]
const HIT_STEPS := 420
const LANDING_STEPS := 30 # after which the board has come down at the start
const TURN_STEPS := 60 # with the turn held, to get away from a car
const LEAVE_STEPS := 120
const MIN_LEAVE := 3.0 # m
const PASS_STEPS := 900

var level: Node
var chunk: Node3D
var street: Node3D
var pool: Node3D


func run_checks() -> void:
	await load_level()
	check_patterns()
	await check_layouts()
	await check_grindables()
	for hit: Dictionary in HITS:
		await check_hit(hit)
	await check_pass()
	for side: float in [1.0, -1.0]:
		for grindable: Node3D in street.get("Grindables"):
			await check_grind(grindable, side)


func load_level() -> void:
	await clear_stage()
	level = (load(LEVEL) as PackedScene).instantiate()
	var cycler := level.get_node("HillChunks")
	cycler.set("RunSeed", 1)
	cycler.set("TrafficPool", null)
	for each in cycler.get_children():
		(each.get("PedestrianSpawner") as Node).process_mode = Node.PROCESS_MODE_DISABLED
	board = level.get_node("BoardController") as CharacterBody3D
	board.process_mode = Node.PROCESS_MODE_DISABLED
	stage.add_child(level)
	chunk = cycler.get_child(0) as Node3D
	street = chunk.get("StreetLayout") as Node3D
	pool = level.get_node("ObstaclePool") as Node3D
	await run(2)


## The name of the present pattern.
func pattern() -> String:
	return (street.get("Pattern") as Resource).resource_name


func check_patterns() -> void:
	print("== patterns of %d chunk seeds" % DRAWS)
	var counts := {}
	var times: Array[int] = []
	for chunk_seed in DRAWS:
		var before := Time.get_ticks_usec()
		chunk.call("RegenerateStreet", chunk_seed)
		times.append(Time.get_ticks_usec() - before)
		counts[pattern()] = counts.get(pattern(), 0) + 1
	var weights := 0.0
	for each: Resource in street.get("Patterns"):
		weights += each.get("Weight")
	for each: Resource in street.get("Patterns"):
		var expected := float(each.get("Weight")) / weights
		var share := float(counts.get(each.resource_name, 0)) / DRAWS
		check("%s: %.1f %% of the chunks, by its weight %.1f %%" % [each.resource_name, 100.0 * share, 100.0 * expected],
			share > 0.0 and absf(share - expected) < SHARE_TOLERANCE)
	times.sort()
	print("        a layout takes %.2f ms at the median, %.2f ms for 1 %% of them, %.2f ms at most" % [
		0.001 * times[times.size() / 2], 0.001 * times[-times.size() / 100], 0.001 * times[-1]])


func check_layouts() -> void:
	print("== layouts of %d chunk seeds" % SEEDS)
	var original := (load(CHUNK) as PackedScene).instantiate()
	var layouts := []
	var cars := 0
	var vehicles := {} # number of cars by the length of their body
	for scene: PackedScene in street.get("ParkedCars"):
		var vehicle := scene.instantiate()
		vehicles[snappedf(((vehicle.get_node("Body") as CollisionShape3D).shape as BoxShape3D).size.z, 0.01)] = 0
		vehicle.free()
	var most_cars := 0
	var off_road := 0.0
	var touched := {}
	var overlaps := 0
	var in_lane := {}
	var narrowest := INF
	var ends := 0.0
	var heights := 0.0
	for chunk_seed in SEEDS:
		await lay_out(chunk_seed)
		layouts.append(layout())
		var hulls := parked_cars()
		cars += hulls.size()
		most_cars = maxi(most_cars, hulls.size())
		for hull: Dictionary in hulls:
			var length := snappedf((hull["body"].points[0] as Vector3).distance_to(hull["body"].points[1]), 0.01)
			vehicles[length] = vehicles.get(length, 0) + 1
			off_road = maxf(off_road, distance_to_road(hull["body"]))
			for shape: Shape3D in [hull["body"], hull["cabin"]]:
				for each in touching(shape, street.global_transform.translated_local(LIFT * Vector3.UP), true):
					touched[each] = pattern()
		for i in hulls.size():
			for j in i:
				overlaps += 0 if Geometry2D.intersect_polygons(outline(hulls[i]["body"]), outline(hulls[j]["body"])).is_empty() else 1
		for lane: String in ["OncomingLane", "OutgoingLane"]:
			for each in blocking(lane):
				in_lane[each] = pattern()
			var way := waypoints(lane)
			for each in way:
				narrowest = minf(narrowest, each.get("LaneWidth"))
			var scene_way: Array = original.get("StreetLayout").get(lane)
			for i: int in [0, -1]:
				ends = maxf(ends, (way[i].position as Vector3).distance_to((scene_way[i] as Node3D).position))
			heights = maxf(heights, largest_rise(way, scene_way))
	original.free()

	check("%d parked cars, at most %d on a street, at most %.3f m off the road" % [cars, most_cars, off_road], cars > 0 and off_road < ON_ROAD)
	check("by length in metres they are %s" % vehicles,
		vehicles.size() == (street.get("ParkedCars") as Array).size() and vehicles.values().all(
			func(count: int) -> bool: return absf(float(count) / cars - 1.0 / vehicles.size()) < SHARE_TOLERANCE))
	check("%d of them overlap, %d other things are touched %s" % [overlaps, touched.size(), touched if not touched.is_empty() else ""],
		overlaps == 0 and touched.is_empty())
	check("the lanes are at least %.2f m wide, with %d things in them %s" % [narrowest, in_lane.size(), in_lane if not in_lane.is_empty() else ""],
		in_lane.is_empty())
	check("they end at most %.4f m from where the scene has them, and are at most %.4f m higher or lower on the way" % [ends, heights],
		ends < HEIGHT_TOLERANCE and heights < HEIGHT_TOLERANCE)

	var nodes := Performance.get_monitor(Performance.OBJECT_NODE_COUNT)
	var repeated := 0
	var different := {}
	for chunk_seed in SEEDS:
		await lay_out(chunk_seed)
		repeated += 1 if layout() == layouts[chunk_seed] else 0
		different[layouts[chunk_seed].hash()] = true
	check("%d different layouts, %d of them the same in a second round" % [different.size(), repeated],
		repeated == SEEDS and different.size() > 0.9 * SEEDS)
	check("the second round creates %d nodes" % (Performance.get_monitor(Performance.OBJECT_NODE_COUNT) - nodes),
		Performance.get_monitor(Performance.OBJECT_NODE_COUNT) == nodes)


## Lays out the street and puts obstacles on it, as ChunkCycler does.
func lay_out(chunk_seed: int) -> void:
	chunk.call("RegenerateStreet", chunk_seed)
	chunk.call("PlaceObstacles", pool, chunk_seed)
	await physics_frame


## What a chunk seed decides about the street.
func layout() -> Array:
	return [pattern(), parked_cars().map(func(hull: Dictionary) -> PackedVector3Array: return hull["body"].points),
		waypoints("OncomingLane").map(func(each: Node3D) -> Vector3: return each.position),
		waypoints("OutgoingLane").map(func(each: Node3D) -> Vector3: return each.position),
		(street.get("Grindables") as Array).map(func(each: Node3D) -> Vector3: return each.position)]


## Where the grindables stand, and what is around them.
func check_grindables() -> void:
	print("== grindables in %d layouts" % SEEDS)
	var original := (load(CHUNK) as PackedScene).instantiate()
	var spots := street.find_children("*GrindSpot*", "Marker3D", false)
	for i in (street.get("Grindables") as Array).size():
		var grindable: Node3D = street.get("Grindables")[i]
		var scene_line := line_of(original.get("StreetLayout"), original.get("StreetLayout").get("Grindables")[i])
		var places := {}
		var off_height := 0.0
		var off_kerb := 0.0
		var off_shape := 0.0
		var in_the_way := {}
		for chunk_seed in SEEDS:
			await lay_out(chunk_seed)
			var line := line_of(street, grindable)
			var spot: Marker3D
			for each: Marker3D in spots:
				if spot == null or each.position.distance_to(line[0].lerp(line[1], 0.5)) < spot.position.distance_to(line[0].lerp(line[1], 0.5)):
					spot = each
			places[spot.name] = places.get(spot.name, 0) + 1
			for end in 2:
				off_height = maxf(off_height, absf(line[end].y - scene_line[end].y))
			var half: float = 0.5 * float(spot.get("Length"))
			for part: float in [0.02, 0.5, 0.98]:
				var place := line[0].lerp(line[1], part)
				var top := ground_at(place)
				off_shape = maxf(off_shape, absf(top.y - place.y) if top.body == grindable or grindable.is_ancestor_of(top.body) else INF)
				place.z = clampf(place.z, spot.position.z - half, spot.position.z + half)
				for behind: float in [0.0, 0.4]:
					var kerb := Vector3(place.x + behind * signf(place.x), 0.0, place.z)
					off_kerb = maxf(off_kerb, absf(ground_at(kerb, grindable).y - KERB_HEIGHT))
			var room := BoxShape3D.new()
			room.size = Vector3(GRIND_WIDTH, GRIND_HEIGHT, 2.0 * half)
			for each in touching(room, street.global_transform.translated_local(spot.position + (KERB_HEIGHT + 0.1 + 0.5 * GRIND_HEIGHT) * Vector3.UP), false):
				if not each.begins_with(grindable.name):
					in_the_way[each] = pattern()
		check("%s: in %d of %d places, %d to %d times each" % [grindable.name, places.size(), spots.size(), places.values().min(), places.values().max()],
			places.size() == spots.size())
		check("its line is at most %.4f m higher or lower than in the scene, and %.3f m from the top of its shape" % [off_height, off_shape],
			off_height < HEIGHT_TOLERANCE and off_shape < LINE_TOLERANCE)
		check("the kerb below and behind it is %.2f m high, at most %.3f m more or less" % [KERB_HEIGHT, off_kerb], off_kerb < ON_ROAD)
		check("%d things in the way of its rider %s" % [in_the_way.size(), in_the_way if not in_the_way.is_empty() else ""], in_the_way.is_empty())
	original.free()


## The ends of a grindable's line in the space of a street, the upper one first.
func line_of(of_street: Node3D, grindable: Node3D) -> Array[Vector3]:
	var path := grindable.find_children("*", "Path3D")[0] as Path3D
	var to_street := of_street.transform.affine_inverse() * grindable.transform * path.transform
	var ends: Array[Vector3] = [to_street * path.curve.get_point_position(0), to_street * path.curve.get_point_position(path.curve.point_count - 1)]
	ends.sort_custom(func(a: Vector3, b: Vector3) -> bool: return a.z < b.z)
	return ends


## The first body below a place of the street, other than a grindable, and its height above the road.
func ground_at(place: Vector3, except: Node3D = null) -> Dictionary:
	var query := PhysicsRayQueryParameters3D.create(street.to_global(Vector3(place.x, 3.0, place.z)), street.to_global(Vector3(place.x, -1.0, place.z)))
	var hit := street.get_world_3d().direct_space_state.intersect_ray(query)
	while not hit.is_empty() and except != null and (hit.collider == except or except.is_ancestor_of(hit.collider)):
		query.exclude = query.exclude + [hit.rid]
		hit = street.get_world_3d().direct_space_state.intersect_ray(query)
	return {"y": street.to_local(hit.position).y, "body": hit.collider} if not hit.is_empty() else {"y": INF, "body": null}


## The collision hulls of the parked cars, in the space of the street.
func parked_cars() -> Array:
	var shapes := street.get_node("ParkedCars").get_children()
	var cars := []
	for i in int(street.get("ParkedCarCount")):
		cars.append({"body": (shapes[2 * i] as CollisionShape3D).shape, "cabin": (shapes[2 * i + 1] as CollisionShape3D).shape})
	return cars


## The ground that a parked car stands on.
func outline(hull: ConvexPolygonShape3D) -> PackedVector2Array:
	var points := PackedVector2Array()
	for point in hull.points:
		if point.y < 0.1:
			points.append(Vector2(point.x, point.z))
	return Geometry2D.convex_hull(points)


## Largest distance between the road and the lower corners of a parked car.
func distance_to_road(hull: ConvexPolygonShape3D) -> float:
	var largest := 0.0
	for corner in hull.points:
		if corner.y > 0.1:
			continue
		var query := PhysicsRayQueryParameters3D.create(street.to_global(corner + 0.5 * Vector3.UP), street.to_global(corner - 0.5 * Vector3.UP))
		query.exclude = [street.get_node("ParkedCars").get_rid()]
		var road := street.get_world_3d().direct_space_state.intersect_ray(query)
		largest = maxf(largest, absf(street.to_local(road.position).y - corner.y) if not road.is_empty() else INF)
	return largest


## The names of the bodies that a shape touches.
func touching(shape: Shape3D, at: Transform3D, except_cars: bool) -> Array:
	var query := PhysicsShapeQueryParameters3D.new()
	query.shape = shape
	query.transform = at
	query.exclude = [street.get_node("ParkedCars").get_rid()] if except_cars else []
	return street.get_world_3d().direct_space_state.intersect_shape(query).map(
		func(result: Dictionary) -> String: return str(chunk.get_path_to(result.collider)))


## The waypoints of a lane from its entry to its exit, with those that have been put in.
func waypoints(lane: String) -> Array:
	var way := [street.get(lane)[0]]
	while not (way[-1].get("NextWaypoints") as Array).is_empty():
		way.append(way[-1].get("NextWaypoints")[0])
	return way


## What stands in a lane, anywhere in its width.
func blocking(lane: String) -> Array:
	var found := []
	var way := waypoints(lane)
	for i in way.size() - 1:
		var from: Vector3 = way[i].global_position
		var to: Vector3 = way[i + 1].global_position
		for step in ceili(from.distance_to(to) / LANE_STEP):
			var part := step * LANE_STEP / from.distance_to(to)
			var ground := ground_below(from.lerp(to, part))
			var across: Vector3 = (to - from).cross(ground.normal).normalized()
			var basis := Basis(across, ground.normal, across.cross(ground.normal))
			var box := BoxShape3D.new()
			box.size = Vector3(lerpf(way[i].get("LaneWidth"), way[i + 1].get("LaneWidth"), part) - LANE_SPARE, LANE_HEIGHT, LANE_STEP)
			found.append_array(touching(box, Transform3D(basis, ground.position + (LIFT + 0.5 * LANE_HEIGHT) * ground.normal), false))
	return found


## How far a lane is above or below its way in the scene, at most.
func largest_rise(way: Array, scene_way: Array) -> float:
	var largest := 0.0
	for point: Node3D in way:
		for i in scene_way.size() - 1:
			var from: Vector3 = scene_way[i].position
			var to: Vector3 = scene_way[i + 1].position
			var part := (point.position.z - from.z) / (to.z - from.z)
			if part >= 0.0 and part <= 1.0:
				largest = maxf(largest, absf(point.position.y - lerpf(from.y, to.y, part)))
	return largest


## Lays out the street with cars parked in the given way on a side and returns the first of them.
func park(side: String, kind: int) -> ConvexPolygonShape3D:
	var chunk_seed := 0
	while true:
		chunk.call("RegenerateStreet", chunk_seed)
		var there := parked_cars().map(func(car: Dictionary) -> ConvexPolygonShape3D: return car["body"]).filter(
			func(hull: ConvexPolygonShape3D) -> bool: return (hull.points[0].x > 0.0) == (side == "Oncoming"))
		if (street.get("Pattern") as Resource).get(side + "Kind") == kind and not there.is_empty():
			there.sort_custom(func(a: ConvexPolygonShape3D, b: ConvexPolygonShape3D) -> bool: return a.points[0].z < b.points[0].z)
			return there[0]
		chunk_seed += 1
	return null


## The bounds of a hull in the space of the street.
func bounds(hull: ConvexPolygonShape3D) -> AABB:
	var box := AABB(hull.points[0], Vector3.ZERO)
	for point in hull.points:
		box = box.expand(point)
	return box


## A board at rest on the road, at a place in the space of the street.
func add_rider(x: float, z: float) -> CharacterBody3D:
	var rider := add_board(street.to_global(Vector3(x, 0.0, z)) + 0.11 * Vector3.UP)
	rider.set("PushSpeedGain", 0.0)
	return rider


func check_hit(hit: Dictionary) -> void:
	print("== %s" % hit["name"])
	var car := bounds(park(hit["side"], hit["kind"]))
	var rider := add_rider(car.get_center().x, car.position.z - hit["from"])
	var hit_step := 0
	var crash_step := 0
	var speed := 0.0
	var highest := 0.0
	var before := Vector3.ZERO
	for step in range(1, HIT_STEPS):
		before = rider.global_position
		await physics_frame
		for i in rider.get_slide_collision_count():
			if hit_step == 0 and rider.get_slide_collision(i).get_collider() == street.get_node("ParkedCars"):
				hit_step = step
		if hit_step == 0:
			speed = rider.get("Speed")
		if step > LANDING_STEPS:
			highest = maxf(highest, street.to_local(rider.global_position).y)
		if rider.get("IsCrashed"):
			crash_step = step
			break
	var gap := car.position.z - street.to_local(rider.global_position).z
	check("the board reaches the car at %.1f m/s and is %.2f m before it, at most %.2f m above the road" % [speed, gap, highest],
		hit_step > 0 and gap > 0.0 and highest < RIDE_HEIGHT)
	if hit.has("crash"):
		check("crash %d steps after the hit" % (crash_step - hit_step), speed > CRASH_SPEED and crash_step > 0 and crash_step - hit_step < 2)
	else:
		check("no crash; %.1f s after the hit it moves by %.4f m in a step" % [STEP * (HIT_STEPS - hit_step), before.distance_to(rider.global_position)],
			speed < CRASH_SPEED and crash_step == 0 and before.distance_to(rider.global_position) < 0.001)
		var away := "Right" if hit["side"] == "Oncoming" else "Left"
		Input.action_press(away)
		await run(TURN_STEPS)
		Input.action_release(away)
		await run(LEAVE_STEPS)
		var way := before.distance_to(rider.global_position)
		check("%.1f s after a turn away from the kerb it is %.1f m away, crash %s" % [STEP * LEAVE_STEPS, way, rider.get("IsCrashed")],
			way > MIN_LEAVE and not rider.get("IsCrashed"))
	rider.queue_free()
	await physics_frame


func check_pass() -> void:
	print("== past a row of cars parked at a right angle")
	var car := bounds(park("Oncoming", PERPENDICULAR))
	var last := 0.0
	var inner := INF
	for each in parked_cars():
		last = maxf(last, bounds(each["body"]).end.z)
		inner = minf(inner, bounds(each["body"]).position.x)
	var rider := add_rider(inner - 0.7, car.position.z - 20.0)
	var speed := 0.0
	for step in PASS_STEPS:
		speed = await run_rider(rider)
		if street.to_local(rider.global_position).z > last or rider.get("IsCrashed"):
			break
	check("the board passes %d cars, 0.7 m beside them, at up to %.1f m/s" % [parked_cars().size(), speed],
		street.to_local(rider.global_position).z > last and not rider.get("IsCrashed"))
	rider.queue_free()


## Lets a board roll from a ledge onto a grindable on one side of the street.
func check_grind(grindable: Node3D, side: float) -> void:
	var chunk_seed := 0
	while signf(line_of(street, grindable)[0].x) != side or chunk_seed == 0:
		chunk.call("RegenerateStreet", chunk_seed)
		chunk_seed += 1
	await physics_frame
	var line := line_of(street, grindable)
	print("== along the %s on the %s, %.1f m down the street" % [grindable.name, "left" if side > 0.0 else "right", line[0].z])
	var start_at := Vector3(line[0].x, ground_at(line[0] + 0.1 * Vector3.BACK).y, line[0].z)
	var ledge := add_box(Vector3(1.0, 0.2, LEDGE), street.global_transform.translated_local(start_at - Vector3(0.0, 0.1, 0.5 * LEDGE)))
	var rider := add_board(street.to_global(start_at - (LEDGE - 0.3) * Vector3.BACK) + 0.15 * Vector3.UP)
	rider.set("PushSpeedGain", 0.0)
	rider.set("GrindBalanceNoiseDeg", 0.0)
	var began := INF
	var ended := -INF
	var aside := 0.0
	for step in GRIND_STEPS:
		await physics_frame
		var place := street.to_local(rider.global_position)
		if rider.get("IsGrinding"):
			began = minf(began, place.z)
			ended = place.z
			aside = maxf(aside, absf(place.x - line[0].x))
		elif ended > -INF:
			break
	check("the board grinds from %.1f m to %.1f m, at most %.3f m beside the line, which ends at %.1f m; crash %s" % [
		began, ended, aside, line[1].z, rider.get("IsCrashed")],
		began < line[0].z + 1.0 and absf(ended - line[1].z) < 0.3 and aside < 0.01 and not rider.get("IsCrashed"))
	rider.queue_free()
	ledge.queue_free()
	await physics_frame


func run_rider(rider: CharacterBody3D) -> float:
	await physics_frame
	return rider.get("Speed")

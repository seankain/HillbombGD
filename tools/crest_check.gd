extends "res://tools/ride_check.gd"

## Headless check of the ride over a crest, where the street drops away behind a level stretch, as it
## does behind every intersection of level.tscn: the board stays on the street, and an ollie stays short.
##
## Lets boards come to crests side by side, at speeds up to that of a long tuck. Checks that:
## - a board that rolls over the crest stays on the ground, wherever its steps fall, also where the
##   street begins with an edge up to 14 cm high;
## - an ollie at the crest or down the street flies little farther than one on the flat at the same
##   speed, and long enough for half a turn;
## - DownhillPull changes nothing on the flat, neither for an ollie nor for a jump off a ramp;
## - a ramp beside the board does not throw it up. The rider's shape, which is wider than the board, can
##   touch one, such as the curb ramps at the corners of the intersections;
## - the lip of a driveway, a steep face 15 cm high, neither stops the board nor throws it up.
##
## Then rides down level.tscn in a tuck, without cars, pedestrians and obstacles. Checks that:
## - the board stays on the ground on the way over the crests at top speed;
## - the road goes on from chunk to chunk without an edge: at the start, after the ride, in which every
##   chunk has been put behind the others, and after a reset.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/crest_check.gd
## Exits with code 1 if a check fails.

const LEVEL := "res://assets/Scenes/level.tscn"
const RUN_SEED := 7

const SPEEDS := [15.0, 25.0, 38.0] # m/s
const EDGES := [0.0, 0.02, 0.05, 0.14] # m, of the street above the level stretch
const PLACES := 8 # of the crest within the way a board moves in a step
const POPS := [12.0, 8.0, 4.0, 1.0, -10.0] # m before the crest; the last one is down the street
const RUN_UP := 60.0 # m
const LANE := 10.0 # m, from board to board
const FAR := 1000.0 # m, ahead of a board that stays on the flat
const ROLL := 40.0 # m, behind which the ride over a crest ends

const MAX_HOP := 0.04 # s off the ground, two steps
const OLLIE_LENGTH := 1.25 # at the crest, times that on the flat, in seconds and in metres
const OLLIE_HEIGHT := 3.5 # m, above the ground
const RAMP := 30.0 # degrees
const RAMP_SPEED := 12.0 # m/s
const MIN_LAUNCH := 0.9 # upward speed off the ramp, times that along it
const BESIDE_SPEEDS := [15.0, 25.0] # m/s
const BESIDE := [0.13, 0.16, 0.19, 0.22] # m, from the middle of the board to the side of the ramp
const BESIDE_HEIGHT := 0.4 # m, of the ramp's end
const MAX_LIFT := 0.5 # m/s upward, off the end of that ramp
const SAME_FLIGHT := 0.001 # s, m and m/s, between two flights that are the same
const LIP_SPEEDS := [4.0, 8.0, 12.0, 18.0, 25.0] # m/s
const LIP := 53.3 # degrees
const LIP_HEIGHT := 0.15 # m

const LEVEL_SECONDS := 40
const LANDING_STEPS := 60 # after which the board has come down at the start
const TOP_SPEED := 34.0 # m/s, which the ride has to reach
const MIN_CRESTS := 6
const SEAM_HALF := 30 # cm, before and behind a seam that are looked at
const MAX_RISE := 0.001 # m, of the road within a centimetre
const MAX_DROP := 0.01 # m; the slope of the street alone makes 0.003

var boards: Array[CharacterBody3D] = []
var crests := [] # of each board: "at", m along Z, and "edge", m
var chunks: Array[Node] = []


func run_checks() -> void:
	for speed: float in SPEEDS:
		await check_rolling(speed)
	for speed: float in SPEEDS:
		await check_ollies(speed)
	await check_ramp()
	for speed: float in BESIDE_SPEEDS:
		await check_beside_ramp(speed)
	for speed: float in LIP_SPEEDS:
		await check_lip(speed)
	await check_level()


func check_rolling(speed: float) -> void:
	print("== rolling over a crest at %.0f m/s" % speed)
	var ahead := []
	for edge: float in EDGES:
		for place_in_step in PLACES:
			ahead.append({"at": 1.0 + speed * STEP * place_in_step / PLACES, "edge": edge})
	await approach(speed, ahead)
	var flights := await fly(ceili(ROLL / speed / STEP))
	for i in EDGES.size():
		var time := 0.0
		var height := 0.0
		var reached := INF
		for lane in range(i * PLACES, (i + 1) * PLACES):
			time = maxf(time, flights[lane].time)
			height = maxf(height, flights[lane].height)
			reached = minf(reached, boards[lane].global_position.z)
		check("an edge of %.0f cm: at most %.2f s off the ground and %.2f m above it, all boards at least %.0f m on" % [100.0 * EDGES[i], time, height, reached],
			time < MAX_HOP and reached > 0.9 * ROLL)


func check_ollies(speed: float) -> void:
	print("== ollies at %.0f m/s" % speed)
	var ahead := POPS.map(func(pop: float) -> Dictionary: return {"at": pop, "edge": 0.0})
	ahead.append_array([{"at": FAR, "edge": 0.0}, {"at": FAR, "edge": 0.0}])
	await approach(speed, ahead)
	boards[-1].set("DownhillPull", 0.0)
	Input.action_press("Jump")
	var flights := await fly(180)
	var half_turn := PI / float(board.get("AirSpinRate"))
	var flat: Dictionary = flights[-2]
	var without_pull: Dictionary = flights[-1]
	check("on the flat: %.2f s, %.1f m; without the pull %.2f s, %.1f m" % [flat.time, flat.length, without_pull.time, without_pull.length],
		flat.time > half_turn and is_same_flight(flat, without_pull))
	for i in POPS.size():
		var flight: Dictionary = flights[i]
		check("%s: %.2f s, %.1f m, %.1f m above the ground" % ["%.0f m before the crest" % POPS[i] if POPS[i] > 0.0 else "down the street", flight.time, flight.length, flight.height],
			flight.time > half_turn and maxf(flight.time / flat.time, flight.length / flat.length) < OLLIE_LENGTH and flight.height < OLLIE_HEIGHT)


func check_ramp() -> void:
	print("== over a ramp of %.0f deg at %.0f m/s" % [RAMP, RAMP_SPEED])
	await approach(RAMP_SPEED, [{"at": FAR, "edge": 0.0}, {"at": FAR, "edge": 0.0}])
	boards[-1].set("DownhillPull", 0.0)
	var tilt := Basis(Vector3.RIGHT, -deg_to_rad(RAMP))
	add_box(Vector3(2.0 * LANE, 1.0, 2.0), Transform3D(tilt, Vector3(0.5 * LANE, 0.0, 2.0) + tilt * Vector3(0.0, -0.5, 1.0)))
	var flights := await fly(120)
	var launch := RAMP_SPEED * sin(deg_to_rad(RAMP))
	check("goes up at %.1f of %.1f m/s, for %.2f s; without the pull for %.2f s" % [flights[0].launch, launch, flights[0].time, flights[1].time],
		flights[0].launch > MIN_LAUNCH * launch and is_same_flight(flights[0], flights[1]))


func check_beside_ramp(speed: float) -> void:
	print("== beside a ramp of %.0f deg at %.0f m/s" % [STREET_SLOPE, speed])
	await approach(speed, BESIDE.map(func(_beside: float) -> Dictionary: return {"at": FAR, "edge": 0.0}))
	var tilt := Basis(Vector3.RIGHT, -deg_to_rad(STREET_SLOPE))
	var length := BESIDE_HEIGHT / sin(deg_to_rad(STREET_SLOPE))
	for i in BESIDE.size():
		add_box(Vector3(1.0, 1.0, length), Transform3D(tilt, Vector3(LANE * i + BESIDE[i] + 0.5, 0.0, 2.0) + tilt * Vector3(0.0, -0.5, 0.5 * length)))
	var highest := 0.0
	var fastest := -INF
	for step in ceili(10.0 / speed / STEP):
		await physics_frame
		for each in boards:
			highest = maxf(highest, each.global_position.y - 0.1)
			fastest = maxf(fastest, each.velocity.y)
	check("goes up at %.1f m/s at most, and %.2f m high" % [fastest, highest],
		fastest < MAX_LIFT and highest < BESIDE_HEIGHT and highest > 0.05)


## Every board meets the lip at another place within the way it moves in a step.
func check_lip(speed: float) -> void:
	print("== over the lip of a driveway at %.0f m/s" % speed)
	await approach(speed, range(PLACES).map(func(_place: int) -> Dictionary: return {"at": FAR, "edge": 0.0}))
	var tilt := Basis(Vector3.RIGHT, -deg_to_rad(LIP))
	var face := LIP_HEIGHT / sin(deg_to_rad(LIP))
	for i in PLACES:
		var foot := Vector3(LANE * i, 0.0, 1.0 + speed * STEP * i / PLACES)
		var sidewalk := foot + Vector3(0.0, LIP_HEIGHT, face * cos(deg_to_rad(LIP)))
		add_box(Vector3(0.8 * LANE, 0.1, face), Transform3D(tilt, foot + tilt * Vector3(0.0, -0.05, 0.5 * face)))
		add_box(Vector3(0.8 * LANE, 1.0, 2.0 * ROLL), Transform3D(Basis.IDENTITY, sidewalk + Vector3(0.0, -0.5, ROLL)))
	var flights := await fly(ceili(ROLL / speed / STEP))
	var time := 0.0
	var height := 0.0
	var reached := INF
	for i in PLACES:
		time = maxf(time, flights[i].time)
		height = maxf(height, flights[i].height - LIP_HEIGHT)
		reached = minf(reached, boards[i].global_position.z)
	check("at most %.2f s off the ground and %.2f m above it, all boards at least %.0f m on" % [time, height, reached],
		time < MAX_HOP and reached > 0.9 * ROLL)


func check_level() -> void:
	print("== down level.tscn in a tuck, for %d s" % LEVEL_SECONDS)
	await clear_stage()
	var level := (load(LEVEL) as PackedScene).instantiate()
	var cycler := level.get_node("HillChunks")
	cycler.set("RunSeed", RUN_SEED)
	cycler.set("TrafficPool", null)
	cycler.set("ObstaclePool", null)
	chunks = cycler.get_children()
	for chunk in chunks:
		(chunk.get("PedestrianSpawner") as Node).process_mode = Node.PROCESS_MODE_DISABLED
	board = level.get_node("BoardController") as CharacterBody3D
	board.get_node("CrashReplay").process_mode = Node.PROCESS_MODE_DISABLED
	stage.add_child(level)
	await run(2)
	check_seams("at the start")

	Input.action_press("Forward")
	var in_the_air := 0
	var crests_passed := 0
	var fastest := 0.0
	var was_level := false
	for i in LEVEL_SECONDS * 60:
		var speed := await run(1)
		in_the_air += int(i > LANDING_STEPS and not board.is_on_floor())
		var is_level: bool = board.get("SlopeAngle") < deg_to_rad(1.0)
		if was_level and not is_level:
			crests_passed += 1
			fastest = maxf(fastest, speed)
		was_level = is_level
	check("%d crests, at up to %.1f m/s: %.2f s off the ground" % [crests_passed, fastest, STEP * in_the_air],
		STEP * in_the_air < MAX_HOP and crests_passed >= MIN_CRESTS and fastest > TOP_SPEED and not board.get("IsCrashed"))
	check_seams("after the ride")
	board.call("Respawn")
	await run(2)
	check_seams("after a reset")


## Looks at the road, in the middle and in both lanes, where one chunk begins behind the other.
func check_seams(when: String) -> void:
	var from_the_top := chunks.duplicate()
	from_the_top.sort_custom(func(a: Node3D, b: Node3D) -> bool: return a.global_position.z < b.global_position.z)
	var rise := 0.0
	var drop := 0.0
	for chunk: Node3D in from_the_top.slice(1):
		for across: float in [-3.0, 0.0, 3.0]:
			var last := NAN
			for cm in range(-SEAM_HALF, SEAM_HALF + 1):
				var ground := ground_below(chunk.global_position + Vector3(across, 0.5, 0.01 * cm))
				var height: float = ground.position.y if not ground.is_empty() else -INF
				if not is_nan(last):
					rise = maxf(rise, height - last)
					drop = maxf(drop, last - height)
				last = height
	check("the road %s: from chunk to chunk it rises by at most %.1f mm in a centimetre and drops by at most %.1f mm" % [when, 1000.0 * rise, 1000.0 * drop],
		rise < MAX_RISE and drop < MAX_DROP)


## Brings boards to z = 0 at `speed`, side by side. Each has a crest of its own ahead: a level stretch
## up to "at", and behind it a street that begins "edge" higher.
func approach(speed: float, ahead: Array) -> void:
	await clear_stage()
	crests = ahead
	boards.clear()
	var tilt := Basis(Vector3.RIGHT, deg_to_rad(STREET_SLOPE))
	for i in crests.size():
		var crest := Vector3(LANE * i, 0.0, crests[i].at)
		var length: float = crest.z + 2.0 * RUN_UP
		add_box(Vector3(0.8 * LANE, 1.0, length), Transform3D(Basis.IDENTITY, crest - Vector3(0.0, 0.5, 0.5 * length)))
		add_box(Vector3(0.8 * LANE, 1.0, 400.0), Transform3D(tilt, crest + Vector3(0.0, crests[i].edge, 0.0) + tilt * Vector3(0.0, -0.5, 200.0)))
		var added := add_board(Vector3(crest.x, 0.11, minf(crest.z, 0.0) - RUN_UP))
		# One push, a hard tuck, and nothing that would change the speed again.
		added.set("PushSpeedGain", 8.0)
		added.set("AirDensity", 0.0)
		added.set("WobbleMaxLateralAccel", 0.0)
		boards.append(added)
	board = boards[0]

	Input.action_press("Forward")
	while boards.any(func(each: CharacterBody3D) -> bool: return each.global_position.z < -speed * STEP):
		for each in boards:
			var is_there := each.global_position.z >= -speed * STEP
			each.process_mode = Node.PROCESS_MODE_DISABLED if is_there else Node.PROCESS_MODE_INHERIT
			each.set("TuckAcceleration", clampf((speed - each.get("Speed")) / STEP, 0.0, 60.0))
		await physics_frame
	for each in boards:
		each.process_mode = Node.PROCESS_MODE_INHERIT


## Runs some steps and returns the longest flight of each board: its time, s, its length, m, the
## greatest height above the ground, m, and the speed upward in its first step, m/s.
func fly(count: int) -> Array:
	var longest := []
	var now := []
	for i in boards.size():
		longest.append({"time": 0.0, "length": 0.0, "height": 0.0, "launch": 0.0})
		now.append({})
	for step in count:
		var from := boards.map(func(each: CharacterBody3D) -> Vector3: return each.global_position)
		await physics_frame
		Input.action_release("Jump")
		for i in boards.size():
			if boards[i].is_on_floor():
				now[i] = {}
				continue
			var at := boards[i].global_position
			if now[i].is_empty():
				now[i] = {"from": from[i].z, "time": 0.0, "height": 0.0, "launch": boards[i].velocity.y}
			now[i].time += STEP
			now[i].length = at.z - now[i].from
			now[i].height = maxf(now[i].height, at.y - 0.1 - ground_height(crests[i], at.z))
			if now[i].time > longest[i].time:
				longest[i] = now[i]
	return longest


func is_same_flight(one: Dictionary, other: Dictionary) -> bool:
	return one.keys().all(func(key: String) -> bool: return absf(one[key] - other[key]) < SAME_FLIGHT)


func ground_height(crest: Dictionary, z: float) -> float:
	return 0.0 if z < crest.at else crest.edge - (z - crest.at) * tan(deg_to_rad(STREET_SLOPE))

extends SceneTree

## Headless check of the pedestrians: MobileNpc, HumanNpcSpawner and Crosswalk.
##
## "lights" runs level.tscn with traffic and sends the pedestrians back and forth over the crosswalks.
## Checks that:
## - they step onto the road only while the cars of that street have red, and are off it when these
##   get green;
## - no car touches a pedestrian;
## - they use both crosswalks, and nobody waits for longer than a cycle of the lights.
##
## "panic" runs it without traffic and obstacles and moves the board down the street toward one
## pedestrian after another, on the sidewalk and at the crosswalks, with up to MAX_ASIDE to the side
## of the middle.
## Checks that:
## - pedestrians in the way panic in every state, and few of them are hit;
## - they walk on once the board has passed;
## - whoever is hit lies on the ground, and walks again after the spawner has reused the body.
## With "calm" the pedestrians do not see the board. This shows how many it would hit, and it checks
## that a hit knocks down those who stand as well.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/pedestrian_check.gd -- lights|panic [calm] [speed=N] [seed=N] [seconds=N]
## Exits with code 1 if a check fails.

const LEVEL := "res://assets/Scenes/level.tscn"
const TICKS_PER_SECOND := 60
const SECONDS := 120 # without the argument seconds=N
const CYCLE := 22.0 # s, of the lights
const SETTLE_TICKS := 5 # after a pedestrian appears

# MobileNpc.State
const WALKING := 0
const WAITING := 1
const CROSSING := 2
const PANICKING := 3
const KNOCKED_DOWN := 4
const STATES := ["walking", "waiting", "crossing", "panicking", "knocked down"]
const RED := 2 # TrafficLightState.Red

# Of a car, see traffic_check.gd.
const CAR_FRONT := 1.8
const CAR_REAR := 5.76
const CAR_HALF_WIDTH := 1.49
const BODY_RADIUS := 0.5

# Places on either side of the crosswalks, from the origin of a chunk.
const PLACES: Array[Vector3] = [Vector3(-14.0, -28.7, 99.4), Vector3(11.5, -28.7, 98.5), Vector3(11.5, -28.7, 121.0)]

const SLOPE := 0.3057 # of the sidewalk
const LEAD := 3.0 # s, of the board to the pedestrian at the start of a run
const RUN_ON := 6.0 # s, after the board has passed
const MAX_ASIDE := 1.5 # m
const MAX_HIT_SHARE := 0.1
const NEAR := 1.4 # m, a pedestrian who does not panic is not to be passed closer than this

var failures := 0
var tick := 0
var mode := "lights"
var calm := false
var speed := 14.0
var run_seed := 1
var seconds := SECONDS

var level: Node
var board: CharacterBody3D
var random := RandomNumberGenerator.new()
var chunks: Array[Node3D] = []
var pedestrians: Array[CharacterBody3D] = []
var crosswalks := {} # Crosswalk -> the light of its cars
var chunk_of := {}
var shown_at := {}
var state_time := [0.0, 0.0, 0.0, 0.0, 0.0]

# lights
var on_road := {} # pedestrian -> crosswalk
var waiting := {}
var place := {}
var entries := {}
var bad_entries := 0
var caught := 0
var touched := {}
var longest_wait := 0.0
var fastest := 0.0

# panic
var target: CharacterBody3D
var run_time := 0.0
var in_the_way := {} # pedestrian -> state when the board came
var panicked := {}
var closest := {}
var runs := 0
var threatened := 0
var hits := {} # state -> number
var passes: Array[float] = []
var no_panic := 0
var surprised := 0 # hit less than 2 s after the board had been put in front of them
var walked_on := 0
var not_walked_on := 0
var fallen: Array[CharacterBody3D] = []
var reused := 0
var badly_reused := 0


func _initialize() -> void:
	for argument in OS.get_cmdline_user_args():
		if argument in ["lights", "panic"]:
			mode = argument
		elif argument == "calm":
			calm = true
		elif argument.begins_with("speed="):
			speed = float(argument.trim_prefix("speed="))
		elif argument.begins_with("seed="):
			run_seed = int(argument.trim_prefix("seed="))
		elif argument.begins_with("seconds="):
			seconds = int(argument.trim_prefix("seconds="))
	seed(run_seed)
	random.seed = run_seed

	level = (load(LEVEL) as PackedScene).instantiate()
	var cycler := level.get_node("HillChunks")
	cycler.set("RunSeed", run_seed)
	if mode == "panic":
		cycler.set("ObstaclePool", null)
		cycler.set("TrafficPool", null)
	board = level.get_node("BoardController") as CharacterBody3D
	board.disable_mode = CollisionObject3D.DISABLE_MODE_KEEP_ACTIVE
	board.process_mode = Node.PROCESS_MODE_DISABLED
	for chunk: Node3D in cycler.get_children():
		var spawner: Node = chunk.get("PedestrianSpawner")
		spawner.set("MaxActive", 8)
		spawner.set("MinSpawnInterval", 0.5)
		spawner.set("MaxSpawnInterval", 1.0)
		chunks.append(chunk)
	root.add_child(level)


func _physics_process(delta: float) -> bool:
	tick += 1
	if tick == 1:
		start()
	for pedestrian in pedestrians:
		if pedestrian.visible and settled(pedestrian):
			state_time[pedestrian.get("State")] += delta
	if mode == "lights":
		watch_lights(delta)
	else:
		ride(delta)
	if tick > seconds * TICKS_PER_SECOND:
		finish()
		quit(1 if failures > 0 else 0)
		return true
	return false


func start() -> void:
	for chunk in chunks:
		var spawner: Node = chunk.get("PedestrianSpawner")
		(spawner.get("_rng") as RandomNumberGenerator).seed = random.randi()
		for node in spawner.get_children():
			if node is CharacterBody3D:
				pedestrians.append(node)
				chunk_of[node] = chunk
				shown_at[node] = 0
				node.visibility_changed.connect(func() -> void: shown_at[node] = tick)
				if calm:
					node.set("AlarmTimeRange", Vector2.ZERO)
		if mode == "lights":
			crosswalks[chunk.get_node("Intersection/MainStreetCrosswalk")] = chunk.get_node("Intersection/OutgoingStraightTrafficSignal")
			crosswalks[chunk.get_node("Intersection/SideStreetCrosswalk")] = chunk.get_node("Intersection/IntersectionLeftTrafficSignal")
	for crosswalk: Node3D in crosswalks:
		entries[crosswalk.name] = 0
	if mode == "panic":
		board.global_position = chunks[0].global_position + Vector3(0.0, 40.0, 0.0)


func settled(pedestrian: Node3D) -> bool:
	return tick >= shown_at[pedestrian] + SETTLE_TICKS


func watch_lights(delta: float) -> void:
	var cars := level.get_node("TrafficPool").get_children().filter(func(car: Node3D) -> bool: return car.visible)
	for pedestrian in pedestrians:
		if not pedestrian.visible or not settled(pedestrian):
			on_road.erase(pedestrian)
			waiting.erase(pedestrian)
			place.erase(pedestrian)
			continue

		# Back and forth between the places; the spawner sends them elsewhere when they arrive.
		var origin: Vector3 = chunk_of[pedestrian].global_position
		if not place.has(pedestrian) or flat(pedestrian.global_position - origin - place[pedestrian]).length() < 1.5:
			var others := PLACES.filter(func(other: Vector3) -> bool: return other != place.get(pedestrian))
			place[pedestrian] = others[random.randi_range(0, others.size() - 1)]
			pedestrian.call("SetDestination", origin + place[pedestrian])

		var state: int = pedestrian.get("State")
		waiting[pedestrian] = waiting.get(pedestrian, 0.0) + delta if state == WAITING else 0.0
		longest_wait = maxf(longest_wait, waiting[pedestrian])

		var now: Node3D = null
		for crosswalk: Node3D in crosswalks:
			if crosswalk.call("IsOnRoad", pedestrian.global_position):
				now = crosswalk
		if now != null:
			var is_red: bool = crosswalks[now].get("State") == RED
			if on_road.get(pedestrian) == null:
				entries[now.name] += 1
				if not is_red:
					bad_entries += 1
			elif not is_red:
				caught += 1
			fastest = maxf(fastest, flat(pedestrian.velocity).length())
		on_road[pedestrian] = now

		for car: Node3D in cars:
			var local := car.global_transform.affine_inverse() * pedestrian.global_position
			var beside := Vector2(maxf(absf(local.x) - CAR_HALF_WIDTH, 0.0), maxf(maxf(-local.z - CAR_FRONT, local.z - CAR_REAR), 0.0))
			if beside.length() < BODY_RADIUS and absf(local.y) < 2.0:
				touched[[car, pedestrian]] = STATES[state]


func ride(delta: float) -> void:
	if tick < 10 * TICKS_PER_SECOND:
		return
	if target == null:
		start_run()
		return

	run_time += delta
	board.global_position += Vector3(0.0, -SLOPE, 1.0) * speed * delta
	for pedestrian: CharacterBody3D in in_the_way:
		var state: int = pedestrian.get("State")
		if state == PANICKING:
			panicked[pedestrian] = true
		if state != KNOCKED_DOWN:
			in_the_way[pedestrian] = state
			closest[pedestrian] = minf(closest[pedestrian], flat(pedestrian.global_position - board.global_position).length())
	if run_time > LEAD + 1.5:
		board.velocity = Vector3.ZERO
	if run_time > LEAD + RUN_ON:
		end_run()


func start_run() -> void:
	var candidates := pedestrians.filter(func(pedestrian: CharacterBody3D) -> bool:
		var z: float = pedestrian.global_position.z - chunk_of[pedestrian].global_position.z
		return pedestrian.visible and settled(pedestrian) and pedestrian.get("State") < PANICKING and z > 15.0 and z < 100.0)
	# Those at the crosswalks first: there are fewer of them.
	var crossing := candidates.filter(func(pedestrian: CharacterBody3D) -> bool: return pedestrian.get("State") != WALKING)
	if runs % 2 == 0 and not crossing.is_empty():
		candidates = crossing
	if candidates.is_empty():
		return
	target = candidates[random.randi_range(0, candidates.size() - 1)]
	var aside := random.randf_range(-MAX_ASIDE, MAX_ASIDE)
	board.global_position = target.global_position + Vector3(aside, 0.2 + SLOPE * speed * LEAD, -speed * LEAD)
	board.velocity = Vector3(0.0, -SLOPE, 1.0) * speed
	run_time = 0.0
	runs += 1
	in_the_way.clear()
	panicked.clear()
	closest.clear()
	for pedestrian in pedestrians:
		var offset := pedestrian.global_position - board.global_position
		if pedestrian.visible and pedestrian.get("State") < PANICKING and offset.z > speed * 2.0 and offset.z < speed * (LEAD + 1.0) and absf(offset.x) < MAX_ASIDE:
			in_the_way[pedestrian] = pedestrian.get("State")
			closest[pedestrian] = INF


func end_run() -> void:
	for pedestrian: CharacterBody3D in in_the_way:
		threatened += 1
		if not panicked.has(pedestrian) and closest[pedestrian] < NEAR:
			no_panic += 1
		if pedestrian.get("State") == KNOCKED_DOWN:
			hits[in_the_way[pedestrian]] = hits.get(in_the_way[pedestrian], 0) + 1
			fallen.append(pedestrian)
		else:
			passes.append(closest[pedestrian])
			if pedestrian.get("State") == PANICKING:
				not_walked_on += 1
			else:
				walked_on += 1
	target = null
	for pedestrian in pedestrians:
		if pedestrian.visible and pedestrian.get("State") == KNOCKED_DOWN and not in_the_way.has(pedestrian):
			surprised += 1
			fallen.append(pedestrian)

	# The spawner puts the fallen ones back and uses them again at once.
	for pedestrian in fallen:
		var spawner: Node = chunk_of[pedestrian].get("PedestrianSpawner")
		spawner.call("ReturnNpc", pedestrian)
		pedestrian.call("Activate", chunk_of[pedestrian].global_position + PLACES[1], 1.5)
		pedestrian.call("SetDestination", chunk_of[pedestrian].global_position + Vector3(10.0, -14.0, 48.0))
		check_reused.call_deferred(pedestrian)
	fallen.clear()


func check_reused(pedestrian: CharacterBody3D) -> void:
	var from := pedestrian.global_position
	for i in 60:
		await physics_frame
	reused += 1
	var skeleton: Skeleton3D = pedestrian.find_children("*", "Skeleton3D", true, false)[0]
	var hips := skeleton.global_transform * skeleton.get_bone_global_pose(skeleton.find_bone("Hips")).origin
	var is_up := hips.y - pedestrian.global_position.y > 0.6 and flat(hips - pedestrian.global_position).length() < 0.3
	var simulator: PhysicalBoneSimulator3D = skeleton.find_children("*", "PhysicalBoneSimulator3D", true, false)[0]
	var walked := flat(pedestrian.global_position - from).length()
	if not is_up or walked < 1.0 or simulator.is_simulating_physics() or pedestrian.get("State") == KNOCKED_DOWN:
		badly_reused += 1
	pedestrian.call("Disable")


func flat(vector: Vector3) -> Vector2:
	return Vector2(vector.x, vector.z)


func finish() -> void:
	var total := 0.0
	for time: float in state_time:
		total += time
	var shares: Array[String] = []
	for state in STATES.size():
		shares.append("%s %.1f %%" % [STATES[state], 100.0 * state_time[state] / total])
	print("== %s, seed %d, %d s: %.0f pedestrian-seconds: %s" % [mode, run_seed, seconds, total, ", ".join(shares)])
	if mode == "lights":
		finish_lights()
	else:
		finish_panic()


func finish_lights() -> void:
	check("crossings: %s" % entries, entries.values().min() > 10)
	check("%d stepped onto the road without red for the cars" % bad_entries, bad_entries == 0)
	check("%.1f s on the road with green or yellow for the cars" % (float(caught) / TICKS_PER_SECOND), caught == 0)
	check("%d pedestrians touched by a car %s" % [touched.size(), touched.values()], touched.is_empty())
	check("longest wait %.1f s" % longest_wait, longest_wait > 0.0 and longest_wait <= CYCLE)
	print("        fastest crossing %.2f m/s" % fastest)


func finish_panic() -> void:
	passes.sort()
	var hit := 0
	var hit_states: Array[String] = []
	for state: int in hits:
		hit += hits[state]
		hit_states.append("%d %s" % [hits[state], STATES[state]])
	var share := float(hit) / maxi(threatened, 1)
	print("%d runs at %.0f m/s toward %d pedestrians in the way" % [runs, speed, threatened])
	check("%d hit (%.0f %%): %s" % [hit, 100.0 * share, ", ".join(hit_states)], threatened > 5 and (calm or share <= MAX_HIT_SHARE))
	if not passes.is_empty():
		print("        %d more hit where the board was put on the street" % surprised)
		print("        the others were %.2f m away at the least, %.2f m at the median" % [passes[0], passes[passes.size() / 2]])
	if not calm:
		check("%d of them did not panic, although the board passed closer than %.1f m" % [no_panic, NEAR], no_panic == 0)
		check("%d walked on within %.0f s, %d did not" % [walked_on, RUN_ON, not_walked_on], not_walked_on == 0 and walked_on > 0)
	else:
		check("hit while waiting: %d" % hits.get(WAITING, 0), hits.has(WAITING))
		check("%d knocked down stood up when reused, %d did not" % [reused - badly_reused, badly_reused], reused > 0 and badly_reused == 0)


func check(what: String, passed: bool) -> void:
	print(("  ok    " if passed else "  FAIL  ") + what)
	if not passed:
		failures += 1

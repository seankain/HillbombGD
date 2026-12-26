extends "res://tools/ride_check.gd"

## Headless check of the ollie in BoardController.tscn: the pop, the feet on the deck and the landing.
## The timing of the clip and the pitch of the board alone are tested in tests/BoardPhysics.Tests.
##
## Jumps on the flat, down a street, out of a push, a tuck and a landing, rolling backward, with half a
## turn, from a ledge onto the street, onto a box, and onto and off a rail. Measures every step of each
## jump and checks that:
## - both soles stay on the deck from the pop until the rider stands again, by the vertices of the
##   rider's mesh; a foot that pushes is back on it within PUSH_FOOT_TIME;
## - the trailing end of the board goes down to the ground in the pop and the leading end comes up at
##   once; the board is level again under folded legs, and no part of it goes into the ground;
## - the back foot goes to the tail and the front foot toward the nose;
## - the board touches down along the ground, with the legs out, the knees take the landing, and the
##   rider stands as before after it, or goes from it into the tuck without standing up;
## - no bone jumps, and the hips neither stop nor drop faster in the step of the touchdown;
## - a rail does not hold the board down in a jump, and the board lies along a sloped one;
## - after a crash in the pop the board drops level, and after a respawn, also one out of the pop, the
##   board is level and the rider stands as before.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/ollie_check.gd
## "-- --trace" prints the measured steps. Exits with code 1 if a check fails.

const STAND_STEPS := 55 # longer than the Land clip and a cross-fade

const SOLE_GAP := Vector2(-0.004, 0.008) # m, of a sole over the deck against the riding stance
const PUSH_FOOT_TIME := 0.13 # s
const PEAK_PITCH := Vector2(35.0, 43.0) # degrees
const PEAK_PITCH_TIME := 0.08 # s
const TAIL_CLEARANCE := 0.012 # m, from standing still; the street falls away under a fast board
const TAIL_CLEARANCE_DOWNHILL := 0.07 # m
const GROUND_TOLERANCE := 0.005 # m
const LEVEL := 1.0 # degrees
const FOLDED_KNEES := 95.0 # degrees
const FOLDED_HIPS := 0.3 # m, lower than in the riding stance
const FOOT_SLIDE := 0.1 # m, along the deck
const LANDED_LEVEL := 2.5 # degrees, of the board against the ground it lands on
const ABSORBED_HIPS := 0.3 # m, lower than in the riding stance
const CROUCH_STEPS := 40 # longer than a cross-fade into the crouched riding stance and the start of its loop
const LANDING_STEPS := 12 # in which the knees take the landing
const TOUCHDOWN_PACE := Vector2(0.5, 1.35) # fall of the hips in the step of the touchdown against the one before
const LARGEST_MOVE := 0.14 # m per step, of any bone in the board's space
const LARGEST_MOVE_FROM_PUSH := 0.2 # m per step, as the pushing foot and the arms come back in 0.1 s

var trace := false
var deck: MeshInstance3D
var deck_standing: Transform3D # in the board's space
var soles := {} # side -> vertices, each a list of [bone, place in the bone's frame, weight]
var stance_heights := {} # side -> height of the sole, m, board space
var wheels: Array[MeshInstance3D] = []
var tips := [] # of the deck: a list of vertices at each end


func run_checks() -> void:
	trace = "--trace" in OS.get_cmdline_user_args()
	await check_flat()
	await check_street()
	await check_push()
	await check_tuck()
	await check_fakie()
	await check_half_turn()
	await check_again()
	await check_ledge()
	await check_box()
	await check_rail()
	await check_crash()
	await check_reset()


func check_flat() -> void:
	print("== on the flat")
	await ride(0.0, 60)
	await run(60)
	await check_jump(await jump())


func check_street() -> void:
	print("== down a street of %.0f deg" % STREET_SLOPE)
	await ride(STREET_SLOPE, 0)
	await run(150)
	await check_jump(await jump(), {"tail": TAIL_CLEARANCE_DOWNHILL})


func check_push() -> void:
	print("== out of a push, with the foot on the ground")
	await ride(0.0, 0)
	Input.action_press("Forward")
	while board.get("PushProgress") < 0.45:
		await physics_frame
	Input.action_release("Forward")
	await check_jump(await jump(), {"foot_back": "Right", "move": LARGEST_MOVE_FROM_PUSH})


func check_tuck() -> void:
	print("== out of the tuck and back into it")
	await ride(STREET_SLOPE, 0)
	Input.action_press("Forward")
	await run(120)
	await check_jump(await jump(), {"tail": TAIL_CLEARANCE_DOWNHILL, "tucks": true})


func check_fakie() -> void:
	print("== rolling backward")
	await ride(0.0, 60)
	await run(60)
	await jump(turn_around)
	await check_jump(await jump())


func check_half_turn() -> void:
	print("== with half a turn")
	await ride(STREET_SLOPE, 0)
	await run(120)
	await check_jump(await jump(turn_around), {"tail": TAIL_CLEARANCE_DOWNHILL})


func check_again() -> void:
	print("== again, while the rider still takes the last landing")
	await ride(0.0, 60)
	await run(60)
	await jump(Callable(), 5)
	await check_jump(await jump())


func check_ledge() -> void:
	# So fast that the truck rays do not see the ground before the touchdown.
	print("== from a ledge, 4 m down onto the street")
	await ride(STREET_SLOPE, 0, 4.0, 12.0)
	while board.global_position.z < 10.0:
		await physics_frame
	await check_jump(await jump(), {"tail": TAIL_CLEARANCE_DOWNHILL})


func check_box() -> void:
	print("== onto a box, 0.6 m up")
	await ride(0.0, 60)
	add_box(Vector3(4.0, 0.6, 20.0), Transform3D(Basis.IDENTITY, Vector3(0.0, 0.3, 18.0)))
	while board.global_position.z < 7.0:
		await physics_frame
	await check_jump(await jump())


func check_rail() -> void:
	print("== onto a rail down the street, and off it")
	await ride(STREET_SLOPE, 0)
	var tilt := Basis(Vector3.RIGHT, deg_to_rad(STREET_SLOPE))
	var rail := add_box(Vector3(0.2, 0.5, 60.0), Transform3D(tilt, tilt * Vector3(0.0, 0.25, 60.0)))
	rail.add_to_group("Grindable")
	var path := Path3D.new()
	path.curve = Curve3D.new()
	path.curve.add_point(Vector3(0.0, 0.25, -30.0))
	path.curve.add_point(Vector3(0.0, 0.25, 30.0))
	rail.add_child(path)
	board.set("GrindBalanceNoiseDeg", 0.0)
	while board.global_position.z < 25.0:
		await physics_frame
	var rows: Array = await jump()
	check("on the rail: grinding %s, %.1f deg off it" % [board.get("IsGrinding"), rows[-1].body], board.get("IsGrinding") and rows[-1].body < LEVEL)
	await check_jump(rows, {"tail": TAIL_CLEARANCE_DOWNHILL})

	var before := board.global_position
	rows = await jump(Callable(), 20)
	var highest := 0.0
	for row in rows:
		highest = maxf(highest, (row.place - before).dot(tilt.y))
	check("off it: %.2f m up from the rail" % highest, highest > 0.4)
	await check_jump(rows, {"tail": TAIL_CLEARANCE_DOWNHILL, "stands": false})


func check_crash() -> void:
	print("== into a wall in the pop")
	await ride(STREET_SLOPE, 0)
	var tilt := Basis(Vector3.RIGHT, deg_to_rad(STREET_SLOPE))
	add_box(Vector3(20.0, 6.0, 1.0), Transform3D(Basis.IDENTITY, tilt * Vector3(0.0, 0.0, 30.0)))
	while board.global_position.z < 26.6:
		await physics_frame
	Input.action_press("Jump")
	var pitch := 0.0
	for i in 60:
		await physics_frame
		if board.get("IsCrashed"):
			break
		pitch = rad_to_deg(board.get("ShownDeckPitch"))
	Input.action_release("Jump")
	check("crash %s with the board pitched by %.0f deg" % [board.get("IsCrashed"), pitch], board.get("IsCrashed") and pitch > 15.0)
	await run(10)
	check("without the rider it is level again: %.1f deg" % rad_to_deg(board.get("ShownDeckPitch")), is_zero_approx(board.get("ShownDeckPitch")))
	board.call("Respawn")
	await run(15)
	await check_standing()


func check_reset() -> void:
	print("== reset in the pop")
	await ride(0.0, 60)
	Input.action_press("Jump")
	await run(6)
	Input.action_release("Jump")
	var pitch := rad_to_deg(board.get("ShownDeckPitch"))
	board.call("Respawn")
	await run(2)
	check("board pitched by %.0f deg before and %.1f deg after it" % [pitch, rad_to_deg(board.get("ShownDeckPitch"))], pitch > PEAK_PITCH.x and is_zero_approx(board.get("ShownDeckPitch")))
	await check_standing()


## Starts a ride, pushes for a number of steps and reads the model.
func ride(slope_deg: float, push_steps: int, ledge_height := 0.0, ledge_length := 0.0) -> void:
	await start(slope_deg, ledge_height, ledge_length)
	read_model()
	if push_steps > 0:
		Input.action_press("Forward")
		await run(push_steps)
		Input.action_release("Forward")


## Jumps, calls `each_step` with the number of the step, and returns the measured steps, from the pop to
## `after` steps after the touchdown.
func jump(each_step := Callable(), after := STAND_STEPS) -> Array:
	var rows := []
	var landed := -1
	Input.action_press("Jump")
	while (landed < 0 or rows.size() <= landed + after) and rows.size() < 300 and not board.get("IsCrashed"):
		var last := shown.duplicate()
		var from := board.global_position
		await physics_frame
		Input.action_release("Jump")
		if rows.is_empty() and player.assigned_animation != "Ollie":
			continue
		rows.append(measure(last, from))
		if each_step.is_valid():
			each_step.call(rows.size())
		if landed < 0 and not rows[-1].air:
			landed = rows.size() - 1
	return rows


## Turns the board by about half a turn in the air.
func turn_around(step: int) -> void:
	var turned := absf(wrapf(float(board.get("BoardYaw")) - float(board.get("TravelYaw")), -PI, PI))
	if step == 1:
		Input.action_press("SpeedRotate")
		Input.action_press("Right")
	elif turned > PI - 0.08 or board.get("Grounded"):
		Input.action_release("SpeedRotate")
		Input.action_release("Right")


## What the last step shows.
func measure(last: Array[Transform3D], from: Vector3) -> Dictionary:
	var sign_ahead := 1.0 if not rolls_backward() else -1.0 # of the nose along the travel
	var now := board.global_transform.affine_inverse() * deck.global_transform
	var to_level := deck_standing * now.affine_inverse()
	var row := {
		"place": board.global_position,
		"air": not board.is_on_floor() and not board.get("IsGrinding"),
		"clip": player.assigned_animation,
		"at": player.current_animation_position if player.current_animation else -1.0,
		"left_at": player.current_animation_length - player.current_animation_position if player.current_animation else 0.0,
		"pitch": sign_ahead * rad_to_deg(board.get("ShownDeckPitch")),
		"moved": farthest_apart(last, shown),
		"moved_bone": skeleton.get_bone_name(farthest_bone(last, shown)),
		"knees": INF,
	}
	for side in ["Left", "Right"]:
		row[side] = sole_height(side, to_level) - stance_heights[side]
		# Along the deck toward the nose, against the riding stance.
		row[side + "Slide"] = place(side + "ToeBase", standing).z - (to_level * place(side + "ToeBase", shown)).z
		var knee := place(side + "Leg", shown)
		row.knees = minf(row.knees, rad_to_deg((knee - place(side + "UpLeg", shown)).angle_to(place(side + "Foot", shown) - knee)))
	row.hips = place("Hips", shown).y - place("Hips", standing).y
	row.hips_step = (board.global_transform * place("Hips", shown) - from).y - place("Hips", last).y

	var normal := Vector3.UP
	var ends: Array[float] = [] # height of the tail and the nose above the ground
	row.low = INF
	for i in 2:
		var middle := wheels[i].global_transform * wheels[i].mesh.get_aabb().get_center()
		var ground := ground_below(middle)
		if ground.is_empty():
			ends.append(INF)
			continue
		normal = ground.normal
		var radius: float = 0.5 * wheels[i].mesh.get_aabb().get_shortest_axis_size() * wheels[i].global_basis.get_scale().x
		var end := INF
		for vertex: Vector3 in tips[i]:
			end = minf(end, (deck.global_transform * vertex - ground.position).dot(normal))
		ends.append(end)
		row.low = minf(row.low, minf(end, (middle - ground.position).dot(normal) - radius))
	row.trailing = ends[0] if sign_ahead > 0.0 else ends[1]
	row.body = rad_to_deg(board.global_basis.y.angle_to(normal))
	return row


func check_jump(rows: Array, options := {}) -> void:
	var landed := 0
	while landed < rows.size() and rows[landed].air:
		landed += 1
	if trace:
		print_rows(rows)
	if landed >= rows.size():
		check("lands", false)
		return

	var flight: Array = rows.slice(0, landed)
	var steepest := largest(flight, "pitch")
	var steepest_at := STEP * (flight.find(steepest) + 1)
	var trailing: float = flight.slice(0, 5).map(func(row: Dictionary) -> float: return row.trailing).min()
	check("popped: the trailing end %.0f mm above the ground, the leading end up by %.1f deg after %.3f s" % [1000.0 * trailing, steepest.pitch, steepest_at],
		absf(trailing) < options.get("tail", TAIL_CLEARANCE) and steepest.pitch > PEAK_PITCH.x and steepest.pitch < PEAK_PITCH.y and steepest_at < PEAK_PITCH_TIME)

	for side: String in ["Left", "Right"]:
		var first := 0 if options.get("foot_back", "") != side else roundi(PUSH_FOOT_TIME / STEP)
		var gaps := rows.slice(first).map(func(row: Dictionary) -> float: return row[side])
		check("%s sole on the deck%s: %.1f to %.1f mm" % [side.to_lower(), " from %.2f s on" % (first * STEP) if first > 0 else "", 1000.0 * gaps.min(), 1000.0 * gaps.max()],
			gaps.min() > SOLE_GAP.x and gaps.max() < SOLE_GAP.y)

	var low: float = rows.map(func(row: Dictionary) -> float: return row.low).min()
	check("lowest point of the board %.1f mm above the ground" % (1000.0 * low), low > -GROUND_TOLERANCE)
	var tucked := player.get_animation("Ollie").get_marker_time("tucked")
	var folded: Dictionary = flight.filter(func(row: Dictionary) -> bool: return row.at > tucked)[0]
	check("level again after %.2f s: pitch %.1f deg, knees bent by %.0f deg, hips %.2f m lower over the deck than riding" % [
		STEP * (flight.find(folded) + 1), folded.pitch, folded.knees, -folded.hips],
		absf(folded.pitch) < LEVEL and folded.knees > FOLDED_KNEES and folded.hips < -FOLDED_HIPS)
	var slides: Array = [folded.LeftSlide, folded.RightSlide]
	slides.sort()
	check("feet %.2f m toward the tail and %.2f m toward the nose" % [-slides[0], slides[1]], slides[0] < -FOOT_SLIDE and slides[1] > FOOT_SLIDE)

	var last: Dictionary = flight[-1]
	check("touchdown after %.3f s: clip %s with %.3f s left, board %.1f deg off the ground" % [STEP * landed, last.clip, last.left_at, rows[landed].body],
		last.clip == "Ollie" and last.left_at < 1.5 * STEP and rows[landed].body < LANDED_LEVEL)
	var absorbed: float = rows.slice(landed, landed + LANDING_STEPS).map(func(row: Dictionary) -> float: return row.hips).min()
	var pace: float = rows[landed].hips_step / last.hips_step
	check("the knees take the landing: hips %.2f m lower than riding, at the touchdown falling %.2f times as fast as before" % [-absorbed, pace],
		absorbed < -ABSORBED_HIPS and pace > TOUCHDOWN_PACE.x and pace < TOUCHDOWN_PACE.y)
	if options.get("tucks", false):
		var highest: float = rows.slice(landed + LANDING_STEPS).map(func(row: Dictionary) -> float: return row.hips).max()
		check("tucks again: clip %s, stance %d, hips at least %.2f m lower than riding on the way" % [rows[-1].clip, board.get("Stance"), -highest],
			rows[-1].clip == "Tuck" and board.get("Stance") == TUCKED and highest < -ABSORBED_HIPS)
	elif options.get("stands", true):
		await check_standing()

	var fastest := largest(rows, "moved")
	check("no bone moves more than %.3f m in a step, %s at %.3f s" % [fastest.moved, fastest.moved_bone, STEP * (rows.find(fastest) + 1)],
		fastest.moved < options.get("move", LARGEST_MOVE))


## The step with the largest value.
func largest(rows: Array, value: String) -> Dictionary:
	return rows.reduce(func(best: Dictionary, row: Dictionary) -> Dictionary: return row if row[value] > best[value] else best)


## Back in the riding stance: as before the jump, or crouched when the board is fast and not on a rail.
func check_standing() -> void:
	if float(board.get("Speed")) > float(board.get("CruiseSpeed")) and not board.get("IsGrinding"):
		await run(CROUCH_STEPS)
		check_cruising()
		return
	var away := farthest_apart(shown, standing)
	if rolls_backward():
		# Turned around: only the feet are in the same places.
		away = maxf(place("LeftToeBase", shown).distance_to(place("LeftToeBase", standing)), place("RightToeBase", shown).distance_to(place("RightToeBase", standing)))
	check("the rider stands as before: clip %s, at most %.4f m away" % [player.assigned_animation, away], player.assigned_animation == "Ride" and away < 0.001)


func print_rows(rows: Array) -> void:
	for i in rows.size():
		var row: Dictionary = rows[i]
		print("   %.3f s %s %-5s %.3f | pitch %5.1f body %4.1f low %6.1f mm | soles %5.1f %5.1f mm | slides %.3f %.3f | knees %3.0f hips %.3f step %.3f | moved %.3f %s" % [
			STEP * (i + 1), "air" if row.air else "   ", row.clip, row.at, row.pitch, row.body, 1000.0 * row.low, 1000.0 * row.Left, 1000.0 * row.Right,
			row.LeftSlide, row.RightSlide, row.knees, row.hips, row.hips_step, row.moved, row.moved_bone])


## Reads the wheels, the ends of the deck and the soles of the rider in the riding stance.
func read_model() -> void:
	deck = board.get_node("skateboard_deck/Deck")
	deck_standing = board.global_transform.affine_inverse() * deck.global_transform
	wheels = [board.get_node("skateboard_deck/Wheels1"), board.get_node("skateboard_deck/Wheels2")]
	tips = [[], []]
	var vertices := PackedVector3Array()
	for surface in deck.mesh.get_surface_count():
		vertices.append_array(deck.mesh.surface_get_arrays(surface)[Mesh.ARRAY_VERTEX])
	for vertex in vertices:
		var along := (deck_standing * vertex).z
		if absf(along) > 0.36:
			tips[0 if along > 0.0 else 1].append(vertex)

	var mesh := board.find_children("*", "MeshInstance3D", true, false).filter(
		func(node: Node) -> bool: return (node as MeshInstance3D).skin != null)[0] as MeshInstance3D
	var bones: Array[int] = []
	for bind in mesh.skin.get_bind_count():
		var bone_name := mesh.skin.get_bind_name(bind)
		bones.append(skeleton.find_bone(bone_name) if bone_name else mesh.skin.get_bind_bone(bind))
	for side in ["Left", "Right"]:
		soles[side] = read_sole(mesh, bones, [skeleton.find_bone(side + "Foot"), skeleton.find_bone(side + "ToeBase")])
		stance_heights[side] = sole_height(side, Transform3D.IDENTITY)


## Vertices that the bones of a foot carry and that are within 3 cm of the lowest one.
func read_sole(instance: MeshInstance3D, bones: Array[int], foot_bones: Array) -> Array:
	var foot := []
	for surface in instance.mesh.get_surface_count():
		var arrays := instance.mesh.surface_get_arrays(surface)
		var vertices: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
		var binds: PackedInt32Array = arrays[Mesh.ARRAY_BONES]
		var weights: PackedFloat32Array = arrays[Mesh.ARRAY_WEIGHTS]
		var per_vertex := binds.size() / vertices.size()
		for i in vertices.size():
			var influences := []
			var strongest := i * per_vertex
			for j in range(i * per_vertex, (i + 1) * per_vertex):
				if weights[j] > weights[strongest]:
					strongest = j
				if weights[j] > 0.0:
					influences.append([bones[binds[j]], instance.skin.get_bind_pose(binds[j]) * vertices[i], weights[j]])
			if bones[binds[strongest]] in foot_bones:
				foot.append(influences)
	var lowest: float = foot.map(func(vertex: Array) -> float: return skinned(vertex).y).min()
	return foot.filter(func(vertex: Array) -> bool: return skinned(vertex).y < lowest + 0.03)


## Lowest point of a sole as drawn, after moving it with `motion`, m, in the board's space.
func sole_height(side: String, motion: Transform3D) -> float:
	var lowest := INF
	for vertex: Array in soles[side]:
		lowest = minf(lowest, (motion * skinned(vertex)).y)
	return lowest


func skinned(vertex: Array) -> Vector3:
	var at := Vector3.ZERO
	for influence: Array in vertex:
		at += influence[2] * (shown[influence[0]] * influence[1])
	return at

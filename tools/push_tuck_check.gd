extends SceneTree

## Headless check of the forward input in BoardController.tscn: pushes, the tuck and the clips the
## rider shows for them. The motion model alone is tested in tests/BoardPhysics.Tests.
##
## Rides on a plane with scripted input and the board overrides of level.tscn, and checks that:
## - on the flat, held Forward pushes the board, each push adding its speed only while the foot is on
##   the ground, and tucks from PushMaxSpeed on;
## - the Push clip keeps step with the pushes, the right foot goes down to the ground in them and
##   stays there when the deck tilts, and the left foot stays on the deck;
## - a tap of Forward gives one push, after which the rider stands as before;
## - downhill the rider tucks at once, gets faster than without the input and turns less;
## - releasing Forward, a jump and a powerslide end the tuck or its clip, and it starts again after
##   them, without a jump in the rider's pose;
## - a wall that stops the board also stops the pushes, so that holding Forward does not end in a
##   crash, and the rider pushes on after turning away from it;
## - after a crash from the tuck and a respawn the rider stands as before.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/push_tuck_check.gd
## Exits with code 1 if a check fails.

const BOARD_SCENE := "res://assets/Scenes/BoardController.tscn"
const TIMEOUT := 12000 # steps, for all checks together

const RIDING := 0 # RiderStance
const PUSHING := 1
const TUCKED := 2

const STREET_SLOPE := 17.0 # degrees, as in level.tscn
const STROKE_START := 0.3 # share of a push, as in SkateboardMotion
const STROKE_END := 0.65
const STEP := 1.0 / 60.0 # s
const BLEND_STEPS := 15 # longer than the cross-fade between two clips
const STAND_UP_STEPS := 40 # longer than the Tuck clip played backward and a cross-fade
const POSE_TOLERANCE := 0.001 # m
const LARGEST_MOVE := 0.12 # m per step, of any bone; the hands move the fastest, going down into the tuck
const DECK_FOOT_TOLERANCE := 0.005 # m
const GROUND_FOOT_DROP := Vector2(0.055, 0.095) # m, the ball of the foot below its place on the deck, which is 0.066 m high

var failures := 0
var steps := 0
var stage: Node3D
var board: CharacterBody3D
var player: AnimationPlayer
var skeleton: Skeleton3D
var shown: Array[Vector3] = [] # bone positions as drawn, after the leg IK, in the board's space
var standing: Array[Vector3] = [] # the same in the riding stance


func _initialize() -> void:
	await physics_frame
	await check_pushes()
	await check_steered_push()
	await check_tap()
	await check_tuck()
	await check_moves()
	await check_wall()
	await check_crash()
	print("%s: %d failed checks" % ["FAIL" if failures > 0 else "PASS", failures])
	quit(1 if failures > 0 else 0)


func _physics_process(_delta: float) -> bool:
	steps += 1
	if steps > TIMEOUT:
		print("FAIL: not finished after %d steps" % TIMEOUT)
		quit(1)
	return false


func check_pushes() -> void:
	print("== Forward held on the flat")
	await start(0.0)
	Input.action_press("Forward")
	var limit: float = board.get("PushMaxSpeed")
	var starts: Array[float] = [] # speed at the start of each push
	var progress := 1.0
	var speed := 0.0
	var gain_outside := 0.0
	var clip_error := 0.0
	var lowest := INF
	var highest := -INF
	var left_moves := 0.0
	var stance := PUSHING
	for i in 1200:
		await physics_frame
		stance = board.get("Stance")
		if stance != PUSHING:
			break
		var before := progress
		progress = board.get("PushProgress")
		if progress < before:
			starts.append(speed)
		if progress < STROKE_START or before > STROKE_END:
			gain_outside = maxf(gain_outside, float(board.get("Speed")) - speed)
		speed = board.get("Speed")
		if starts.size() > 1:
			# From the second push on, when the clip is no longer blended with the riding stance.
			var clip_progress := player.current_animation_position / player.current_animation_length
			clip_error = maxf(clip_error, absf(wrapf(clip_progress - progress, -0.5, 0.5)))
			if progress > STROKE_START and progress < STROKE_END:
				lowest = minf(lowest, foot_drop("Right"))
				highest = maxf(highest, foot_drop("Right"))
			left_moves = maxf(left_moves, absf(foot_drop("Left")))
	starts.append(speed)
	check("%d pushes, starting at %s m/s" % [starts.size() - 1, starts.map(func(v: float) -> String: return "%.2f" % v)],
		starts.size() > 4 and starts[-2] < limit)
	check("tuck from %.2f m/s on, in one step after the last push" % speed, stance == TUCKED and speed >= limit)
	var smallest := INF
	var largest := 0.0
	for i in range(1, starts.size()):
		smallest = minf(smallest, starts[i] - starts[i - 1])
		largest = maxf(largest, starts[i] - starts[i - 1])
	check("each push adds %.2f to %.2f m/s (set %.2f, less the air drag)" % [smallest, largest, board.get("PushSpeedGain")],
		largest <= float(board.get("PushSpeedGain")) + 0.001 and smallest > 0.85 * float(board.get("PushSpeedGain")))
	check("no speed is gained while the foot is off the ground: %.4f m/s" % gain_outside, gain_outside < 0.0005)
	check("the Push clip is at most %.3f of a push away from the pushes" % clip_error, clip_error < 2.0 * STEP / float(board.get("PushDuration")))
	check("pushing foot %.3f to %.3f m lower than on the deck while it drives the board" % [lowest, highest],
		lowest > GROUND_FOOT_DROP.x and highest < GROUND_FOOT_DROP.y)
	check("standing foot moves %.4f m up or down" % left_moves, left_moves < DECK_FOOT_TOLERANCE)

	var reached: float = await run(300)
	check("tucked 5 s later at %.2f m/s, clip %s" % [reached, player.assigned_animation],
		board.get("Stance") == TUCKED and reached > speed + 2.0 and player.assigned_animation == "Tuck")


func check_steered_push() -> void:
	print("== Forward and Right held on the flat")
	await start(0.0)
	Input.action_press("Forward")
	Input.action_press("Right")
	var lowest := INF
	var highest := -INF
	var tilt := 0.0
	for i in 170:
		await physics_frame
		var progress: float = board.get("PushProgress")
		if i > 60 and progress > STROKE_START and progress < STROKE_END:
			lowest = minf(lowest, foot_drop("Right"))
			highest = maxf(highest, foot_drop("Right"))
			tilt = maxf(tilt, rad_to_deg(board.get("ShownDeckTilt")))
	check("deck tilted by up to %.1f deg, pushing foot %.3f to %.3f m lower than on the level deck" % [tilt, lowest, highest],
		tilt > 5.0 and lowest > GROUND_FOOT_DROP.x and highest < GROUND_FOOT_DROP.y)


func check_tap() -> void:
	print("== Forward tapped on the flat")
	await start(0.0)
	Input.action_press("Forward")
	await run(3)
	Input.action_release("Forward")
	await run(20)
	check("the push goes on: stance %d at %.2f of the push" % [board.get("Stance"), board.get("PushProgress")], board.get("Stance") == PUSHING)
	var speed: float = await run(60)
	check("one push: %.2f m/s, stance %d" % [speed, board.get("Stance")],
		board.get("Stance") == RIDING and absf(speed - float(board.get("PushSpeedGain"))) < 0.05)
	await run(BLEND_STEPS)
	check_standing()


func check_tuck() -> void:
	print("== downhill, %.0f deg" % STREET_SLOPE)
	var speeds: Array[float] = []
	var turns: Array[float] = []
	var lowered := 0.0
	for forward: bool in [false, true]:
		await start(STREET_SLOPE)
		if forward:
			Input.action_press("Forward")
		var stances := {}
		for i in 600:
			await physics_frame
			stances[board.get("Stance")] = true
		speeds.append(board.get("Speed"))
		if forward:
			check("Forward from a standstill gives the tuck and no push", stances.keys() == [TUCKED])
			lowered = bone_height("Head", standing) - bone_height("Head", shown)

		# Both turn from the same speed.
		await start(STREET_SLOPE)
		if forward:
			Input.action_press("Forward")
		while float(board.get("Speed")) < 10.0:
			await physics_frame
		var yaw: float = board.get("TravelYaw")
		Input.action_press("Right")
		await run(60)
		Input.action_release("Right")
		turns.append(absf(rad_to_deg(wrapf(float(board.get("TravelYaw")) - yaw, -PI, PI))))
	check("after 10 s %.1f m/s, without Forward %.1f m/s" % [speeds[1], speeds[0]], speeds[1] > 1.2 * speeds[0])
	check("full steering for 1 s from 10 m/s turns the board by %.1f deg, without Forward by %.1f deg" % [turns[1], turns[0]],
		turns[1] > 0.4 * turns[0] and turns[1] < 0.9 * turns[0])
	check("the head is %.2f m lower in the tuck" % lowered, lowered > 0.3)


func check_moves() -> void:
	print("== out of the tuck and back")
	await start(STREET_SLOPE)
	Input.action_press("Forward")
	await run(120)
	Input.action_release("Forward")
	await run(2)
	check("released: stance %d, clip %s backward" % [board.get("Stance"), player.assigned_animation],
		board.get("Stance") == RIDING and player.assigned_animation == "Tuck" and player.get_playing_speed() < 0.0)
	await run(STAND_UP_STEPS)
	check_standing()

	Input.action_press("Forward")
	var moved: float = await largest_move(STAND_UP_STEPS)
	Input.action_release("Forward")
	moved = maxf(moved, await largest_move(6))
	Input.action_press("Forward")
	moved = maxf(moved, await largest_move(STAND_UP_STEPS))
	check("pressed, released for 0.1 s and pressed again: stance %d, no bone moves more than %.3f m in a step" % [board.get("Stance"), moved],
		board.get("Stance") == TUCKED and moved < LARGEST_MOVE)

	press_once("Jump")
	await run(3)
	check("jump: clip %s, in the air %s, stance %d" % [player.assigned_animation, not board.get("Grounded"), board.get("Stance")],
		player.assigned_animation == "Ollie" and not board.get("Grounded") and board.get("Stance") == TUCKED)
	while not board.get("Grounded"):
		await physics_frame
	await run(2)
	check("landed: clip %s, stance %d" % [player.assigned_animation, board.get("Stance")],
		player.assigned_animation == "Tuck" and board.get("Stance") == TUCKED)

	await run(STAND_UP_STEPS)
	Input.action_press("Right")
	Input.action_press("SpeedRotate")
	await run(5)
	check("powerslide: sliding %s, stance %d" % [board.get("IsSliding"), board.get("Stance")], board.get("IsSliding") and board.get("Stance") == RIDING)
	Input.action_release("Right")
	Input.action_release("SpeedRotate")
	await run(60)
	check("after it: sliding %s, stance %d, clip %s" % [board.get("IsSliding"), board.get("Stance"), player.assigned_animation],
		not board.get("IsSliding") and board.get("Stance") == TUCKED and player.assigned_animation == "Tuck")


func check_wall() -> void:
	print("== wall in the way on the flat")
	await start(0.0)
	add_box(Vector3(20.0, 4.0, 1.0), Transform3D(Basis.IDENTITY, Vector3(0.0, 2.0, 4.5)))
	Input.action_press("Forward")
	var fastest := 0.0
	var crashed := false
	for i in 900:
		await physics_frame
		fastest = maxf(fastest, board.get("Speed"))
		crashed = crashed or board.get("IsCrashed")
	var stopped_at := board.global_position
	check("Forward held for 15 s, stopped after %.1f m: crash %s, at most %.2f m/s in the motion model, stance %d" % [
		stopped_at.z, crashed, fastest, board.get("Stance")],
		not crashed and stopped_at.z < 4.0 and board.velocity.length() < 0.1 and fastest < 4.0 and board.get("Stance") == RIDING)
	Input.action_press("Right")
	await run(90)
	Input.action_release("Right")
	await run(120)
	check("%.1f m away 3.5 s after turning, stance %d, crash %s" % [
		board.global_position.distance_to(stopped_at), board.get("Stance"), board.get("IsCrashed")],
		board.global_position.distance_to(stopped_at) > 3.0 and board.get("Stance") != RIDING and not board.get("IsCrashed"))


func check_crash() -> void:
	print("== crash from the tuck")
	await start(STREET_SLOPE)
	var tilt := Basis(Vector3.RIGHT, deg_to_rad(STREET_SLOPE))
	add_box(Vector3(20.0, 4.0, 1.0), Transform3D(Basis.IDENTITY, tilt * Vector3(0.0, 0.0, 40.0) + Vector3(0.0, 1.0, 0.5)))
	Input.action_press("Forward")
	var stance := RIDING
	var speed := 0.0
	while not board.get("IsCrashed"):
		stance = board.get("Stance")
		speed = board.get("Speed")
		await physics_frame
	var ragdoll := board.get_node("RiderRagdoll")
	check("crash at %.1f m/s in stance %d; ragdoll %s, stance %d after it" % [speed, stance, ragdoll.get("Active"), board.get("Stance")],
		stance == TUCKED and ragdoll.get("Active") and board.get("Stance") == RIDING)
	await run(30)
	check("Forward does nothing during the fall: stance %d" % board.get("Stance"), board.get("Stance") == RIDING)
	Input.action_release("Forward")
	board.call("Respawn")
	await run(BLEND_STEPS)
	check("respawned: crashed %s, ragdoll %s, clip %s" % [board.get("IsCrashed"), ragdoll.get("Active"), player.assigned_animation],
		not board.get("IsCrashed") and not ragdoll.get("Active"))
	check_standing()


## A new board at rest on a plane that descends toward +Z, in the riding stance.
func start(slope_deg: float) -> void:
	for action in ["Forward", "Left", "Right", "SpeedRotate"]:
		Input.action_release(action)
	if stage != null:
		stage.queue_free()
		await physics_frame
	stage = Node3D.new()
	root.add_child(stage)
	var tilt := Basis(Vector3.RIGHT, deg_to_rad(slope_deg))
	add_box(Vector3(400.0, 1.0, 1000.0), Transform3D(tilt, tilt * Vector3(0.0, -0.5, 450.0)))
	var respawn := Marker3D.new()
	respawn.add_to_group("Respawn")
	respawn.position = Vector3(0.0, 0.11, 0.0)
	stage.add_child(respawn)

	board = (load(BOARD_SCENE) as PackedScene).instantiate() as CharacterBody3D
	board.set("floor_stop_on_slope", false)
	board.set("SlideYawAngleDeg", 90.0)
	board.set("RollingResistance", 0.0)
	board.position = respawn.position
	stage.add_child(board)
	# It would pause the tree for its replay after the fall.
	board.get_node("CrashReplay").process_mode = Node.PROCESS_MODE_DISABLED
	player = board.get_node("Rider/RiderAnimationPlayer") as AnimationPlayer
	skeleton = board.find_children("*", "Skeleton3D", true, false)[0] as Skeleton3D
	board.find_child("RiderLegIK", true, false).connect("modification_processed", _on_pose_shown)
	while not board.get("Grounded") or shown.is_empty():
		await physics_frame
	await run(5)
	standing = shown.duplicate()


## Runs some physics steps and returns the speed after them.
func run(count: int) -> float:
	for i in count:
		await physics_frame
	return board.get("Speed")


## Runs some physics steps and returns the farthest any bone moves in one of them, in the board's space.
func largest_move(count: int) -> float:
	var largest := 0.0
	for i in count:
		var before := shown.duplicate()
		await physics_frame
		for bone in shown.size():
			largest = maxf(largest, shown[bone].distance_to(before[bone]))
	return largest


func press_once(action: String) -> void:
	Input.action_press(action)
	await physics_frame
	await physics_frame
	Input.action_release(action)


func add_box(size: Vector3, at: Transform3D) -> void:
	var body := StaticBody3D.new()
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = size
	shape.shape = box
	body.add_child(shape)
	body.transform = at
	stage.add_child(body)


func _on_pose_shown() -> void:
	var to_board := board.global_transform.affine_inverse() * skeleton.global_transform
	shown.clear()
	for bone in skeleton.get_bone_count():
		shown.append(to_board * skeleton.get_bone_global_pose(bone).origin)


func bone_height(bone: String, pose: Array[Vector3]) -> float:
	return pose[skeleton.find_bone(bone)].y


## How far the ball of a foot is below its place in the riding stance, m.
func foot_drop(side: String) -> float:
	return bone_height(side + "ToeBase", standing) - bone_height(side + "ToeBase", shown)


func check_standing() -> void:
	var largest := 0.0
	for bone in shown.size():
		largest = maxf(largest, shown[bone].distance_to(standing[bone]))
	check("the rider stands as before: clip %s, bones at most %.5f m away" % [player.assigned_animation, largest],
		player.assigned_animation == "Ride" and largest < POSE_TOLERANCE)


func check(text: String, ok: bool) -> void:
	print("   %s %s" % ["ok  " if ok else "FAIL", text])
	if not ok:
		failures += 1

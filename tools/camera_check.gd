extends "res://tools/ride_check.gd"

## Headless check of how the chase camera shows speed in BoardController.tscn (CameraController,
## SpeedBlur): by a blur of the edges of the view, not by shake.
##
## Rides down a plane with scripted input and the board overrides of level.tscn, and checks that:
## - in the tuck the view holds still, although the speed wobble is at its strongest, and turns
##   smoothly when the wheels skid;
## - outside the tuck it still shakes in a skid, and it leans into a turn;
## - the edges of the view are sharp up to CameraController.BlurStartSpeed, blurred more the faster the
##   board is from there on, and most from CameraController.BlurFullSpeed on;
## - the view stays sharp around the board and the point toward which it moves;
## - the blur lies below the HUD and takes no mouse input;
## - it ends within a second of a crash, and is off in the replay and after Reset.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/camera_check.gd
## Exits with code 1 if a check fails.

const FAST := 30.0 # m/s, in the tuck; the wobble of the street setup is at its strongest from 26 m/s on
const SETTLE_STEPS := 240 # until the camera has caught up with a new speed
const MIN_SKIDS := 20 # of 60 frames
const STILL := 0.05 # degrees from one frame to the next
const SMOOTH := 0.1 # degrees, by which that changes from one frame to the next
const SHAKEN := 0.3 # the same, at least, in a shake
const LEAN := Vector2(2.0, 8.0) # degrees, in a turn at the grip limit
const BLUR_TOLERANCE := 0.02
const FOCUS_TOLERANCE := 0.01 # of the size of the view
const WALL_AT := 220.0 # m down the slope
const RIDE_TIMEOUT := 1200 # steps
const FALL_TIMEOUT := 900 # steps, longer than CrashReplay.MaxFallSeconds and the fade
const BLUR_END_STEPS := 60

var controller: Node3D
var camera: Camera3D
var blur: CanvasLayer
var skids := 0 # see watch_view


func run_checks() -> void:
	await check_tuck()
	await check_skid_outside_tuck()
	await check_lean()
	await check_blur()
	await check_crash()


func check_tuck() -> void:
	print("== in the tuck, %.0f m/s" % FAST)
	await start_ride()
	await tuck_at(FAST, SETTLE_STEPS)
	var turns := await watch_view(120, FAST)
	check("the board wobbles as much as it can, and the view turns by at most %.4f degrees in a frame" % largest(turns),
		is_equal_approx(board.get("WobbleIntensity"), 1.0) and largest(turns) < STILL)

	Input.action_press("Right")
	turns = await watch_view(60, FAST)
	check("steering, the wheels skid in %d of 60 frames, and the turn of the view changes by at most %.4f degrees from one to the next" % [skids, largest(changes(turns))],
		skids >= MIN_SKIDS and board.get("Stance") == TUCKED and largest(changes(turns)) < SMOOTH)


func check_skid_outside_tuck() -> void:
	print("== steering at speed, not in the tuck")
	await start_ride()
	await tuck_at(FAST, SETTLE_STEPS)
	Input.action_release("Forward")
	Input.action_press("Right")
	var turns := await watch_view(60)
	check("the wheels skid in %d of 60 frames, and the turn of the view changes by up to %.2f degrees from one to the next" % [skids, largest(changes(turns))],
		skids >= MIN_SKIDS and board.get("Stance") == RIDING and largest(changes(turns)) > SHAKEN)


func check_lean() -> void:
	print("== steering at low speed")
	await start_ride()
	while float(board.get("Speed")) < 7.0:
		await physics_frame
	controller.set("ShakeEnabled", false)
	for action: String in ["Right", "Left"]:
		Input.action_press(action)
		await run(50)
		var lean := rad_to_deg(asin(-camera.global_basis.orthonormalized().x.y))
		var to_turn := lean if action == "Right" else -lean
		check("%s: the view leans %.1f degrees into the turn" % [action, to_turn], to_turn > LEAN.x and to_turn < LEAN.y)
		Input.action_release(action)


func check_blur() -> void:
	print("== blur of the edges")
	await start_ride()
	check("it lies between the 3D view and the HUD, and takes no mouse input", blur.layer < 0 and blur.get("Overlay").mouse_filter == Control.MOUSE_FILTER_IGNORE)
	check("at rest the view is sharp", not blur.visible and blur.get("Strength") == 0.0)
	var from: float = controller.get("BlurStartSpeed")
	var to: float = controller.get("BlurFullSpeed")
	await tuck_at(from - 0.5, SETTLE_STEPS)
	check("at %.1f m/s the view is sharp" % board.get("Speed"), not blur.visible)
	for share: float in [0.25, 0.5, 0.75, 1.0]:
		await tuck_at(lerpf(from, to, share), 120)
		var strength: float = blur.get("Strength")
		check("at %.1f m/s the edges are blurred with strength %.2f" % [board.get("Speed"), strength],
			blur.visible and absf(strength - smoothstep(0.0, 1.0, share)) < BLUR_TOLERANCE)

	var material: ShaderMaterial = blur.get("Overlay").material
	var last := board.global_position
	await tuck_at(to, 1)
	var ahead := on_screen(camera.global_position + board.global_position - last)
	var at_board := on_screen(board.global_position)
	check("the view is sharp from the board at (%.2f, %.2f) to where it moves at (%.2f, %.2f)" % [at_board.x, at_board.y, ahead.x, ahead.y],
		ahead.distance_to(material.get_shader_parameter("ahead")) < FOCUS_TOLERANCE
		and at_board.distance_to(material.get_shader_parameter("board")) < FOCUS_TOLERANCE
		and is_equal_approx(material.get_shader_parameter("strength"), blur.get("Strength")))


func check_crash() -> void:
	print("== crash at speed")
	await start_ride()
	var tilt := Basis(Vector3.RIGHT, deg_to_rad(STREET_SLOPE))
	add_box(Vector3(60.0, 8.0, 1.0), Transform3D(tilt, tilt * Vector3(0.0, 4.0, WALL_AT)))
	var replay := board.get_node("CrashReplay")
	replay.process_mode = Node.PROCESS_MODE_INHERIT
	var speed := 0.0
	var before := 0.0
	for i in RIDE_TIMEOUT:
		if board.get("IsCrashed"):
			break
		speed = board.get("Speed")
		before = blur.get("Strength")
		await tuck_at(FAST, 1)
	var ended := -1
	var fell := 0
	while replay.get("StateName") == "Falling" and fell < FALL_TIMEOUT:
		await physics_frame
		fell += 1
		if ended < 0 and not blur.visible:
			ended = fell
	check("the blur of %.2f at %.1f m/s %s" % [before, speed, "ends %.2f s after the crash" % (ended * STEP) if ended > 0 else "goes on after the crash"],
		speed > FAST - 1.0 and before > 0.5 and ended > 0 and ended <= BLUR_END_STEPS)
	for i in FALL_TIMEOUT:
		if replay.get("StateName") == "Replaying":
			break
		await physics_frame
	await run(30)
	check("the replay, %s, shows a sharp view" % replay.get("StateName"),
		replay.get("StateName") == "Replaying" and replay.get_node("SpectatorCamera").current and not blur.visible)

	replay.call("ResetRun")
	await run(5)
	check("after Reset the view is sharp", camera.current and not board.get("IsCrashed") and not blur.visible and blur.get("Strength") == 0.0)


func start_ride() -> void:
	await start(STREET_SLOPE)
	board.set("AirDensity", 0.0)
	controller = board.get_node("CameraController")
	camera = controller.get("Camera")
	blur = controller.get("Blur")


## Rides in the tuck for some steps, which brings the board to a speed and holds it there.
func tuck_at(speed: float, count: int) -> void:
	Input.action_press("Forward")
	for i in count:
		var needed := (speed - float(board.get("Speed"))) * 6.0 # m/s²
		board.set("TuckAcceleration", clampf(needed - 9.8 * sin(deg_to_rad(STREET_SLOPE)), -8.0, 30.0))
		await physics_frame


## The turn of the view in each frame for some frames, as rotation vectors in degrees; counts the frames
## in which the wheels skid. Holds a speed in the tuck if one is given.
func watch_view(count: int, speed := 0.0) -> Array[Vector3]:
	skids = 0
	var turns: Array[Vector3] = []
	var last := camera.global_basis.orthonormalized()
	for i in count:
		if speed > 0.0:
			await tuck_at(speed, 1)
		else:
			await physics_frame
		skids += int(board.get("IsSkidding"))
		var now := camera.global_basis.orthonormalized()
		turns.append(0.5 * rad_to_deg(1.0) * (last.x.cross(now.x) + last.y.cross(now.y) + last.z.cross(now.z)))
		last = now
	return turns


func changes(turns: Array[Vector3]) -> Array[Vector3]:
	var changed: Array[Vector3] = []
	for i in range(1, turns.size()):
		changed.append(turns[i] - turns[i - 1])
	return changed


func largest(vectors: Array[Vector3]) -> float:
	return vectors.map(func(each: Vector3) -> float: return each.length()).max()


## Where a point is on the screen, from 0 to 1.
func on_screen(point: Vector3) -> Vector2:
	return camera.unproject_position(point) / camera.get_viewport().get_visible_rect().size

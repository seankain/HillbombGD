extends "res://tools/ride_check.gd"

## Headless check of the pause (PauseController, Pause.tscn), of the free camera that the player has in it
## (FreeFlyCamera) and of the debug HUD, with events as the keyboard, the mouse and a joypad send them.
##
## Checks that:
## - in level.tscn the debug HUD is hidden until its key, with Shift or without, shows it, also in a pause;
## - Pause stops everything in the level: no node but the free camera moves, and no bone;
## - the view starts where it is and returns there;
## - a ride is the same with a pause in it as without, step by step: the board, the rider and the view;
## - a key that is let go in the pause has no effect after it;
## - the free camera turns and moves with the actions of the input map, but not with the keys that are still
##   held from the ride, and loses the roll of the chase camera without a jump;
## - the blur of the edges at speed is off in the pause and back after it;
## - a fall waits as well: nothing is recorded and Reset does nothing until the game goes on;
## - Pause does nothing in the fade to the crash replay, and pauses the replay itself;
## - a joypad needs nothing but entries in the input map;
## - the game does not stay paused when the scene goes.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/pause_check.gd
## Exits with code 1 if a check fails.

const LEVEL := "res://assets/Scenes/level.tscn"
const PAUSE := "res://assets/Scenes/Pause.tscn"

const SAME := 1e-5 # m, or the same in the axes of a view
const SAME_ANGLE := 0.01 # degrees
const SAME_SPEED := 0.01 # of the speed
const TURN_AT := 130 # step of the ride at which it turns
const PAUSE_AT := 170
const RIDE_STEPS := 300
const MIN_ROLL := 2.0 # degrees, of the chase camera in the turn
const WALL_AT := 40.0 # m down the slope
const LEVEL_TIMEOUT := 20 # half seconds, until cars and pedestrians are under way in the level
const RIDE_TIMEOUT := 1200 # steps
const FALL_TIMEOUT := 900 # steps, longer than CrashReplay.MaxFallSeconds and the fade

var pause: Node
var pause_hud: CanvasLayer
var free_camera: Camera3D
var chase: Camera3D
var held := {} # the keys that are down


func run_checks() -> void:
	await check_level()
	await check_same_ride()
	await check_key_let_go()
	await check_free_camera()
	await check_joypad()
	await check_blur()
	await check_crash()
	await check_leaving()


func check_level() -> void:
	print("== level.tscn")
	await clear_stage()
	var level := (load(LEVEL) as PackedScene).instantiate() as Node3D
	level.get_node("HillChunks").set("RunSeed", 777)
	stage.add_child(level)
	use(level.get_node("BoardController"), level.get_node("Pause"))
	var debug_hud := level.get_node("DebugUI") as Control
	var speed_text := debug_hud.find_child("VelocityValue", true, false) as Label
	await run(30)

	check("the debug HUD is hidden at the start", not debug_hud.visible)
	await tap(KEY_QUOTELEFT)
	check("its key shows it, with values: velocity %s" % speed_text.text, debug_hud.visible and speed_text.text != "---")
	key(KEY_QUOTELEFT, true)
	await run(1)
	for i in 5:
		key(KEY_QUOTELEFT, true, false, true)
		await run(1)
	key(KEY_QUOTELEFT, false)
	await run(1)
	check("the key hides it again, once however long it is held", not debug_hud.visible)
	await tap(KEY_QUOTELEFT, true)
	check("with Shift, as for a tilde, the key shows it too", debug_hud.visible)
	await tap(KEY_QUOTELEFT, true)

	key(KEY_W, true)
	var running := await under_way(level)
	check("until the pause %s" % summary(running), all_kinds(running))

	key(KEY_ESCAPE, true)
	await run(1)
	var at_pause := places(level)
	var view := chase.global_transform
	var fov := chase.fov
	var replay := board.get_node("CrashReplay")
	var tick: int = replay.get("LastRecordedTick")
	check("Esc pauses the game", paused and pause.get("Paused") and pause_hud.visible)
	check("the free camera starts from the view of the chase camera: %s" % difference(free_camera, chase),
		free_camera.current and same_view(free_camera.global_transform, chase.global_transform) and is_equal_approx(free_camera.fov, chase.fov)
		and free_camera.near == chase.near and free_camera.far == chase.far)
	key(KEY_ESCAPE, false)
	key(KEY_W, false)
	await run(2)

	await tap(KEY_QUOTELEFT)
	check("the debug HUD can be shown in the pause", debug_hud.visible)
	key(KEY_W, true)
	key(KEY_RIGHT, true)
	await run(120)
	key(KEY_RIGHT, false)
	await tap(KEY_QUOTELEFT)
	check("and hidden", not debug_hud.visible)
	await tap(KEY_R)
	await tap(KEY_SPACE)
	var flown := free_camera.global_position.distance_to(chase.global_position)
	var stirred := moved(at_pause, places(level))
	check("the free camera flies %.1f m away while none of %d nodes moves%s" % [flown, at_pause.size(), "" if stirred.is_empty() else ", but %s" % [stirred.slice(0, 5)]],
		flown > 3.0 and stirred.is_empty())
	check("nor does the crash replay record it: %d ticks before and after" % tick, tick > 0 and replay.get("LastRecordedTick") == tick)

	key(KEY_ESCAPE, true)
	await run(1)
	check("Esc goes on with the game, in the view from before the pause",
		not paused and not pause.get("Paused") and not pause_hud.visible and root.get_camera_3d() == chase
		and chase.global_transform == view and chase.fov == fov)
	key(KEY_ESCAPE, false)
	await run(1)
	running = moved(at_pause, places(level))
	check("the board and the view move on in the next step", board in running and chase in running)
	running = await under_way(level)
	check("after it again %s" % summary(running), all_kinds(running))
	release_keys()


func check_same_ride() -> void:
	print("== a ride into a turn, with and without a pause")
	var without := await record_ride(false)
	var with := await record_ride(true)
	var largest := {"board": 0.0, "bones": 0.0, "view": 0.0}
	var zoom := 0.0
	for i in RIDE_STEPS:
		var a: Dictionary = without[i]
		var b: Dictionary = with[i]
		largest["board"] = maxf(largest["board"], apart(a["board"], b["board"]))
		largest["bones"] = maxf(largest["bones"], farthest_apart(a["bones"], b["bones"]))
		largest["view"] = maxf(largest["view"], apart(a["view"], b["view"]))
		zoom = maxf(zoom, absf(a["fov"] - b["fov"]))
	var length: float = without[0]["board"].origin.distance_to(without[-1]["board"].origin)
	check("both take the same way of %.0f m: in %d steps the board is at most %.4f mm, a bone %.4f mm and the view %.4f mm away from where it is in the other" % [
		length, RIDE_STEPS, 1000.0 * largest["board"], 1000.0 * largest["bones"], 1000.0 * largest["view"]],
		length > 20.0 and largest.values().max() < SAME)
	check("and the field of view differs by at most %.4f degrees" % zoom, zoom < SAME)


## The board, the rider and the view after each step of a ride that turns to the right from TURN_AT on.
func record_ride(with_pause: bool) -> Array[Dictionary]:
	await start_ride()
	key(KEY_W, true)
	var steps_ridden: Array[Dictionary] = []
	for i in RIDE_STEPS:
		if i == TURN_AT:
			key(KEY_D, true)
		if with_pause and i == PAUSE_AT:
			await pause_in_turn()
		await run(1)
		steps_ridden.append({
			"board": board.global_transform,
			"bones": shown.duplicate(),
			"view": chase.global_transform,
			"fov": chase.fov,
		})
	release_keys()
	return steps_ridden


## Pauses in the turn, where the chase camera rolls, flies the free camera away and goes on, with the
## keys of the ride held at the end as at the start.
func pause_in_turn() -> void:
	key(KEY_ESCAPE, true)
	await run(1)
	key(KEY_ESCAPE, false)
	var from := free_camera.global_transform
	var roll := roll_of(from.basis)
	check("the chase camera rolls by %.1f degrees in the turn, and the free camera starts with that: %s" % [roll, difference(free_camera, chase)],
		absf(roll) > MIN_ROLL and same_view(from, chase.global_transform))

	var rates: Array[float] = []
	var aside := 0.0
	var last := roll
	for i in 180:
		await run(1)
		var now := roll_of(free_camera.global_basis)
		rates.append((last - now) * signf(roll))
		last = now
		aside = maxf(aside, rad_to_deg(free_camera.global_basis.z.angle_to(from.basis.z)))
	check("it then loses the roll, by at most %.2f degrees in a frame, down to %.4f, and turns by %.4f degrees at most" % [rates.max(), last, aside],
		rates.max() < 0.1 * absf(roll) and rates.min() >= -1e-4 and absf(last) < SAME_ANGLE and aside < SAME_ANGLE)
	check("W and D, still held from the ride, do not move it: %.4f mm in 3 s" % (1000.0 * free_camera.global_position.distance_to(from.origin)),
		free_camera.global_position.distance_to(from.origin) < SAME)

	key(KEY_D, false)
	await run(10)
	check("nor does W once D is let go", free_camera.global_position.distance_to(from.origin) < SAME)
	key(KEY_W, false)
	await run(2)
	key(KEY_W, true)
	key(KEY_D, true)
	await run(60)
	check("pressed again they move it, by %.1f m in a second" % free_camera.global_position.distance_to(from.origin),
		free_camera.global_position.distance_to(from.origin) > 3.0)
	key(KEY_ESCAPE, true)
	await process_frame
	key(KEY_ESCAPE, false)


func check_key_let_go() -> void:
	print("== a key that is let go in the pause")
	await start_ride()
	key(KEY_W, true)
	await run(90)
	var stance: int = board.get("Stance")
	await tap(KEY_ESCAPE)
	key(KEY_W, false)
	await run(10)
	await tap(KEY_ESCAPE)
	await run(60)
	check("the rider, who was in the tuck, stands up after the pause", stance == TUCKED and board.get("Stance") == RIDING)


func check_free_camera() -> void:
	print("== the free camera")
	await start_ride()
	await run(30)
	await tap(KEY_ESCAPE)
	await run(10)
	var speed: float = free_camera.get("MoveSpeed")
	for each: Array in [[KEY_W, Vector3.FORWARD], [KEY_S, Vector3.BACK], [KEY_A, Vector3.LEFT], [KEY_D, Vector3.RIGHT]]:
		var moving := await velocity_with([each[0]])
		check("%s moves it by %.2f m/s along its own axes" % [OS.get_keycode_string(each[0]), moving.length()],
			moving.distance_to(free_camera.global_basis * (each[1] * speed)) < SAME_SPEED * speed)
	for each: Array in [[KEY_E, Vector3.UP], [KEY_Q, Vector3.DOWN]]:
		var moving := await velocity_with([each[0]])
		check("%s moves it by %.2f m/s straight %s" % [OS.get_keycode_string(each[0]), moving.length(), "up" if each[1].y > 0.0 else "down"],
			moving.distance_to(each[1] * speed) < SAME_SPEED * speed)
	var fast := await velocity_with([KEY_SHIFT, KEY_W])
	check("Shift makes it %.1f times as fast" % (fast.length() / speed),
		absf(fast.length() / speed - float(free_camera.get("FastMultiplier"))) < SAME_SPEED * 4.0)
	await click(MOUSE_BUTTON_WHEEL_UP)
	var faster: float = free_camera.get("MoveSpeed")
	var moved_faster := await velocity_with([KEY_W])
	await click(MOUSE_BUTTON_WHEEL_DOWN)
	check("the wheel sets its speed: %.2f, %.2f and back to %.2f m/s" % [speed, moved_faster.length(), free_camera.get("MoveSpeed")],
		faster > 1.1 * speed and absf(moved_faster.length() - faster) < SAME_SPEED * speed and is_equal_approx(free_camera.get("MoveSpeed"), speed))

	var rate := rad_to_deg(free_camera.get("LookSpeed"))
	for each: Array in [[KEY_RIGHT, Vector2(1.0, 0.0)], [KEY_LEFT, Vector2(-1.0, 0.0)], [KEY_UP, Vector2(0.0, 1.0)], [KEY_DOWN, Vector2(0.0, -1.0)]]:
		var turning := await turn_rate_with([each[0]])
		check("arrow %s turns it by %.0f degrees/s to the right and %.0f up" % [OS.get_keycode_string(each[0]), turning.x, turning.y],
			turning.distance_to(each[1] * rate) < SAME_SPEED * rate)
	key(KEY_UP, true)
	await run(120)
	key(KEY_UP, false)
	await run(1)
	check("it does not turn over: %.1f degrees up at most" % pitch_of(free_camera.global_basis),
		free_camera.global_basis.y.y > 0.0 and pitch_of(free_camera.global_basis) > 85.0)
	key(KEY_DOWN, true)
	await run(44)
	key(KEY_DOWN, false)
	await run(1)

	var sensitivity := rad_to_deg(free_camera.get("LookSensitivity"))
	var resting := await turn_by_mouse(Vector2(100.0, 40.0))
	check("the mouse alone does not turn it", resting.length() < SAME_ANGLE)
	button(MOUSE_BUTTON_RIGHT, true)
	await run(1)
	var dragged := await turn_by_mouse(Vector2(100.0, 40.0))
	button(MOUSE_BUTTON_RIGHT, false)
	await run(1)
	check("with the right button held it does: 100 px by %.1f degrees to the right, 40 px by %.1f down" % [dragged.x, -dragged.y],
		dragged.distance_to(sensitivity * Vector2(100.0, -40.0)) < SAME_ANGLE)
	resting = await turn_by_mouse(Vector2(100.0, 40.0))
	check("and not any more once the button is let go", resting.length() < SAME_ANGLE)
	await tap(KEY_ESCAPE)
	check("the chase camera has the view again after all that", root.get_camera_3d() == chase and not paused)
	key(KEY_ESCAPE, true)
	await run(1)
	check("the next pause starts from its view again: %s" % difference(free_camera, chase),
		paused and free_camera.current and same_view(free_camera.global_transform, chase.global_transform))
	key(KEY_ESCAPE, false)
	await run(1)
	await tap(KEY_ESCAPE)


func check_joypad() -> void:
	print("== a joypad that is only in the input map")
	var entries := {
		"Pause": joy_button(JOY_BUTTON_START),
		"ToggleDebugHud": joy_button(JOY_BUTTON_BACK),
		"FreeCamSpeedUp": joy_button(JOY_BUTTON_DPAD_UP),
		"FreeCamSpeedDown": joy_button(JOY_BUTTON_DPAD_DOWN),
		"FreeCamLookRight": joy_axis(JOY_AXIS_RIGHT_X, 1.0),
		"Forward": joy_axis(JOY_AXIS_LEFT_Y, -1.0),
	}
	for action: String in entries:
		entries[action].device = -1 # any
		InputMap.action_add_event(action, entries[action])

	await start_ride()
	var debug_hud := (load("res://assets/Scenes/Debug/DebugHud.tscn") as PackedScene).instantiate() as Control
	stage.add_child(debug_hud)
	await run(30)
	await press(joy_button(JOY_BUTTON_BACK))
	check("a button shows the debug HUD", debug_hud.visible)
	await press(joy_button(JOY_BUTTON_START))
	check("a button pauses the game", paused and free_camera.current)

	# The dead zone of the actions is 0.5: a stick tilted by 0.75 gives half the speed.
	var rate := rad_to_deg(free_camera.get("LookSpeed"))
	await tilt_stick(JOY_AXIS_RIGHT_X, 0.75)
	var slowly := await turn_rate()
	await tilt_stick(JOY_AXIS_RIGHT_X, 1.0)
	var fully := await turn_rate()
	await tilt_stick(JOY_AXIS_RIGHT_X, 0.0)
	check("a stick turns the view to the right, half tilted by %.0f and fully by %.0f degrees/s" % [slowly.x, fully.x],
		slowly.distance_to(Vector2(0.5 * rate, 0.0)) < SAME_SPEED * rate and fully.distance_to(Vector2(rate, 0.0)) < SAME_SPEED * rate)

	var speed: float = free_camera.get("MoveSpeed")
	var ahead := -free_camera.global_basis.z
	await tilt_stick(JOY_AXIS_LEFT_Y, -0.75)
	var slow := await velocity()
	await tilt_stick(JOY_AXIS_LEFT_Y, -1.0)
	var full := await velocity()
	await tilt_stick(JOY_AXIS_LEFT_Y, 0.0)
	check("the other moves it forward, half tilted by %.2f and fully by %.2f m/s" % [slow.length(), full.length()],
		slow.distance_to(ahead * 0.5 * speed) < SAME_SPEED * speed and full.distance_to(ahead * speed) < SAME_SPEED * speed)
	await press(joy_button(JOY_BUTTON_DPAD_UP))
	var faster: float = free_camera.get("MoveSpeed")
	await press(joy_button(JOY_BUTTON_DPAD_DOWN))
	check("buttons set its speed: %.2f, %.2f and back to %.2f m/s" % [speed, faster, free_camera.get("MoveSpeed")],
		faster > 1.1 * speed and is_equal_approx(free_camera.get("MoveSpeed"), speed))
	await press(joy_button(JOY_BUTTON_START))
	check("the button goes on with the game", not paused and root.get_camera_3d() == chase)
	for action: String in entries:
		InputMap.action_erase_event(action, entries[action])


func check_blur() -> void:
	print("== the blur of the edges at speed")
	await start_ride()
	var blur := board.get_node("CameraController").get("Blur") as CanvasLayer
	await ride_fast(28.0)
	var strength: float = blur.get("Strength")
	var before := blur.visible
	await tap(KEY_ESCAPE)
	await run(30)
	var during := blur.visible
	await tap(KEY_ESCAPE)
	check("%.2f at %.0f m/s: there before the pause, not in it, and there after it" % [strength, board.get("Speed")],
		strength > 0.3 and before and not during and blur.visible and absf(float(blur.get("Strength")) - strength) < 0.05)
	release_keys()


func check_crash() -> void:
	print("== a crash")
	await start_ride()
	var tilt := Basis(Vector3.RIGHT, deg_to_rad(STREET_SLOPE))
	add_box(Vector3(60.0, 8.0, 1.0), Transform3D(tilt, tilt * Vector3(0.0, 4.0, WALL_AT)))
	var replay := board.get_node("CrashReplay")
	replay.process_mode = Node.PROCESS_MODE_INHERIT
	var replay_hud := replay.get_node("ReplayHud") as CanvasLayer
	var spectator := replay.get_node("SpectatorCamera") as Camera3D

	key(KEY_W, true)
	await run(60)
	await tap(KEY_ESCAPE)
	var tick: int = replay.get("LastRecordedTick")
	await run(60)
	check("a pause in the ride: nothing is recorded", tick > 50 and replay.get("LastRecordedTick") == tick)
	key(KEY_ESCAPE, true)
	await run(1)
	key(KEY_ESCAPE, false)
	await run(10)
	check("and the recording goes on with the next step", replay.get("LastRecordedTick") == tick + 10)

	for i in RIDE_TIMEOUT:
		if board.get("IsCrashed"):
			break
		await run(1)
	await run(20)
	check("the rider falls: state %s, text for Reset shown" % replay.get("StateName"),
		board.get("IsCrashed") and replay.get("StateName") == "Falling" and replay_hud.visible)
	await tap(KEY_ESCAPE)
	tick = replay.get("LastRecordedTick")
	var at_pause := places(stage)
	var view := chase.global_transform
	check("Esc pauses the fall: the free camera has the view, and the text for Reset is gone", paused and pause.get("Paused") and free_camera.current and not replay_hud.visible)
	await tap(KEY_R)
	var wait := int(float(replay.get("MaxFallSeconds")) / STEP) + 60
	await run(wait)
	check("for %.0f s, longer than a fall may take, the rider hangs in the air, and nothing is recorded; Reset does nothing" % (wait * STEP),
		paused and replay.get("StateName") == "Falling" and replay.get("LastRecordedTick") == tick and board.get("IsCrashed")
		and moved(at_pause, places(stage)).is_empty())
	key(KEY_ESCAPE, true)
	await run(1)
	check("Esc goes on with the fall, in the view from before", not paused and root.get_camera_3d() == chase and chase.global_transform == view and replay_hud.visible)
	key(KEY_ESCAPE, false)
	await run(10)
	var falling := moved(at_pause, places(stage)).filter(func(node: Node3D) -> bool: return node is RigidBody3D).size()
	check("and with its recording: %d parts of the rider move" % falling,
		falling > 5 and replay.get("StateName") == "Falling" and replay.get("LastRecordedTick") == tick + 10)

	await wait_for(replay, "FadingOut")
	await tap(KEY_ESCAPE)
	check("Esc does nothing in the fade to the replay", replay.get("StateName") == "FadingOut" and paused and not pause.get("Paused") and not pause_hud.visible)
	await wait_for(replay, "Replaying")
	await run(60)
	check("the replay plays, and its camera still tracks the rider although W is held since the ride",
		spectator.current and spectator.get("Tracking") and replay.get("PlaybackSeconds") > 0.5)
	await tap(KEY_ESCAPE)
	var shown_tick: float = replay.get("PlaybackTick")
	await run(30)
	check("Esc pauses the replay, not the game once more", replay.get("PlaybackPaused") and replay.get("PlaybackTick") == shown_tick
		and spectator.current and not pause.get("Paused") and not pause_hud.visible)
	key(KEY_W, false)
	await run(2)
	key(KEY_W, true)
	var from := spectator.global_position
	await run(30)
	check("W, pressed again, takes the camera of the replay over and moves it", not spectator.get("Tracking") and spectator.global_position.distance_to(from) > 1.0)
	release_keys()
	await tap(KEY_ESCAPE)
	await run(30)
	check("Esc plays it on", not replay.get("PlaybackPaused") and replay.get("PlaybackTick") != shown_tick)

	await tap(KEY_R)
	check("Reset ends it: the game runs and the board is back", not paused and replay.get("StateName") == "Riding" and not board.get("IsCrashed")
		and root.get_camera_3d() == chase and board.global_position.length() < 2.0)
	await run(30)
	await tap(KEY_ESCAPE)
	tick = replay.get("LastRecordedTick")
	await run(60)
	check("the next pause stops the recording as the first did", paused and free_camera.current and tick > 20 and replay.get("LastRecordedTick") == tick)
	await tap(KEY_ESCAPE)


func check_leaving() -> void:
	print("== leaving the scene")
	await start_ride()
	await run(10)
	await tap(KEY_ESCAPE)
	var was_paused := paused
	stage.queue_free()
	stage = null
	await physics_frame
	check("the game does not stay paused", was_paused and not paused)


## A new board at rest on the slope, with the pause.
func start_ride() -> void:
	release_keys()
	await start(STREET_SLOPE)
	var added := (load(PAUSE) as PackedScene).instantiate()
	stage.add_child(added)
	use(board, added)


func use(new_board: CharacterBody3D, new_pause: Node) -> void:
	board = new_board
	chase = board.get_node("CameraController/Camera3D") as Camera3D
	pause = new_pause
	pause_hud = pause.get_node("Hud") as CanvasLayer
	free_camera = pause.get_node("FreeCamera") as Camera3D


func ride_fast(speed: float) -> void:
	board.set("AirDensity", 0.0)
	board.set("TuckAcceleration", 20.0)
	key(KEY_W, true)
	for i in RIDE_TIMEOUT:
		if float(board.get("Speed")) >= speed:
			break
		await run(1)
	board.set("TuckAcceleration", -9.8 * sin(deg_to_rad(STREET_SLOPE)))
	await run(60)


func wait_for(replay: Node, state: String) -> void:
	for i in FALL_TIMEOUT:
		if replay.get("StateName") == state:
			break
		await run(1)


## Where all nodes below one are, but the free camera, and how the bones of the skeletons are turned.
func places(of: Node) -> Dictionary:
	var found := {}
	for node: Node3D in of.find_children("*", "Node3D", true, false):
		if node == free_camera:
			continue
		var place := [node.global_transform]
		if node is Skeleton3D:
			for bone in node.get_bone_count():
				place.append(node.get_bone_global_pose(bone))
		found[node] = place
	return found


## The nodes that are at another place.
func moved(before: Dictionary, after: Dictionary) -> Array:
	return after.keys().filter(func(node: Node3D) -> bool: return before.get(node) != after[node])


func cars_of(nodes: Array) -> int:
	return nodes.filter(func(node: Node3D) -> bool: return node is AnimatableBody3D).size()


func pedestrians_of(nodes: Array) -> int:
	return nodes.filter(func(node: Node3D) -> bool: return node is CharacterBody3D and node != board).size()


## The nodes that move in half a second, once cars and pedestrians do. These spawn differently every run.
func under_way(level: Node3D) -> Array:
	var running := []
	for i in LEVEL_TIMEOUT:
		var before := places(level)
		await run(30)
		running = moved(before, places(level))
		if all_kinds(running):
			break
	return running


func all_kinds(nodes: Array) -> bool:
	return board in nodes and chase in nodes and cars_of(nodes) > 0 and pedestrians_of(nodes) > 0


func summary(nodes: Array) -> String:
	return "%d nodes move in 0.5 s: the board%s, the view%s, %d cars, %d pedestrians and their parts" % [nodes.size(),
		"" if board in nodes else " not", "" if chase in nodes else " not", cars_of(nodes), pedestrians_of(nodes)]


## The largest distance between the origins or the axes of two places.
func apart(a: Transform3D, b: Transform3D) -> float:
	return maxf(a.origin.distance_to(b.origin), maxf(a.basis.x.distance_to(b.basis.x), maxf(a.basis.y.distance_to(b.basis.y), a.basis.z.distance_to(b.basis.z))))


func same_view(a: Transform3D, b: Transform3D) -> bool:
	return apart(a, b) < SAME


func difference(a: Camera3D, b: Camera3D) -> String:
	return "%.4f mm and %.4f degrees apart" % [1000.0 * a.global_position.distance_to(b.global_position),
		rad_to_deg(apart(Transform3D(a.global_basis), Transform3D(b.global_basis)))]


## Degrees by which a view leans to the right.
func roll_of(view: Basis) -> float:
	return rad_to_deg(asin(clampf(-view.orthonormalized().x.y, -1.0, 1.0)))


func pitch_of(view: Basis) -> float:
	return rad_to_deg(asin(clampf(-view.orthonormalized().z.y, -1.0, 1.0)))


## Degrees to the right and up from one view to another.
func turn_between(a: Basis, b: Basis) -> Vector2:
	var right := Vector2(a.z.x, a.z.z).angle_to(Vector2(b.z.x, b.z.z))
	return Vector2(rad_to_deg(right), pitch_of(b) - pitch_of(a))


## Velocity of the free camera, m/s.
func velocity() -> Vector3:
	var from := free_camera.global_position
	await run(15)
	return (free_camera.global_position - from) / (15.0 * STEP)


## Degrees per second by which the free camera turns to the right and up.
func turn_rate() -> Vector2:
	var from := free_camera.global_basis
	await run(15)
	return turn_between(from, free_camera.global_basis) / (15.0 * STEP)


func velocity_with(keys: Array) -> Vector3:
	await hold(keys, true)
	var moving := await velocity()
	await hold(keys, false)
	return moving


func turn_rate_with(keys: Array) -> Vector2:
	await hold(keys, true)
	var turning := await turn_rate()
	await hold(keys, false)
	return turning


## Degrees by which the free camera turns to the right and up when the mouse moves by some pixels.
func turn_by_mouse(by: Vector2) -> Vector2:
	var from := free_camera.global_basis
	var motion := InputEventMouseMotion.new()
	motion.relative = by
	Input.parse_input_event(motion)
	await run(2)
	return turn_between(from, free_camera.global_basis)


## Presses and lets go a key. The press takes effect before the next step.
func tap(code: Key, shift := false) -> void:
	key(code, true, shift)
	await run(1)
	key(code, false, shift)
	await run(1)


## Presses or lets go keys, and waits until the free camera moves as they say.
func hold(keys: Array, pressed: bool) -> void:
	for each: Key in keys:
		key(each, pressed)
	await run(2)


func key(code: Key, pressed: bool, shift := false, echo := false) -> void:
	var event := InputEventKey.new()
	event.keycode = code
	event.physical_keycode = code
	event.shift_pressed = shift
	event.echo = echo
	event.pressed = pressed
	Input.parse_input_event(event)
	if pressed:
		held[code] = true
	else:
		held.erase(code)


func release_keys() -> void:
	for code: Key in held.keys():
		key(code, false)


func click(index: MouseButton) -> void:
	button(index, true)
	await run(1)
	button(index, false)
	await run(1)


func button(index: MouseButton, pressed: bool) -> void:
	var event := InputEventMouseButton.new()
	event.button_index = index
	event.pressed = pressed
	Input.parse_input_event(event)


## Presses and lets go the button of an event of a joypad.
func press(event: InputEventJoypadButton) -> void:
	for pressed: bool in [true, false]:
		var sent := event.duplicate() as InputEventJoypadButton
		sent.pressed = pressed
		Input.parse_input_event(sent)
		await run(1)


func tilt_stick(axis: JoyAxis, value: float) -> void:
	Input.parse_input_event(joy_axis(axis, value))
	await run(2)


func joy_button(index: JoyButton) -> InputEventJoypadButton:
	var event := InputEventJoypadButton.new()
	event.button_index = index
	return event


func joy_axis(axis: JoyAxis, value: float) -> InputEventJoypadMotion:
	var event := InputEventJoypadMotion.new()
	event.axis = axis
	event.axis_value = value
	return event

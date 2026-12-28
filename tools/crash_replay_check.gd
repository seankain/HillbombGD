extends SceneTree

## Headless check of the crash ragdoll and the crash replay (RiderRagdoll, CrashReplay) in
## BoardController.tscn.
##
## Builds a slope that ends at a wall, with a car that this script drives and a pedestrian and a
## recycling bin beside the run, and lets the board roll into the wall three times. The script throws
## the bin at each crash. Checks that:
## - the recording keeps CrashReplay.PreCrashSeconds of riding;
## - the crash turns the rider into a ragdoll of fitted convex hulls whose joints start closed and
##   within their limits; the skeleton follows the bodies;
## - the joints give no more than a bound through the impact, and are closed and within their
##   limits once the ragdoll is at rest;
## - the ragdoll comes to rest, the tree pauses and the view fades to black over
##   CrashReplay.FadeOutSeconds; the replay then starts in the spectator camera and the view fades
##   back in over CrashReplay.FadeInSeconds;
## - the replay shows the recorded board, with its deck as it was tilted and pitched, rider, car,
##   pedestrian and bin at the ticks it plays;
## - until the first look or move input the spectator camera stands still where the view was at
##   the crash, moved CrashReplay.CrashViewAside across the board's travel, and clear of the rider;
##   it first looks at the rider at rest, pans over to the rider in FreeFlyCamera.PanSeconds, then
##   keeps the rider in view and zooms with its distance so that the rider keeps its size; pausing
##   does not stop it; when the replay starts over it pans over to the rider again from where it
##   looks; moving hands the camera to the player and the view zooms back out; a camera the player
##   has taken stays where it is when the replay starts over;
## - the replay pauses and resumes (P) and loops; the spectator camera moves (W, E) and turns (mouse);
## - Reset (R) ends the replay: the tree runs, the board is back at the start, level and with the rider
##   on it, animated and with its leg IK, the view is clear, and the car and the pedestrian have their
##   settings back;
## - a second crash, in the air right after an ollie, is recorded and replayed the same way, and Reset
##   during the fade to black of a third crash ends it the same way.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/crash_replay_check.gd
## With a display, the frame at the switch to the replay is also checked for black,
## "-- --shots=<directory>" saves screenshots there, and "-- --hulls" draws the collision shapes. "-- --trace" prints the joint angles at the crash and the ragdoll's motion
## and joints in every step of a fall.
## Exits with code 1 if a check fails.

const SCENE := "res://assets/Scenes/BoardController.tscn"
const CAR_SCENE := "res://assets/Scenes/NpcCar.tscn"
const PEDESTRIAN_SCENE := "res://assets/models/Npcs/HumanNpc.tscn"
const BIN_SCENE := "res://assets/models/Environment/Obstacles/RecyclingBin.tscn"

const SLOPE_DEG := 14.0
const SLOPE_LENGTH := 60.0 # m
const SLOPE_WIDTH := 14.0 # m
const START_AT := 1.5 # m down the slope
const WALL_AT := 26.0 # m down the slope
const OLLIE_AT := 23.0 # m down the slope, in the second run
const OLLIE_MIN_PITCH := 30.0 # degrees, that the board has to reach in it
const CAR_SPEED := 2.0 # m/s along the slope
const BIN_AT := 18.0 # m down the slope
const BIN_VELOCITY := Vector3(0.0, 2.0, 4.0) # m/s, at the crash
const BIN_SPIN := Vector3(5.0, 1.0, 0.0) # rad/s, at the crash
const BIN_MIN_MOVE := 1.0 # m, in the part of the recording that is compared
const SEGMENT_COUNT := 14

const RIDE_TIMEOUT := 20.0 # s
const FALL_TIMEOUT := 15.0 # s
const LOOP_TIMEOUT := 30.0 # s

const START_GAP_TOLERANCE := 1e-4 # m
const START_ANGLE_TOLERANCE := 0.05 # degrees
# The solver lets joints give under the hardest impacts for a few steps; these bound that, so that a
# ragdoll that comes apart or spins out fails.
const IMPACT_GAP_TOLERANCE := 0.10 # m
const IMPACT_ANGLE_TOLERANCE := 45.0 # degrees past a limit
# In the crash out of the ollie the arm that the rider holds out hits the wall first, with the body behind
# it, which presses the elbow sideways. Only there, and for that long, may a joint give further, and the
# Head bone be farther from its body.
const ARM_FIRST_SECONDS := 0.2 # s
# At rest the joints hold: a wrong axis or sign would leave them far outside their limits.
const REST_GAP_TOLERANCE := 0.01 # m
const REST_ANGLE_TOLERANCE := 5.0 # degrees past a limit
const SKELETON_FOLLOW_TOLERANCE := 0.03 # m, the Head body's origin against the Head bone, beyond the largest joint gap: the bones keep their lengths
const REPLAY_POSITION_TOLERANCE := 1e-4 # m
const REPLAY_BONE_TOLERANCE := 1e-3 # m
const REPLAY_ROTATION_TOLERANCE := 1e-3 # quaternion component
const CAMERA_MOVE_TOLERANCE := 0.02 # m
const FPS := 60.0 # frames per second, as --fixed-fps sets it
const FADE_FRAME_TOLERANCE := 1 # frames
const VIEW_POSITION_TOLERANCE := 1e-4 # m, the tracking camera against where it stands
const VIEW_ASIDE_TOLERANCE := 1e-3 # m
const ACROSS_TOLERANCE := 0.02 # cosine of the angle between the move aside and the board's travel
const AIM_TOLERANCE := 0.5 # degrees, the first view against the direction of the rider at rest
const FOV_TOLERANCE := 0.5 # degrees
const PAN_FRAME_TOLERANCE := 2 # frames
const TRACK_VIEW_TOLERANCE := 0.25 # the hips' distance from the view centre after the pan, in view heights
const SETTLED_VIEW_TOLERANCE := 0.01 # view heights, the hips at rest once the view has settled
const FRAMING_BAND := 0.3 # the rider's size on screen against the set framing, as a fraction of it
const ZOOM_RANGE := 15.0 # degrees, at least, between the zoom on the rider far and near
const CLEARANCE := 1.5 # m, between the tracking camera and the rider's hips and head
const BLACK_FRACTION := 0.95 # of the view, dark, at the switch to the replay

var shots_dir := ""
var draw_hulls := false
var trace := false

var board: CharacterBody3D
var deck: Node3D
var replay: Node
var ragdoll: Node
var rider: Node3D
var skeleton: Skeleton3D
var spectator: Camera3D
var board_camera: Camera3D
var hud: CanvasLayer
var rendering := false
var car: Node3D
var pedestrian: Node3D
var pedestrian_skeleton: Skeleton3D
var pedestrian_bone := 0
var bin: RigidBody3D
var respawn: Marker3D
var rider_rest: Transform3D
var head_bone := -1
var hips_bone := -1
var probe: Node

var phase := "start"
var run := 0
var phase_time := 0.0
var frame := 0
var failures := 0
var car_s := 4.0

# Recorded state per replay tick, captured right after CrashReplay records the tick.
var rec_board := {}
var rec_deck := {}
var rec_rider := {}
var rec_head := {}
var rec_car := {}
var rec_pedestrian_position := {}
var rec_pedestrian_bone := {}
var rec_bin := {}
var crash_tick := -1
var frames_before_crash := 0

# Fall statistics.
var fall_ticks := 0
var max_gap := 0.0
var max_gap_segment := ""
var max_over := 0.0
var max_over_text := ""
var strained_until := 0 # ticks after the crash, the last one with a joint past IMPACT_ANGLE_TOLERANCE
var max_follow := 0.0

# Replay comparison.
var compared := 0
var compare_errors := {"board": 0.0, "deck": 0.0, "deck_axes": 0.0, "rider": 0.0, "head": 0.0, "car": 0.0, "pedestrian": 0.0, "bone": 0.0, "bin": 0.0, "bin_axes": 0.0}
var compare_head_frames := 0
var compare_pedestrian_frames := 0
var compare_pitch := 0.0 # degrees, the steepest pitch of the board shown in this run
var step := 0
var step_frame := 0
var saved := {}

# Spectator camera tracking the rider.
var track_frames := 0
var track_lost := 0
var pan_frames := 0
var track_view_max := 0.0
var track_position_error := 0.0
var track_clearance := INF
var crash_view_clearance := INF
var framing_min := INF
var framing_max := 0.0
var zoom_far := {}
var zoom_near := {}
var first_forward := Vector3.FORWARD
var pan_end := {}
var loops_seen := 0
var camera_last := Vector3.ZERO
var forward_last := Vector3.FORWARD

# Fade to black and back.
var fade_last := 0.0
var fade_steady := true
var fade_in_frames := 0
var fade_in_done := false


func _initialize() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--shots="):
			shots_dir = arg.substr(8)
		elif arg == "--hulls":
			draw_hulls = true
		elif arg == "--trace":
			trace = true
	rendering = DisplayServer.get_name() != "headless"
	if not rendering:
		shots_dir = ""
	debug_collisions_hint = draw_hulls

	build_world()
	board = (load(SCENE) as PackedScene).instantiate() as CharacterBody3D
	board.position = respawn.position
	root.add_child(board)
	deck = board.get_node("skateboard_deck/Deck") as Node3D
	replay = board.get_node("CrashReplay")
	ragdoll = board.get_node("RiderRagdoll")
	rider = board.get_node("Rider") as Node3D
	rider_rest = rider.transform
	spectator = board.get_node("CrashReplay/SpectatorCamera") as Camera3D
	board_camera = board.get_node("CameraController/Camera3D") as Camera3D
	hud = board.get_node("CrashReplay/ReplayHud") as CanvasLayer
	skeleton = rider.find_children("*", "Skeleton3D", true, false)[0] as Skeleton3D
	head_bone = skeleton.find_bone("Head")
	hips_bone = skeleton.find_bone("Hips")

	car = (load(CAR_SCENE) as PackedScene).instantiate() as Node3D
	car.add_to_group("MovableObstacles")
	root.add_child(car)
	car.call("Enable")
	move_car()

	pedestrian = (load(PEDESTRIAN_SCENE) as PackedScene).instantiate() as Node3D
	pedestrian.add_to_group("MovableObstacles")
	pedestrian.position = slope_point(12.0) + Vector3(4.0, 0.05, 0.0)
	root.add_child(pedestrian)
	pedestrian_skeleton = pedestrian.find_children("*", "Skeleton3D", true, false)[0] as Skeleton3D
	pedestrian_bone = mini(5, pedestrian_skeleton.get_bone_count() - 1)

	bin = (load(BIN_SCENE) as PackedScene).instantiate() as RigidBody3D
	root.add_child(bin)
	stand_bin()

	# Runs after CrashReplay (priority 100) in every physics step, also while paused.
	var source := GDScript.new()
	source.source_code = "extends Node\nsignal stepped\nfunc _physics_process(_delta: float) -> void:\n\tstepped.emit()\n"
	source.reload()
	probe = Node.new()
	probe.set_script(source)
	probe.process_mode = Node.PROCESS_MODE_ALWAYS
	probe.process_physics_priority = 200
	root.add_child(probe)
	probe.connect("stepped", _after_physics_step)


## A point on the slope's surface, a distance down the slope from its top edge.
func slope_point(s: float) -> Vector3:
	return Basis(Vector3.RIGHT, deg_to_rad(SLOPE_DEG)) * Vector3(0.0, 0.0, s)


func build_world() -> void:
	var tilt := Basis(Vector3.RIGHT, deg_to_rad(SLOPE_DEG)) # +Z runs down the slope
	var slope_size := Vector3(SLOPE_WIDTH, 1.0, SLOPE_LENGTH)
	var slope := box_body(slope_size, Color(0.45, 0.45, 0.47))
	slope.transform = Transform3D(tilt, -(tilt * Vector3(0.0, 0.5, -SLOPE_LENGTH * 0.5)))
	root.add_child(slope)

	var wall := box_body(Vector3(SLOPE_WIDTH, 4.0, 0.6), Color(0.62, 0.3, 0.24))
	wall.position = slope_point(WALL_AT) + Vector3(0.0, 1.0, 0.3)
	root.add_child(wall)

	respawn = Marker3D.new()
	respawn.position = slope_point(START_AT) + Vector3(0.0, 0.15, 0.0)
	respawn.add_to_group("Respawn")
	root.add_child(respawn)

	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-50.0, -30.0, 0.0)
	sun.shadow_enabled = true
	root.add_child(sun)
	var environment := Environment.new()
	environment.background_mode = Environment.BG_SKY
	environment.sky = Sky.new()
	environment.sky.sky_material = ProceduralSkyMaterial.new()
	environment.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	var world_environment := WorldEnvironment.new()
	world_environment.environment = environment
	root.add_child(world_environment)


func box_body(size: Vector3, color: Color) -> StaticBody3D:
	var body := StaticBody3D.new()
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = size
	shape.shape = box
	body.add_child(shape)
	var mesh := MeshInstance3D.new()
	var box_mesh := BoxMesh.new()
	box_mesh.size = size
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	box_mesh.material = material
	mesh.mesh = box_mesh
	body.add_child(mesh)
	return body


func move_car() -> void:
	car.global_transform = Transform3D(Basis(Vector3.RIGHT, deg_to_rad(SLOPE_DEG)), slope_point(car_s) + Vector3(-5.0, 0.0, 0.0))


## Puts the bin at rest beside the run.
func stand_bin() -> void:
	bin.global_transform = Transform3D(Basis(Vector3.RIGHT, deg_to_rad(SLOPE_DEG)), slope_point(BIN_AT) + Vector3(3.0, 0.0, 0.0))
	bin.linear_velocity = Vector3.ZERO
	bin.angular_velocity = Vector3.ZERO


## Runs in every physics step after CrashReplay has recorded it.
func _after_physics_step() -> void:
	if paused:
		return
	var tick: int = replay.get("LastRecordedTick")
	var state: String = replay.get("StateName")
	if tick >= 0 and state != "Replaying":
		rec_board[tick] = board.global_position
		rec_deck[tick] = deck.global_transform
		rec_rider[tick] = rider.global_transform
		rec_car[tick] = car.global_position
		rec_pedestrian_position[tick] = pedestrian.global_position
		rec_bin[tick] = bin.global_transform
		# A pedestrian's bone poses are recorded after the step, when its skeleton updates; this
		# step's pose is the one the previous tick ended with.
		rec_pedestrian_bone[tick - 1] = pedestrian_skeleton.get_bone_pose_rotation(pedestrian_bone)
		if state == "Falling":
			rec_head[tick] = skeleton.global_transform * skeleton.get_bone_global_pose(head_bone).origin
	if state == "Falling" and ragdoll.get("Active"):
		measure_fall()
	car_s += CAR_SPEED / Engine.physics_ticks_per_second
	move_car()


## The ragdoll's largest joint gap and largest rotation past a joint limit now.
func joint_errors() -> Dictionary:
	var names: PackedStringArray = ragdoll.call("SegmentNames")
	var gaps: PackedFloat32Array = ragdoll.call("MeasureJointGaps")
	var angles: PackedVector3Array = ragdoll.call("MeasureJointAngles")
	var low: PackedVector3Array = ragdoll.call("JointLimitsMin")
	var high: PackedVector3Array = ragdoll.call("JointLimitsMax")
	var errors := {"gap": 0.0, "segment": "", "over": 0.0, "text": ""}
	for k in range(1, gaps.size()):
		if gaps[k] > errors["gap"]:
			errors["gap"] = gaps[k]
			errors["segment"] = names[k]
		for axis in 3:
			var over := maxf(low[k][axis] - angles[k][axis], angles[k][axis] - high[k][axis])
			if over > errors["over"]:
				errors["over"] = over
				errors["text"] = "%s %s %.1f deg in [%.1f, %.1f]" % [
					names[k], ["twist", "swing Y", "swing Z"][axis], angles[k][axis], low[k][axis], high[k][axis]]
	return errors


func measure_fall() -> void:
	fall_ticks += 1
	var errors := joint_errors()
	var tick_gap: float = errors["gap"]
	var tick_over: float = errors["over"]
	var tick_over_text: String = errors["text"]
	if tick_gap > max_gap:
		max_gap = tick_gap
		max_gap_segment = errors["segment"]
	if tick_over > max_over:
		max_over = tick_over
		max_over_text = tick_over_text
	if tick_over > IMPACT_ANGLE_TOLERANCE:
		strained_until = fall_ticks
	if trace:
		var fastest := 0.0
		var spin := 0.0
		var spinning := ""
		for body in ragdoll.get_children():
			fastest = maxf(fastest, (body as RigidBody3D).linear_velocity.length())
			if (body as RigidBody3D).angular_velocity.length() > spin:
				spin = (body as RigidBody3D).angular_velocity.length()
				spinning = String(body.name).trim_prefix("Ragdoll")
		print("   t %4d  speed %5.2f m/s  spin %5.2f rad/s (%s)  gap %.4f m  excess %5.1f deg %s" % [
			fall_ticks, fastest, spin, spinning, tick_gap, tick_over, tick_over_text])
	var head_body := ragdoll.get_node_or_null("RagdollHead") as Node3D
	if head_body != null:
		var head := skeleton.global_transform * skeleton.get_bone_global_pose(head_bone).origin
		if fall_ticks > yield_ticks():
			max_follow = maxf(max_follow, head.distance_to(head_body.global_position) - tick_gap)


## Ticks after the crash in which joints may give more than usual.
func yield_ticks() -> int:
	return roundi(ARM_FIRST_SECONDS * Engine.physics_ticks_per_second) if run == 1 else 0


func _process(delta: float) -> bool:
	frame += 1
	phase_time += delta
	match phase:
		"start":
			if frame == 2:
				board.call("Respawn")
				begin("ride")
		"ride":
			if board.get("IsCrashed"):
				on_crash()
				begin("fall")
			elif replay.get("FrameCount") > 0:
				frames_before_crash = replay.get("FrameCount")
				if run == 1 and (board.global_position - slope_point(0.0)).length() > OLLIE_AT:
					Input.action_press("Jump")
			if run == 0 and frame == 200:
				shot("riding")
			if phase_time > RIDE_TIMEOUT:
				check("crash within %.0f s" % RIDE_TIMEOUT, false)
				return finish()
		"fall":
			if frame - saved.get("crash_frame", frame) == 12:
				shot("crash_%d" % run)
			if frame - saved.get("crash_frame", frame) == 40:
				shot("fall_%d" % run)
			var state: String = replay.get("StateName")
			if state == "FadingOut":
				on_fade_started()
				begin("fade")
			elif state == "Replaying":
				check("view fades to black before the replay", false)
				on_replay_started()
				begin("replay")
			elif phase_time > FALL_TIMEOUT:
				check("replay within %.0f s of the crash" % FALL_TIMEOUT, false)
				return finish()
		"fade":
			return run_fade_steps()
		"replay":
			return run_replay_steps()
		"done":
			return finish()
	return false


func begin(next: String) -> void:
	phase = next
	phase_time = 0.0
	step = 0
	step_frame = 0


func on_crash() -> void:
	Input.action_release("Jump")
	saved["crash_frame"] = frame
	bin.linear_velocity = BIN_VELOCITY
	bin.angular_velocity = BIN_SPIN
	crash_tick = replay.get("LastRecordedTick")
	var pre_seconds: float = replay.get("PreCrashSeconds")
	var expected := int(ceil(pre_seconds * Engine.physics_ticks_per_second)) + 1
	print("== run %d: crash at tick %d, %.2f m down the slope, speed before %.2f m/s" % [
		run, crash_tick, (board.global_position - slope_point(0.0)).length(), (rec_board.get(crash_tick - 1, Vector3.ZERO) - rec_board.get(crash_tick - 2, Vector3.ZERO)).length() * Engine.physics_ticks_per_second])
	check("recording keeps %.1f s of riding: %d frames before the crash (expected %d)" % [pre_seconds, frames_before_crash, expected],
		frames_before_crash == expected)
	check("ragdoll active, %d bodies" % ragdoll.get_child_count(), ragdoll.get("Active") and ragdoll.get_child_count() == SEGMENT_COUNT)
	check("rider leaves the board (top level)", rider.top_level)

	var convex := 0
	var capsules: Array[String] = []
	for body in ragdoll.get_children():
		var shape := (body.get_child(0) as CollisionShape3D).shape
		if shape is ConvexPolygonShape3D:
			convex += 1
		else:
			capsules.append(body.name)
	check("hulls fitted to the mesh: %d convex, capsules %s" % [convex, capsules], convex == SEGMENT_COUNT)

	if trace:
		var names: PackedStringArray = ragdoll.call("SegmentNames")
		var angles: PackedVector3Array = ragdoll.call("MeasureJointAngles")
		var low: PackedVector3Array = ragdoll.call("JointLimitsMin")
		var high: PackedVector3Array = ragdoll.call("JointLimitsMax")
		print("   joint angles at the crash (twist, swing Y, swing Z) and the limits in use, degrees:")
		for k in range(1, names.size()):
			print("     %-13s (%6.1f, %6.1f, %6.1f)  min (%6.1f, %6.1f, %6.1f)  max (%6.1f, %6.1f, %6.1f)" % [
				names[k], angles[k].x, angles[k].y, angles[k].z, low[k].x, low[k].y, low[k].z, high[k].x, high[k].y, high[k].z])
	var start := joint_errors()
	check("joints start closed: largest gap %.6f m" % start["gap"], start["gap"] < START_GAP_TOLERANCE)
	check("joints start within their limits: largest excess %.3f deg" % start["over"], start["over"] < START_ANGLE_TOLERANCE)
	check("state Falling", replay.get("StateName") == "Falling")
	var crash_view: Vector3 = replay.get("CrashViewPosition")
	check("view position at the crash kept: %.6f m from the board camera" % crash_view.distance_to(board_camera.global_position),
		crash_view.distance_to(board_camera.global_position) < VIEW_POSITION_TOLERANCE)


## In the first frame of the fade to black after the fall.
func on_fade_started() -> void:
	saved["fade_frame"] = frame
	saved["rest_hips"] = hips_position()
	fade_last = hud.get("FadeOpacity")
	fade_steady = true
	print("== run %d: fall over after %.2f s; fading to black" % [run, fall_ticks / float(Engine.physics_ticks_per_second)])
	check("tree paused for the fade", paused)
	check("fade starts from a clear view: opacity %.3f" % fade_last, fade_last < 0.05)
	check("board camera still current while the view fades", board_camera.current and not spectator.current)
	var image := shot("rest_%d" % run)
	if image != null:
		check("view before the fade is not dark: %.1f%% dark" % (100.0 * dark_fraction(image)), dark_fraction(image) < 0.5)


## Watches the fade to black, one frame at a time, until the replay starts; in the third run,
## resets during it.
func run_fade_steps() -> bool:
	step_frame += 1
	var opacity: float = hud.get("FadeOpacity")
	if run == 2:
		if step_frame == 10:
			saved["fade_opacity"] = opacity
			key(KEY_R, true)
		elif step_frame == 11:
			key(KEY_R, false)
		elif step_frame == 14:
			print("== run %d: Reset during the fade" % run)
			check("the fade was under way when R was pressed: opacity %.3f" % saved["fade_opacity"],
				saved["fade_opacity"] > 0.0 and saved["fade_opacity"] < 1.0)
			check_reset()
			phase = "done"
		return false
	var state: String = replay.get("StateName")
	if state == "Replaying":
		on_replay_started()
		begin("replay")
		return false
	if opacity <= fade_last or not paused:
		fade_steady = false
	fade_last = opacity
	if step_frame == 15:
		shot("fade_out_%d" % run)
	if step_frame > int(2.0 * FPS * float(replay.get("FadeOutSeconds"))) + 10:
		check("replay starts after the fade to black", false)
		return finish()
	return false


func on_replay_started() -> void:
	var fall_seconds := fall_ticks / float(Engine.physics_ticks_per_second)
	print("== run %d: replay of %.2f s (%d frames), fall %.2f s, timed out %s" % [
		run, replay.get("RecordedSeconds"), replay.get("FrameCount"), fall_seconds, replay.get("FallTimedOut")])
	check("ragdoll came to rest before the time limit", not replay.get("FallTimedOut"))
	check("joints hold through the impact: largest gap %.4f m (%s)" % [max_gap, max_gap_segment], max_gap < IMPACT_GAP_TOLERANCE)
	check("joints hold through the impact: largest excess %.2f deg %s, over %.0f deg until %d steps after the crash" % [
		max_over, max_over_text, IMPACT_ANGLE_TOLERANCE, strained_until],
		strained_until <= yield_ticks())
	var rest := joint_errors()
	check("joints closed at rest: largest gap %.4f m" % rest["gap"], rest["gap"] < REST_GAP_TOLERANCE)
	check("joints within their limits at rest: largest excess %.2f deg %s" % [rest["over"], rest["text"]],
		rest["over"] < REST_ANGLE_TOLERANCE)
	check("skeleton follows the bodies: Head bone %.4f m farther from its body than the joints gape at most" % max_follow, max_follow < SKELETON_FOLLOW_TOLERANCE)
	# The step that starts the replay is recorded too, before CrashReplay pauses the tree.
	var expected_frames := frames_before_crash + fall_ticks + 1
	check("recording holds the riding and the fall: %d frames (%d + %d + 1)" % [replay.get("FrameCount"), frames_before_crash, fall_ticks],
		replay.get("FrameCount") == expected_frames)
	check("first frame is %d s before the crash" % replay.get("PreCrashSeconds"),
		crash_tick - int(replay.get("FirstRecordedTick")) == frames_before_crash)
	check("tree paused", paused)
	check("spectator camera current", spectator.current)
	check("cars, pedestrians and movable obstacles recorded: %d" % replay.get("RecordedActorCount"), replay.get("RecordedActorCount") == 3)
	check("car sync to physics off during the replay", not car.get("sync_to_physics"))
	var fade_frames := frame - int(saved.get("fade_frame", frame))
	var expected_fade := int(round(float(replay.get("FadeOutSeconds")) * FPS))
	check("view fades to black in %.2f s, the opacity rising in every frame: %d frames (expected %d), steady %s" % [
		replay.get("FadeOutSeconds"), fade_frames, expected_fade, fade_steady],
		absi(fade_frames - expected_fade) <= FADE_FRAME_TOLERANCE and fade_steady)
	check("view black when the replay starts: opacity %.4f" % hud.get("FadeOpacity"), float(hud.get("FadeOpacity")) > 0.999)
	var image := shot("black_%d" % run)
	if image != null:
		check("rendered view black when the replay starts: %.1f%% dark" % (100.0 * dark_fraction(image)),
			dark_fraction(image) > BLACK_FRACTION)

	check("spectator camera tracks the rider", spectator.get("Tracking"))
	var view_position: Vector3 = replay.get("ReplayViewPosition")
	var crash_view: Vector3 = replay.get("CrashViewPosition")
	var aside := view_position - crash_view
	var travel: Vector3 = rec_board[crash_tick - 1] - rec_board[crash_tick - 2]
	var across := absf(aside.normalized().dot(Vector3(travel.x, 0.0, travel.z).normalized()))
	check("spectator camera stands %.4f m (set %.2f m) aside of where the view was at the crash, level (%.6f m), across the board's travel (cosine %.4f)" % [
		aside.length(), replay.get("CrashViewAside"), aside.y, across],
		absf(aside.length() - float(replay.get("CrashViewAside"))) < VIEW_ASIDE_TOLERANCE and absf(aside.y) < VIEW_POSITION_TOLERANCE
		and across < ACROSS_TOLERANCE)
	check("spectator camera at that place: %.6f m" % spectator.global_position.distance_to(view_position),
		spectator.global_position.distance_to(view_position) < VIEW_POSITION_TOLERANCE)
	var aim_error := rad_to_deg((-spectator.global_basis.z).angle_to(saved["rest_hips"] - view_position))
	check("first view looks at the rider at rest: %.3f deg off" % aim_error, aim_error < AIM_TOLERANCE)
	var view_fov: float = spectator.get("ViewFov")
	check("first view keeps the field of view of the board camera: %.3f deg (board camera %.3f deg)" % [spectator.fov, board_camera.fov],
		absf(spectator.fov - board_camera.fov) < FOV_TOLERANCE and absf(view_fov - board_camera.fov) < 1e-4)
	compared = 0
	compare_head_frames = 0
	compare_pedestrian_frames = 0
	for key in compare_errors:
		compare_errors[key] = 0.0
	# This frame shows the first update of the camera, as the first frame of the fade back in.
	track_frames = 0
	track_lost = 0
	pan_frames = 1 if spectator.get("Panning") else 0
	track_view_max = 0.0
	track_position_error = 0.0
	track_clearance = INF
	crash_view_clearance = INF
	framing_min = INF
	framing_max = 0.0
	zoom_far = {}
	zoom_near = {}
	first_forward = -spectator.global_basis.z
	pan_end = {}
	loops_seen = 0
	camera_last = spectator.global_position
	forward_last = -spectator.global_basis.z
	fade_last = hud.get("FadeOpacity")
	fade_steady = true
	fade_in_frames = 1
	fade_in_done = false


## The rider's hips in world space, as shown now.
func hips_position() -> Vector3:
	return skeleton.global_transform * skeleton.get_bone_global_pose(hips_bone).origin


## The rider's head in world space, as shown now.
func head_position() -> Vector3:
	return skeleton.global_transform * skeleton.get_bone_global_pose(head_bone).origin


## How far a point is from the centre of the spectator camera's view, in view heights; 1 behind it.
func off_centre(point: Vector3) -> float:
	if spectator.is_position_behind(point):
		return 1.0
	var view_size := root.get_visible_rect().size
	return (spectator.unproject_position(point) - view_size * 0.5).length() / view_size.y


## The field of view, degrees, in which the rider fills the spectator camera's set framing at a distance.
func framing_fov(distance: float) -> float:
	var height: float = spectator.get("SubjectHeight")
	var framing: float = spectator.get("Framing")
	return rad_to_deg(2.0 * atan(height / (2.0 * maxf(distance, 1e-3) * framing)))


## Tracking measurements for one replay frame: where the camera stands, how close the rider comes,
## the pan over, how far from the view centre the hips are after it, and the zoom.
func measure_tracking() -> void:
	if not spectator.get("Tracking"):
		track_lost += 1
		return
	track_frames += 1
	var hips := hips_position()
	var head := head_position()
	var position := spectator.global_position
	track_position_error = maxf(track_position_error, position.distance_to(replay.get("ReplayViewPosition")))
	track_clearance = minf(track_clearance, minf(position.distance_to(hips), position.distance_to(head)))
	var crash_view: Vector3 = replay.get("CrashViewPosition")
	crash_view_clearance = minf(crash_view_clearance, minf(crash_view.distance_to(hips), crash_view.distance_to(head)))
	if spectator.get("Panning"):
		pan_frames += 1
		return
	if pan_end.is_empty():
		pan_end = {"forward": -spectator.global_basis.z, "tick": float(replay.get("PlaybackTick"))}
	track_view_max = maxf(track_view_max, off_centre(hips))
	var distance := position.distance_to(hips)
	var fov := spectator.fov
	if zoom_far.is_empty() or distance > float(zoom_far["distance"]):
		zoom_far = {"distance": distance, "fov": fov}
	if zoom_near.is_empty() or distance < float(zoom_near["distance"]):
		zoom_near = {"distance": distance, "fov": fov}
	var min_fov: float = spectator.get("MinFov")
	var max_fov: float = spectator.get("MaxFov")
	var wanted := framing_fov(distance)
	if wanted > min_fov + 1.0 and wanted < max_fov - 1.0 and fov > min_fov + 1.0 and fov < max_fov - 1.0:
		var size := float(spectator.get("SubjectHeight")) / (2.0 * distance * tan(deg_to_rad(fov) * 0.5))
		framing_min = minf(framing_min, size)
		framing_max = maxf(framing_max, size)


## Checks the tracking camera over the riding and the first second of the fall.
func check_tracking() -> void:
	check("spectator camera tracks the rider in every frame before any input: %d of %d" % [
		track_frames, track_frames + track_lost], track_lost == 0 and track_frames > 0)
	check("spectator camera stands still while it tracks: %.6f m from its place at most" % track_position_error,
		track_position_error < VIEW_POSITION_TOLERANCE)
	var expected_pan := int(round(float(spectator.get("PanSeconds")) * FPS))
	check("pan over to the rider takes %.2f s: %d frames (expected %d)" % [spectator.get("PanSeconds"), pan_frames, expected_pan],
		absi(pan_frames - expected_pan) <= PAN_FRAME_TOLERANCE)
	if pan_end.is_empty():
		check("pan over ends before the crash", false)
		return
	print("   the pan turns the view %.1f deg, from the rider at rest to the rider %.2f s before the crash" % [
		rad_to_deg(first_forward.angle_to(pan_end["forward"])), (crash_tick - float(pan_end["tick"])) / Engine.physics_ticks_per_second])
	check("rider in view after the pan: hips at most %.3f view heights from the centre" % track_view_max,
		track_view_max < TRACK_VIEW_TOLERANCE)
	check("zoom follows the distance: %.1f deg at %.1f m, %.1f deg at %.1f m" % [
		zoom_far["fov"], zoom_far["distance"], zoom_near["fov"], zoom_near["distance"]],
		float(zoom_far["fov"]) < float(zoom_near["fov"]) - ZOOM_RANGE)
	var framing: float = spectator.get("Framing")
	check("rider keeps its size while the zoom is within its limits: %.3f to %.3f of the view height (set %.2f)" % [
		framing_min, framing_max, framing],
		framing_min > framing * (1.0 - FRAMING_BAND) and framing_max < framing * (1.0 + FRAMING_BAND))
	print("   the rider passes %.2f m from where the view was at the crash" % crash_view_clearance)
	check("rider stays clear of the spectator camera: %.2f m at the closest" % track_clearance, track_clearance > CLEARANCE)


## Steps through the replay checks, one frame at a time.
func run_replay_steps() -> bool:
	step_frame += 1
	measure_fade_in()
	var loops: int = replay.get("Loops")
	if loops > loops_seen:
		loops_seen = loops
		on_replay_loop()
	match step:
		0:
			# The tick shown is the one CrashReplay applied in the previous frame. Compare the riding
			# and the first second of the fall, and watch the camera track the rider through them.
			compare_shown_tick()
			measure_tracking()
			if run == 0 and shots_dir != "":
				# The view as it fades in and pans over, then of the ride and the fall.
				if step_frame in [9, 18, 27, 36, 48, 60, 72, 84]:
					shot("pan_%03d" % step_frame)
				var since_crash := int(replay.get("PlaybackTick")) - crash_tick
				if since_crash in [-90, -60, -30, -15, 0, 12, 24, 45, 60]:
					shot("track_%s%03d" % ["m" if since_crash < 0 else "p", absi(since_crash)])
			var compare_to := mini(crash_tick + 60, int(replay.get("LastRecordedTick")))
			if float(replay.get("PlaybackTick")) >= compare_to or replay.get("Loops") > 0:
				print("   compared %d replay frames (%d of the fall, %d with the pedestrian's bone)" % [
					compared, compare_head_frames, compare_pedestrian_frames])
				check("replay shows the recorded board: largest error %.6f m" % compare_errors["board"],
					compare_errors["board"] < REPLAY_POSITION_TOLERANCE)
				check("replay shows the recorded deck, which is pitched by up to %.1f deg: position %.6f m, axes %.6f" % [
					compare_pitch, compare_errors["deck"], compare_errors["deck_axes"]],
					compare_errors["deck"] < REPLAY_POSITION_TOLERANCE and compare_errors["deck_axes"] < REPLAY_ROTATION_TOLERANCE
					and (compare_pitch > OLLIE_MIN_PITCH or run != 1))
				check("replay shows the recorded rider: largest error %.6f m" % compare_errors["rider"],
					compare_errors["rider"] < REPLAY_POSITION_TOLERANCE)
				check("replay shows the recorded fall: Head bone error %.6f m" % compare_errors["head"],
					compare_errors["head"] < REPLAY_BONE_TOLERANCE and compare_head_frames > 0)
				check("replay shows the recorded car: largest error %.6f m" % compare_errors["car"],
					compare_errors["car"] < REPLAY_POSITION_TOLERANCE)
				check("replay shows the recorded pedestrian: position %.6f m, bone rotation %.6f" % [
					compare_errors["pedestrian"], compare_errors["bone"]],
					compare_errors["pedestrian"] < REPLAY_POSITION_TOLERANCE and compare_errors["bone"] < REPLAY_ROTATION_TOLERANCE
					and compare_pedestrian_frames > 0)
				var bin_move := (rec_bin[crash_tick] as Transform3D).origin.distance_to((rec_bin[compare_to] as Transform3D).origin)
				check("replay shows the recorded bin, which moved %.2f m: position %.6f m, axes %.6f" % [
					bin_move, compare_errors["bin"], compare_errors["bin_axes"]],
					compare_errors["bin"] < REPLAY_POSITION_TOLERANCE and compare_errors["bin_axes"] < REPLAY_ROTATION_TOLERANCE
					and bin_move > BIN_MIN_MOVE)
				check_tracking()
				if run == 1:
					next_step(6)
				else:
					next_step(1)
		1:
			# Pause with P.
			if step_frame == 1:
				key(KEY_P, true)
			elif step_frame == 2:
				key(KEY_P, false)
			elif step_frame == 4:
				saved["paused_tick"] = replay.get("PlaybackTick")
			elif step_frame == 14:
				check("P pauses the replay: tick %.2f -> %.2f" % [saved["paused_tick"], replay.get("PlaybackTick")],
					replay.get("PlaybackPaused") and replay.get("PlaybackTick") == saved["paused_tick"])
				key(KEY_P, true)
			elif step_frame == 15:
				key(KEY_P, false)
			elif step_frame == 25:
				check("P resumes the replay: tick %.2f -> %.2f" % [saved["paused_tick"], replay.get("PlaybackTick")],
					not replay.get("PlaybackPaused") and replay.get("PlaybackTick") > saved["paused_tick"])
				check("pausing and resuming leave the camera tracking the rider", spectator.get("Tracking"))
				next_step(2)
		2:
			# Fly forward with W for half a second. The camera tracks the rider until the key takes
			# effect, so the move starts where it was in the last frame it tracked.
			if step_frame <= 31 and spectator.get("Tracking"):
				saved["camera"] = spectator.global_transform
			if step_frame == 1:
				key(KEY_W, true)
			elif step_frame == 31:
				key(KEY_W, false)
			elif step_frame == 34:
				check("moving hands the camera to the player: tracking %s" % spectator.get("Tracking"),
					not spectator.get("Tracking"))
				var start: Transform3D = saved["camera"]
				var moved := spectator.global_position - start.origin
				var expected := -start.basis.z.normalized() * float(spectator.get("MoveSpeed")) * 30.0 / 60.0
				check("W moves the spectator camera forward: (%.2f, %.2f, %.2f) m, expected (%.2f, %.2f, %.2f) m" % [
					moved.x, moved.y, moved.z, expected.x, expected.y, expected.z], moved.distance_to(expected) < CAMERA_MOVE_TOLERANCE)
				saved["camera"] = spectator.global_transform
				key(KEY_E, true)
			elif step_frame == 64:
				key(KEY_E, false)
			elif step_frame == 67:
				var start: Transform3D = saved["camera"]
				var moved := spectator.global_position - start.origin
				var expected := Vector3.UP * float(spectator.get("MoveSpeed")) * 30.0 / 60.0
				check("E raises the spectator camera: (%.2f, %.2f, %.2f) m" % [moved.x, moved.y, moved.z],
					moved.distance_to(expected) < CAMERA_MOVE_TOLERANCE)
				next_step(3)
		3:
			# Turn with the right mouse button held.
			if step_frame == 1:
				saved["yaw"] = spectator.global_rotation.y
				var button := InputEventMouseButton.new()
				button.button_index = MOUSE_BUTTON_RIGHT
				button.pressed = true
				Input.parse_input_event(button)
			elif step_frame == 3:
				var motion := InputEventMouseMotion.new()
				motion.relative = Vector2(100.0, 0.0)
				Input.parse_input_event(motion)
			elif step_frame == 5:
				var button := InputEventMouseButton.new()
				button.button_index = MOUSE_BUTTON_RIGHT
				button.pressed = false
				Input.parse_input_event(button)
			elif step_frame == 7:
				var turned := wrapf(spectator.global_rotation.y - saved["yaw"], -PI, PI)
				var expected := -100.0 * float(spectator.get("LookSensitivity"))
				check("dragging with the right mouse button turns the camera: %.3f rad (expected %.3f)" % [turned, expected],
					absf(turned - expected) < 1e-3)
				# Look at the rider from the side for the screenshot.
				var target := rider.global_position + Vector3.UP * 0.6
				spectator.global_position = target + Vector3(4.0, 1.5, -1.0)
				spectator.look_at(target, Vector3.UP)
				next_step(4)
		4:
			# Wait for the replay to start over. The first frame shows the side view set in step 3.
			if step_frame == 1:
				shot("replay_%d" % run)
			if replay.get("Loops") >= 1:
				check("replay loops: back at tick %.1f of %d..%d" % [
					replay.get("PlaybackTick"), replay.get("FirstRecordedTick"), replay.get("LastRecordedTick")],
					replay.get("PlaybackTick") < float(replay.get("FirstRecordedTick")) + 3.0)
				next_step(5)
			elif step_frame > LOOP_TIMEOUT * 60.0:
				check("replay loops within %.0f s" % LOOP_TIMEOUT, false)
				next_step(5)
		5:
			# A few more frames of the second loop, then reset with R.
			if step_frame == 20:
				key(KEY_R, true)
			elif step_frame == 21:
				key(KEY_R, false)
			elif step_frame == 24:
				check_reset()
				run += 1
				begin("ride")
		6:
			# Second run, no input: the camera keeps the rider at rest framed while the last frame
			# holds, then the replay starts over and the camera pans over to the rider (on_replay_loop).
			if not saved.has("settled") and float(replay.get("PlaybackTick")) >= float(replay.get("LastRecordedTick")):
				saved["settled"] = step_frame
			if saved.has("settled") and step_frame == int(saved["settled"]) + 30:
				var hips := hips_position()
				var distance := spectator.global_position.distance_to(hips)
				var expected_fov := clampf(framing_fov(distance), float(spectator.get("MinFov")), float(spectator.get("MaxFov")))
				var moved := spectator.global_position.distance_to(replay.get("ReplayViewPosition"))
				check("camera settles on the rider at rest: hips %.4f view heights from the centre, zoom %.2f deg at %.2f m (expected %.2f deg), %.6f m from its place" % [
					off_centre(hips), spectator.fov, distance, expected_fov, moved],
					off_centre(hips) < SETTLED_VIEW_TOLERANCE and absf(spectator.fov - expected_fov) < FOV_TOLERANCE
					and moved < VIEW_POSITION_TOLERANCE)
			if loops_seen >= 1:
				check("camera settled before the replay started over", saved.has("settled") and step_frame > int(saved["settled"]) + 30)
				saved.erase("settled")
				next_step(7)
			elif step_frame > LOOP_TIMEOUT * 60.0:
				check("replay loops within %.0f s" % LOOP_TIMEOUT, false)
				next_step(7)
		7:
			# The pan over ends on the rider at the start of the replay; then W hands the camera to the
			# player and the view zooms back out to the board camera's field of view.
			if not saved.has("pan_done"):
				if not spectator.get("Panning"):
					saved["pan_done"] = step_frame
					saved["zoomed_fov"] = spectator.fov
					var hips := hips_position()
					check("pan over ends on the rider %d frames after the replay started over: hips %.3f view heights from the centre, zoom %.2f deg at %.2f m" % [
						step_frame, off_centre(hips), spectator.fov, spectator.global_position.distance_to(hips)],
						off_centre(hips) < TRACK_VIEW_TOLERANCE)
					key(KEY_W, true)
				elif step_frame > LOOP_TIMEOUT * 60.0:
					check("pan over ends within %.0f s" % LOOP_TIMEOUT, false)
					next_step(8)
			else:
				var since := step_frame - int(saved["pan_done"])
				if since == 2:
					key(KEY_W, false)
				elif since == 5:
					check("moving hands the camera to the player: tracking %s" % spectator.get("Tracking"), not spectator.get("Tracking"))
				elif since == 90:
					var view_fov: float = spectator.get("ViewFov")
					check("the view zooms back out once the player has the camera: %.2f deg, 1.5 s later %.2f deg (board camera %.2f deg)" % [
						saved["zoomed_fov"], spectator.fov, view_fov],
						float(saved["zoomed_fov"]) < view_fov - ZOOM_RANGE and absf(spectator.fov - view_fov) < 1.0)
					saved.erase("pan_done")
					next_step(8)
		8:
			# Second run: reset through R as well.
			if step_frame == 1:
				key(KEY_R, true)
			elif step_frame == 2:
				key(KEY_R, false)
			elif step_frame == 5:
				check_reset()
				run += 1
				begin("ride")
	forward_last = -spectator.global_basis.z
	camera_last = spectator.global_position
	return false


## Checks the spectator camera in the first frame after the replay started over.
func on_replay_loop() -> void:
	if spectator.get("Tracking"):
		var moved := spectator.global_position.distance_to(replay.get("ReplayViewPosition"))
		var turned := rad_to_deg((-spectator.global_basis.z).angle_to(forward_last))
		check("tracking camera pans over to the rider again when the replay starts over, from where it looks: panning %s, %.3f deg from the last view, %.6f m from its place" % [
			spectator.get("Panning"), turned, moved],
			spectator.get("Panning") and turned < AIM_TOLERANCE and moved < VIEW_POSITION_TOLERANCE)
	elif step == 2:
		print("   (the replay started over while the keys moved the camera; its staying put is not checked)")
	else:
		var moved := spectator.global_position.distance_to(camera_last)
		check("camera the player took stays put when the replay starts over: moved %.5f m" % moved, moved < 1e-4)


## Counts the frames the view takes to fade back in from black after the replay starts.
func measure_fade_in() -> void:
	if fade_in_done:
		return
	var opacity: float = hud.get("FadeOpacity")
	if opacity >= fade_last:
		fade_steady = false
	fade_last = opacity
	if step_frame == 18:
		shot("fade_in_%d" % run)
	if opacity > 0.0:
		fade_in_frames += 1
		return
	fade_in_done = true
	var expected := int(round(float(replay.get("FadeInSeconds")) * FPS))
	check("view fades back in over %.2f s, the opacity falling in every frame: %d frames (expected %d), steady %s" % [
		replay.get("FadeInSeconds"), fade_in_frames, expected, fade_steady],
		absi(fade_in_frames - expected) <= FADE_FRAME_TOLERANCE and fade_steady)


func next_step(next: int) -> void:
	step = next
	step_frame = 0


func compare_shown_tick() -> void:
	var tick: float = replay.get("PlaybackTick")
	if tick != floorf(tick):
		return
	var t := int(tick)
	if not rec_board.has(t):
		return
	compared += 1
	compare_errors["board"] = maxf(compare_errors["board"], board.global_position.distance_to(rec_board[t]))
	var deck_expected: Transform3D = rec_deck[t]
	compare_errors["deck"] = maxf(compare_errors["deck"], deck.global_position.distance_to(deck_expected.origin))
	for axis in 3:
		compare_errors["deck_axes"] = maxf(compare_errors["deck_axes"], deck.global_basis[axis].distance_to(deck_expected.basis[axis]))
	compare_pitch = maxf(compare_pitch, rad_to_deg((deck.global_basis.x).angle_to(-board.global_basis.z)))
	compare_errors["rider"] = maxf(compare_errors["rider"], rider.global_position.distance_to((rec_rider[t] as Transform3D).origin))
	compare_errors["car"] = maxf(compare_errors["car"], car.global_position.distance_to(rec_car[t]))
	compare_errors["pedestrian"] = maxf(compare_errors["pedestrian"], pedestrian.global_position.distance_to(rec_pedestrian_position[t]))
	var bin_expected: Transform3D = rec_bin[t]
	compare_errors["bin"] = maxf(compare_errors["bin"], bin.global_position.distance_to(bin_expected.origin))
	for axis in 3:
		compare_errors["bin_axes"] = maxf(compare_errors["bin_axes"], bin.global_basis[axis].distance_to(bin_expected.basis[axis]))
	if rec_head.has(t):
		compare_head_frames += 1
		var head := skeleton.global_transform * skeleton.get_bone_global_pose(head_bone).origin
		compare_errors["head"] = maxf(compare_errors["head"], head.distance_to(rec_head[t]))
	if rec_pedestrian_bone.has(t) and t < int(replay.get("LastRecordedTick")):
		compare_pedestrian_frames += 1
		var expected: Quaternion = rec_pedestrian_bone[t]
		var shown := pedestrian_skeleton.get_bone_pose_rotation(pedestrian_bone)
		var difference := shown - expected if shown.dot(expected) >= 0.0 else shown + expected
		compare_errors["bone"] = maxf(compare_errors["bone"], maxf(maxf(absf(difference.x), absf(difference.y)), maxf(absf(difference.z), absf(difference.w))))


func check_reset() -> void:
	var player := rider.get_node("RiderAnimationPlayer") as AnimationPlayer
	var ik := skeleton.get_node("RiderLegIK") as SkeletonModifier3D
	var simulator := pedestrian_skeleton.find_children("*", "PhysicalBoneSimulator3D", true, false)[0] as SkeletonModifier3D
	print("== run %d: reset" % run)
	check("tree runs again", not paused)
	check("state Riding", replay.get("StateName") == "Riding")
	check("board no longer crashed", not board.get("IsCrashed"))
	check("board back at the start: %.3f m away" % board.global_position.distance_to(respawn.global_position),
		board.global_position.distance_to(respawn.global_position) < 0.3)
	check("board level: pitch %.4f deg" % rad_to_deg(float(board.get("ShownDeckPitch"))), board.get("ShownDeckPitch") == 0.0)
	check("ragdoll inactive, %d bodies left" % ragdoll.get_child_count(), not ragdoll.get("Active") and ragdoll.get_child_count() == 0)
	check("rider back on the board", not rider.top_level and rider.transform.is_equal_approx(rider_rest))
	check("rider animated: %s playing %s" % [player.active, player.current_animation], player.active and player.is_playing())
	check("leg IK active", ik.active)
	check("board camera current", board_camera.current and not spectator.current)
	check("spectator camera no longer tracking", not spectator.get("Tracking"))
	check("view clear: fade opacity %.3f (shown %.3f)" % [replay.get("FadeOpacity"), hud.get("FadeOpacity")],
		float(replay.get("FadeOpacity")) == 0.0 and float(hud.get("FadeOpacity")) == 0.0)
	check("car sync to physics restored", car.get("sync_to_physics"))
	check("pedestrian bone simulator influence restored: %.2f" % simulator.influence, simulator.influence == 1.0)
	check("recording restarted: %d frames" % replay.get("FrameCount"), int(replay.get("FrameCount")) <= 4)
	rec_board.clear()
	rec_deck.clear()
	rec_rider.clear()
	rec_head.clear()
	rec_car.clear()
	rec_pedestrian_position.clear()
	rec_pedestrian_bone.clear()
	rec_bin.clear()
	stand_bin()
	compare_pitch = 0.0
	frames_before_crash = 0
	fall_ticks = 0
	max_gap = 0.0
	max_gap_segment = ""
	max_over = 0.0
	max_over_text = ""
	strained_until = 0
	max_follow = 0.0


func key(code: Key, pressed: bool) -> void:
	var event := InputEventKey.new()
	event.keycode = code
	event.physical_keycode = code
	event.pressed = pressed
	Input.parse_input_event(event)


## Saves the last frame drawn as a screenshot when there is a directory for them; returns it when rendering.
func shot(name: String) -> Image:
	if not rendering:
		return null
	var image := root.get_texture().get_image()
	if shots_dir != "":
		var path := shots_dir.path_join("%s%s.png" % [name, "_hulls" if draw_hulls else ""])
		image.save_png(path)
		print("   saved ", path)
	return image


## Fraction of an image, sampled every 8 pixels, darker than 5 % luminance.
func dark_fraction(image: Image) -> float:
	var dark := 0
	var total := 0
	for y in range(0, image.get_height(), 8):
		for x in range(0, image.get_width(), 8):
			total += 1
			if image.get_pixel(x, y).get_luminance() < 0.05:
				dark += 1
	return float(dark) / maxf(float(total), 1.0)


func check(text: String, ok: bool) -> void:
	print("   %s %s" % ["ok  " if ok else "FAIL", text])
	if not ok:
		failures += 1


func finish() -> bool:
	print("%s: %d failed checks" % ["FAIL" if failures > 0 else "PASS", failures])
	quit(1 if failures > 0 else 0)
	return true

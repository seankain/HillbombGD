extends SceneTree

## Headless check of the crash ragdoll and the crash replay (RiderRagdoll, CrashReplay) in
## BoardController.tscn.
##
## Builds a slope that ends at a wall, with a car that this script drives and a pedestrian beside
## the run, and lets the board roll into the wall twice. Checks that:
## - the recording keeps CrashReplay.PreCrashSeconds of riding;
## - the crash turns the rider into a ragdoll of fitted convex hulls whose joints start closed and
##   within their limits; the skeleton follows the bodies;
## - the joints give no more than a bound through the impact, and are closed and within their
##   limits once the ragdoll is at rest;
## - the ragdoll comes to rest, the tree pauses and the replay starts in the spectator camera;
## - the replay shows the recorded board, rider, car and pedestrian at the ticks it plays;
## - until the first look or move input the spectator camera follows the rider from behind, along
##   the board's travel at the crash, at the set distance and height, keeping the rider in view;
##   pausing does not stop it, moving does; when the replay starts over it cuts back to the rider,
##   and a camera the player has taken stays where it is;
## - the replay pauses and resumes (P) and loops; the spectator camera moves (W, E) and turns (mouse);
## - Reset (R) ends the replay: the tree runs, the board is back at the start with the rider on it,
##   animated and with its leg IK, and the car and the pedestrian have their settings back;
## - a second crash is recorded and replayed the same way.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/crash_replay_check.gd
## With a display, "-- --shots=<directory>" also saves screenshots there, and "-- --hulls" draws
## the collision shapes. "-- --trace" prints the joint angles at the crash and the ragdoll's motion
## and joints in every step of a fall.
## Exits with code 1 if a check fails.

const SCENE := "res://assets/Scenes/BoardController.tscn"
const CAR_SCENE := "res://assets/Scenes/NpcCar.tscn"
const PEDESTRIAN_SCENE := "res://assets/models/Npcs/HumanNpc.tscn"

const SLOPE_DEG := 14.0
const SLOPE_LENGTH := 60.0 # m
const SLOPE_WIDTH := 14.0 # m
const START_AT := 1.5 # m down the slope
const WALL_AT := 26.0 # m down the slope
const CAR_SPEED := 2.0 # m/s along the slope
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
# At rest the joints hold: a wrong axis or sign would leave them far outside their limits.
const REST_GAP_TOLERANCE := 0.01 # m
const REST_ANGLE_TOLERANCE := 5.0 # degrees past a limit
const SKELETON_FOLLOW_TOLERANCE := 0.03 # m, the Head body's origin against the Head bone
const REPLAY_POSITION_TOLERANCE := 1e-4 # m
const REPLAY_BONE_TOLERANCE := 1e-3 # m
const REPLAY_ROTATION_TOLERANCE := 1e-3 # quaternion component
const CAMERA_MOVE_TOLERANCE := 0.02 # m
const FOLLOW_TOLERANCE := 0.01 # m, the follow offset and the focus on the hips once settled
const FOLLOW_HEADING_TOLERANCE := 3.0 # degrees, the camera's heading against the board's travel
const FOLLOW_VIEW_TOLERANCE := 0.25 # the hips' distance from the view centre, in view heights

var shots_dir := ""
var draw_hulls := false
var trace := false

var board: CharacterBody3D
var replay: Node
var ragdoll: Node
var rider: Node3D
var skeleton: Skeleton3D
var spectator: Camera3D
var board_camera: Camera3D
var car: Node3D
var pedestrian: Node3D
var pedestrian_skeleton: Skeleton3D
var pedestrian_bone := 0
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
var rec_rider := {}
var rec_head := {}
var rec_car := {}
var rec_pedestrian_position := {}
var rec_pedestrian_bone := {}
var crash_tick := -1
var frames_before_crash := 0

# Fall statistics.
var fall_ticks := 0
var max_gap := 0.0
var max_gap_segment := ""
var max_over := 0.0
var max_over_text := ""
var max_follow := 0.0

# Replay comparison.
var compared := 0
var compare_errors := {"board": 0.0, "rider": 0.0, "head": 0.0, "car": 0.0, "pedestrian": 0.0, "bone": 0.0}
var compare_head_frames := 0
var compare_pedestrian_frames := 0
var step := 0
var step_frame := 0
var saved := {}

# Spectator camera following the rider.
var follow_frames := 0
var follow_lost := 0
var follow_view_max := 0.0
var follow_first := {}
var follow_at_crash := {}
var loops_seen := 0
var camera_last := Vector3.ZERO


func _initialize() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--shots="):
			shots_dir = arg.substr(8)
		elif arg == "--hulls":
			draw_hulls = true
		elif arg == "--trace":
			trace = true
	if DisplayServer.get_name() == "headless":
		shots_dir = ""
	debug_collisions_hint = draw_hulls

	build_world()
	board = (load(SCENE) as PackedScene).instantiate() as CharacterBody3D
	board.position = respawn.position
	root.add_child(board)
	replay = board.get_node("CrashReplay")
	ragdoll = board.get_node("RiderRagdoll")
	rider = board.get_node("Rider") as Node3D
	rider_rest = rider.transform
	spectator = board.get_node("CrashReplay/SpectatorCamera") as Camera3D
	board_camera = board.get_node("CameraController/Camera3D") as Camera3D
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
	car.global_transform = Transform3D(Basis.IDENTITY, slope_point(car_s) + Vector3(-5.0, 0.7, 0.0))


## Runs in every physics step after CrashReplay has recorded it.
func _after_physics_step() -> void:
	if paused:
		return
	var tick: int = replay.get("LastRecordedTick")
	var state: String = replay.get("StateName")
	if tick >= 0 and state != "Replaying":
		rec_board[tick] = board.global_position
		rec_rider[tick] = rider.global_transform
		rec_car[tick] = car.global_position
		rec_pedestrian_position[tick] = pedestrian.global_position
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
		max_follow = maxf(max_follow, head.distance_to(head_body.global_position))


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
			if replay.get("StateName") == "Replaying":
				on_replay_started()
				begin("replay")
			elif phase_time > FALL_TIMEOUT:
				check("replay within %.0f s of the crash" % FALL_TIMEOUT, false)
				return finish()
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
	saved["crash_frame"] = frame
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


func on_replay_started() -> void:
	var fall_seconds := fall_ticks / float(Engine.physics_ticks_per_second)
	print("== run %d: replay of %.2f s (%d frames), fall %.2f s, timed out %s" % [
		run, replay.get("RecordedSeconds"), replay.get("FrameCount"), fall_seconds, replay.get("FallTimedOut")])
	check("ragdoll came to rest before the time limit", not replay.get("FallTimedOut"))
	check("joints hold through the impact: largest gap %.4f m (%s)" % [max_gap, max_gap_segment], max_gap < IMPACT_GAP_TOLERANCE)
	check("joints hold through the impact: largest excess %.2f deg %s" % [max_over, max_over_text],
		max_over < IMPACT_ANGLE_TOLERANCE)
	var rest := joint_errors()
	check("joints closed at rest: largest gap %.4f m" % rest["gap"], rest["gap"] < REST_GAP_TOLERANCE)
	check("joints within their limits at rest: largest excess %.2f deg %s" % [rest["over"], rest["text"]],
		rest["over"] < REST_ANGLE_TOLERANCE)
	check("skeleton follows the bodies: Head bone %.4f m from its body at most" % max_follow, max_follow < SKELETON_FOLLOW_TOLERANCE)
	# The step that starts the replay is recorded too, before CrashReplay pauses the tree.
	var expected_frames := frames_before_crash + fall_ticks + 1
	check("recording holds the riding and the fall: %d frames (%d + %d + 1)" % [replay.get("FrameCount"), frames_before_crash, fall_ticks],
		replay.get("FrameCount") == expected_frames)
	check("first frame is %d s before the crash" % replay.get("PreCrashSeconds"),
		crash_tick - int(replay.get("FirstRecordedTick")) == frames_before_crash)
	check("tree paused", paused)
	check("spectator camera current", spectator.current)
	check("cars and pedestrians recorded: %d" % replay.get("RecordedActorCount"), replay.get("RecordedActorCount") == 2)
	check("car sync to physics off during the replay", not car.get("sync_to_physics"))
	check("spectator camera follows the rider", spectator.get("Following"))
	shot("rest_%d" % run)
	compared = 0
	compare_head_frames = 0
	compare_pedestrian_frames = 0
	for key in compare_errors:
		compare_errors[key] = 0.0
	follow_frames = 0
	follow_lost = 0
	follow_view_max = 0.0
	follow_first = {}
	follow_at_crash = {}
	loops_seen = 0
	camera_last = spectator.global_position


## The rider's hips in world space, as shown now.
func hips_position() -> Vector3:
	return skeleton.global_transform * skeleton.get_bone_global_pose(hips_bone).origin


## The spectator camera's offset from the point it follows, against the set distance and height:
## the larger of the two errors, m.
func follow_offset_error() -> float:
	var focus: Vector3 = spectator.get("FollowFocus")
	var offset := spectator.global_position - focus
	var horizontal := Vector2(offset.x, offset.z).length()
	return maxf(absf(horizontal - float(spectator.get("FollowDistance"))), absf(offset.y - float(spectator.get("FollowHeight"))))


## Follow measurements for one replay frame: whether the camera follows, how far from the view
## centre the hips are, and where camera and hips are at the first frame and at the crash.
func measure_follow() -> void:
	var tick := int(replay.get("PlaybackTick"))
	var hips := hips_position()
	if not spectator.get("Following"):
		follow_lost += 1
		return
	follow_frames += 1
	var view_size := root.get_visible_rect().size
	var off_centre := 1.0
	if not spectator.is_position_behind(hips):
		off_centre = (spectator.unproject_position(hips) - view_size * 0.5).length() / view_size.y
	follow_view_max = maxf(follow_view_max, off_centre)
	if follow_first.is_empty():
		follow_first = {"camera": spectator.global_position, "hips": hips}
	if tick == crash_tick:
		follow_at_crash = {"camera": spectator.global_position, "hips": hips, "basis": spectator.global_basis}


## Checks the follow camera over the riding and the first second of the fall.
func check_follow() -> void:
	check("spectator camera follows the rider in every frame before any input: %d of %d" % [
		follow_frames, follow_frames + follow_lost], follow_lost == 0 and follow_frames > 0)
	check("rider in view while followed: hips at most %.2f view heights from the centre" % follow_view_max,
		follow_view_max < FOLLOW_VIEW_TOLERANCE)
	if follow_at_crash.is_empty() or follow_first.is_empty():
		check("followed frames include the crash", false)
		return
	var camera_moved: float = (follow_at_crash["camera"] - follow_first["camera"]).length()
	var hips_moved: float = (follow_at_crash["hips"] - follow_first["hips"]).length()
	check("camera travels with the rider up to the crash: %.2f m, hips %.2f m" % [camera_moved, hips_moved],
		hips_moved > 10.0 and camera_moved > 0.9 * hips_moved and camera_moved < 1.02 * hips_moved)
	var travel: Vector3 = rec_board[crash_tick - 1] - rec_board[crash_tick - 2]
	var forward: Vector3 = -(follow_at_crash["basis"] as Basis).z
	var heading_error := rad_to_deg(Vector2(travel.x, travel.z).angle_to(Vector2(forward.x, forward.z)))
	check("camera looks along the board's travel at the crash: %.2f deg off" % absf(heading_error),
		absf(heading_error) < FOLLOW_HEADING_TOLERANCE)
	check("camera at the set distance and height from its focus: error %.5f m" % follow_offset_error(),
		follow_offset_error() < 1e-3)


## Steps through the replay checks, one frame at a time.
func run_replay_steps() -> bool:
	step_frame += 1
	var loops: int = replay.get("Loops")
	if loops > loops_seen:
		loops_seen = loops
		on_replay_loop()
	match step:
		0:
			# The tick shown is the one CrashReplay applied in the previous frame. Compare the riding
			# and the first second of the fall, and watch the camera follow the rider through them.
			compare_shown_tick()
			measure_follow()
			if run == 0 and shots_dir != "":
				# The follow camera's view of the ride and the fall.
				var since_crash := int(replay.get("PlaybackTick")) - crash_tick
				if since_crash in [-120, -30, 0, 6, 12, 18, 24, 30, 45, 60]:
					shot("follow_%s%03d" % ["m" if since_crash < 0 else "p", absi(since_crash)])
			var compare_to := mini(crash_tick + 60, int(replay.get("LastRecordedTick")))
			if float(replay.get("PlaybackTick")) >= compare_to or replay.get("Loops") > 0:
				print("   compared %d replay frames (%d of the fall, %d with the pedestrian's bone)" % [
					compared, compare_head_frames, compare_pedestrian_frames])
				check("replay shows the recorded board: largest error %.6f m" % compare_errors["board"],
					compare_errors["board"] < REPLAY_POSITION_TOLERANCE)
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
				check_follow()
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
				check("pausing and resuming leave the camera following the rider", spectator.get("Following"))
				next_step(2)
		2:
			# Fly forward with W for half a second. The camera follows the rider until the key takes
			# effect, so the move starts where it was in the last frame it followed.
			if step_frame <= 31 and spectator.get("Following"):
				saved["camera"] = spectator.global_transform
			if step_frame == 1:
				key(KEY_W, true)
			elif step_frame == 31:
				key(KEY_W, false)
			elif step_frame == 34:
				check("moving hands the camera to the player: following %s" % spectator.get("Following"),
					not spectator.get("Following"))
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
			# Second run, no input: the camera settles behind the rider at rest while the last frame
			# holds, then the replay starts over (checked in on_replay_loop).
			if not saved.has("settled") and float(replay.get("PlaybackTick")) >= float(replay.get("LastRecordedTick")):
				saved["settled"] = step_frame
			if saved.has("settled") and step_frame == int(saved["settled"]) + 30:
				var focus_error: float = (spectator.get("FollowFocus") as Vector3).distance_to(hips_position())
				check("camera settles behind the rider at rest: focus %.5f m from the hips, offset error %.5f m" % [
					focus_error, follow_offset_error()], focus_error < FOLLOW_TOLERANCE and follow_offset_error() < 1e-3)
			if loops_seen >= 1:
				check("camera settled before the replay started over", saved.has("settled") and step_frame > int(saved["settled"]) + 30)
				saved.erase("settled")
				next_step(7)
			elif step_frame > LOOP_TIMEOUT * 60.0:
				check("replay loops within %.0f s" % LOOP_TIMEOUT, false)
				next_step(7)
		7:
			# Second run: reset through R as well.
			if step_frame == 1:
				key(KEY_R, true)
			elif step_frame == 2:
				key(KEY_R, false)
			elif step_frame == 5:
				check_reset()
				phase = "done"
	camera_last = spectator.global_position
	return false


## Checks the spectator camera in the first frame after the replay started over.
func on_replay_loop() -> void:
	if spectator.get("Following"):
		var focus_error: float = (spectator.get("FollowFocus") as Vector3).distance_to(hips_position())
		check("following camera cuts back to the rider when the replay starts over: focus %.5f m from the hips" % focus_error,
			focus_error < FOLLOW_TOLERANCE and follow_offset_error() < 1e-3)
	elif step == 2:
		print("   (the replay started over while the keys moved the camera; its staying put is not checked)")
	else:
		var moved := spectator.global_position.distance_to(camera_last)
		check("camera the player took stays put when the replay starts over: moved %.5f m" % moved, moved < 1e-4)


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
	compare_errors["rider"] = maxf(compare_errors["rider"], rider.global_position.distance_to((rec_rider[t] as Transform3D).origin))
	compare_errors["car"] = maxf(compare_errors["car"], car.global_position.distance_to(rec_car[t]))
	compare_errors["pedestrian"] = maxf(compare_errors["pedestrian"], pedestrian.global_position.distance_to(rec_pedestrian_position[t]))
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
	check("ragdoll inactive, %d bodies left" % ragdoll.get_child_count(), not ragdoll.get("Active") and ragdoll.get_child_count() == 0)
	check("rider back on the board", not rider.top_level and rider.transform.is_equal_approx(rider_rest))
	check("rider animated: %s playing %s" % [player.active, player.current_animation], player.active and player.is_playing())
	check("leg IK active", ik.active)
	check("board camera current", board_camera.current and not spectator.current)
	check("spectator camera no longer following", not spectator.get("Following"))
	check("car sync to physics restored", car.get("sync_to_physics"))
	check("pedestrian bone simulator influence restored: %.2f" % simulator.influence, simulator.influence == 1.0)
	check("recording restarted: %d frames" % replay.get("FrameCount"), int(replay.get("FrameCount")) <= 4)
	rec_board.clear()
	rec_rider.clear()
	rec_head.clear()
	rec_car.clear()
	rec_pedestrian_position.clear()
	rec_pedestrian_bone.clear()
	frames_before_crash = 0
	fall_ticks = 0
	max_gap = 0.0
	max_gap_segment = ""
	max_over = 0.0
	max_over_text = ""
	max_follow = 0.0


func key(code: Key, pressed: bool) -> void:
	var event := InputEventKey.new()
	event.keycode = code
	event.physical_keycode = code
	event.pressed = pressed
	Input.parse_input_event(event)


func shot(name: String) -> void:
	if shots_dir == "":
		return
	var image := root.get_texture().get_image()
	var path := shots_dir.path_join("%s%s.png" % [name, "_hulls" if draw_hulls else ""])
	image.save_png(path)
	print("   saved ", path)


func check(text: String, ok: bool) -> void:
	print("   %s %s" % ["ok  " if ok else "FAIL", text])
	if not ok:
		failures += 1


func finish() -> bool:
	print("%s: %d failed checks" % ["FAIL" if failures > 0 else "PASS", failures])
	quit(1 if failures > 0 else 0)
	return true

extends SceneTree

## Headless handling measurements of BoardController on a synthetic slope.
##
## Builds a 17° plane (2 km along the fall line, no props), spawns
## BoardController.tscn with the level's overrides, plays a scripted input and
## writes one CSV row per physics step.
##
## Run from the project root:
##   godot --headless --fixed-fps 60 --path . -s res://tools/speed_feel/board_sim.gd -- <scenario> <out.csv> [setup.tres]
##
## Scenarios (input starts once speed has built up):
##   straight   no input
##   step       full right for 1.5 s at t = 12 s
##   step_slow  full right for 1.5 s at t = 3 s
##   tap        full right for 0.15 s at t = 12 s
##   slalom     alternating full left/right every second from t = 8 s
##   slide      powerslide to the right from t = 12 s to t = 15 s
##   tuck       forward input held from the start, no steering
##
## Columns: lat_acc is the measured acceleration across the direction of travel,
## positive to the right; lean_deg is the rider's balance lean, deck_deg the deck
## tilt and hip_m the rider's hip shift, positive to the right; yaw_deg is the
## direction of travel; view_turn_deg is the angle by which the chase camera
## turned since the row before.

const SLOPE_DEG := 17.0
const DURATION := 20.0

var board: Node3D
var camera: Camera3D
var t := 0.0
var scenario := "straight"
var out_path := ""
var rows: Array[String] = []
var prev_velocity := Vector3.ZERO
var prev_yaw := 0.0
var prev_view := Basis.IDENTITY


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	if args.size() > 0:
		scenario = args[0]
	if args.size() > 1:
		out_path = args[1]

	var world := Node3D.new()
	root.add_child(world)

	var slope := StaticBody3D.new()
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(400, 1, 2000)
	shape.shape = box
	slope.add_child(shape)
	slope.rotation_degrees = Vector3(SLOPE_DEG, 0, 0)
	# The top surface passes through the origin and descends toward +Z.
	slope.position = Vector3(0, -0.5 / cos(deg_to_rad(SLOPE_DEG)), 0)
	world.add_child(slope)

	var z0 := -800.0 * cos(deg_to_rad(SLOPE_DEG))
	var respawn := Node3D.new()
	respawn.add_to_group("Respawn")
	respawn.position = Vector3(0, -z0 * tan(deg_to_rad(SLOPE_DEG)) + 1.0, z0)
	world.add_child(respawn)

	var scene: PackedScene = load("res://assets/Scenes/BoardController.tscn")
	board = scene.instantiate()
	if args.size() > 2:
		board.set("Setup", load(args[2]))
	# The overrides of the BoardController instance in level.tscn.
	board.set("floor_stop_on_slope", false)
	board.set("SlideYawAngleDeg", 90.0)
	board.set("RollingResistance", 0.0)
	board.position = Vector3(0, -z0 * tan(deg_to_rad(SLOPE_DEG)) + 0.2, z0)
	world.add_child(board)
	camera = board.get_node("CameraController/Camera3D")

	rows.append("t,x,y,z,speed,yaw_deg,yaw_rate_dps,lat_acc,lean_deg,deck_deg,grounded,skidding,sliding,input,hip_m,view_turn_deg")


func steer_input(time: float) -> float:
	match scenario:
		"step":
			return 1.0 if time >= 12.0 and time < 13.5 else 0.0
		"step_slow":
			return 1.0 if time >= 3.0 and time < 4.5 else 0.0
		"tap":
			return 1.0 if time >= 12.0 and time < 12.15 else 0.0
		"slalom":
			if time < 8.0:
				return 0.0
			return 1.0 if fmod(time - 8.0, 2.0) < 1.0 else -1.0
		"slide":
			return 1.0 if time >= 12.0 and time < 15.0 else 0.0
	return 0.0


func _physics_process(delta: float) -> bool:
	var u := steer_input(t)
	Input.action_release("Left")
	Input.action_release("Right")
	Input.action_release("SpeedRotate")
	if u > 0.0:
		Input.action_press("Right", u)
	elif u < 0.0:
		Input.action_press("Left", -u)
	if scenario == "slide" and u != 0.0:
		Input.action_press("SpeedRotate")
	if scenario == "tuck":
		Input.action_press("Forward")

	var yaw: float = board.get("TravelYaw")
	var velocity: Vector3 = board.velocity
	var acceleration := (velocity - prev_velocity) / delta if t > 0.0 else Vector3.ZERO
	var forward := Vector3(sin(yaw), 0.0, cos(yaw))
	var right := forward.cross(Vector3.UP)
	var yaw_rate := wrapf(yaw - prev_yaw, -PI, PI) / delta if t > 0.0 else 0.0
	# The sine of the turn; an angle between quaternions is too coarse for turns this small.
	var view := camera.global_basis.orthonormalized()
	var turn := 0.5 * (prev_view.x.cross(view.x) + prev_view.y.cross(view.y) + prev_view.z.cross(view.z)).length()
	var p: Vector3 = board.global_position
	rows.append("%.4f,%.3f,%.3f,%.3f,%.4f,%.3f,%.3f,%.4f,%.3f,%.3f,%d,%d,%d,%.2f,%.4f,%.4f" % [
		t, p.x, p.y, p.z, board.get("Speed"), rad_to_deg(yaw), rad_to_deg(yaw_rate),
		acceleration.dot(right), rad_to_deg(board.get("LeanAngle")), rad_to_deg(board.get("DeckTilt")),
		int(board.get("Grounded")), int(board.get("IsSkidding")), int(board.get("IsSliding")), u,
		board.get("HipShift"), rad_to_deg(asin(minf(turn, 1.0)))])
	prev_velocity = velocity
	prev_yaw = yaw
	prev_view = view

	t += delta
	if t >= DURATION:
		var file := FileAccess.open(out_path, FileAccess.WRITE)
		file.store_string("\n".join(rows) + "\n")
		file.close()
		quit()
	return false

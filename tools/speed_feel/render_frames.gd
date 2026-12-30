extends SceneTree

## Renders frames of level.tscn with scripted input, for comparing camera setups.
##
## Writes shot_<t>s.png at t = 2, 6, 9 and 11 s, eight consecutive frames
## burst_00..07.png from t = 12 s (the input of optical_flow.py) and frames.csv
## with the board's speed and position at each saved frame. The chunk seed is
## fixed, so runs follow the same trajectory when the input is the same.
##
## Run from the project root with a display (xvfb-run works):
##   godot --path . --resolution 1280x720 --fixed-fps 60 -s res://tools/speed_feel/render_frames.gd -- <out_dir> [straight|carve|tuck]
##
## Options, as environment variables set to 1 unless noted:
##   OLD_CAMERA        emulate the camera before the chase camera: fixed world
##                     offset (0, 1.5, -3) looking +Z, 30 % lerp per step, 75° FOV
##   NO_SHAKE          disable camera shake
##   NO_BLUR           keep the edges of the view sharp at speed
##   NO_NPCS           remove traffic, pedestrians and movable obstacles, which spawn differently
##                     every run
##   HIDE_HUD          hide the debug HUD
##   ROAD_TEXTURE      test only: world-space noise texture on the street meshes
##   CAM_SLOPE_FOLLOW  value for CameraController.SlopeLookFollow, e.g. 0.5
##   EXTRA_SHOTS       more shot times in seconds, comma separated, e.g. 9.5,10

const DURATION := 13.0
const BURST_START := 12.0
const BURST_LENGTH := 8

var level: Node
var board: Node3D
var t := 0.0
var frame := 0
var out_dir := ""
var scenario := "straight"
var log_rows: Array[String] = ["frame,t,speed,x,y,z"]
var shots := {}
var old_camera := false
var old_camera_position := Vector3.ZERO
var camera: Camera3D
var remove_npcs := false


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	out_dir = args[0]
	if args.size() > 1:
		scenario = args[1]

	seed(12345)
	var scene: PackedScene = load("res://assets/Scenes/level.tscn")
	level = scene.instantiate()
	level.get_node("HillChunks").set("RunSeed", 777)
	root.add_child(level)
	board = level.get_node("BoardController")

	var camera_controller := board.get_node("CameraController")
	if OS.get_environment("NO_SHAKE") == "1":
		camera_controller.set("ShakeEnabled", false)
	if OS.get_environment("NO_BLUR") == "1":
		camera_controller.set("Blur", null)
	if OS.get_environment("CAM_SLOPE_FOLLOW") != "":
		camera_controller.set("SlopeLookFollow", float(OS.get_environment("CAM_SLOPE_FOLLOW")))
	if OS.get_environment("HIDE_HUD") == "1":
		level.get_node("DebugUI").visible = false
	if OS.get_environment("ROAD_TEXTURE") == "1":
		apply_road_texture()
	if OS.get_environment("OLD_CAMERA") == "1":
		old_camera = true
		camera_controller.process_mode = Node.PROCESS_MODE_DISABLED
		camera = camera_controller.get_node("Camera3D")
		camera.fov = 75.0
	remove_npcs = OS.get_environment("NO_NPCS") == "1"
	if scenario == "tuck":
		Input.action_press("Forward")

	var shot_times := [2.0, 6.0, 9.0, 11.0]
	if OS.get_environment("EXTRA_SHOTS") != "":
		for value in OS.get_environment("EXTRA_SHOTS").split(","):
			shot_times.append(float(value))
	for time in shot_times:
		shots[int(round(time * 60.0))] = "shot_%04.1fs" % time
	for i in range(BURST_LENGTH):
		shots[int(round(BURST_START * 60.0)) + i] = "burst_%02d" % i


func apply_road_texture() -> void:
	var noise := FastNoiseLite.new()
	noise.noise_type = FastNoiseLite.TYPE_SIMPLEX
	noise.frequency = 0.08
	var texture := NoiseTexture2D.new()
	texture.width = 512
	texture.height = 512
	texture.seamless = true
	texture.noise = noise
	var material := StandardMaterial3D.new()
	material.albedo_texture = texture
	material.albedo_color = Color(0.55, 0.55, 0.58)
	material.uv1_triplanar = true
	material.uv1_world_triplanar = true
	material.uv1_scale = Vector3(0.25, 0.25, 0.25)
	for chunk in level.get_node("HillChunks").get_children():
		var street := chunk.get_node_or_null("Street")
		if street == null:
			continue
		for mesh in street.find_children("*", "MeshInstance3D", true, false):
			mesh.material_override = material


func steer_input(time: float) -> float:
	if scenario == "carve" and time >= 9.0 and time < 10.0:
		return 1.0
	return 0.0


func _process(delta: float) -> bool:
	if old_camera:
		old_camera_position = old_camera_position.lerp(board.position, 0.3)
		camera.global_transform = Transform3D(Basis(Vector3.UP, PI), old_camera_position + Vector3(0, 1.5, -3))
	if remove_npcs:
		for npc in get_nodes_in_group("MovableObstacles"):
			npc.visible = false
			npc.process_mode = Node.PROCESS_MODE_DISABLED
			if npc is CollisionObject3D:
				npc.collision_layer = 0
				npc.collision_mask = 0

	var u := steer_input(t)
	Input.action_release("Left")
	Input.action_release("Right")
	if u > 0.0:
		Input.action_press("Right", u)
	elif u < 0.0:
		Input.action_press("Left", -u)

	if shots.has(frame):
		var image := root.get_viewport().get_texture().get_image()
		image.save_png("%s/%s.png" % [out_dir, shots[frame]])
		var p: Vector3 = board.global_position
		log_rows.append("%d,%.3f,%.3f,%.2f,%.2f,%.2f" % [frame, t, board.get("Speed"), p.x, p.y, p.z])

	frame += 1
	t += delta
	if t >= DURATION:
		var file := FileAccess.open(out_dir + "/frames.csv", FileAccess.WRITE)
		file.store_string("\n".join(log_rows) + "\n")
		file.close()
		quit()
	return false

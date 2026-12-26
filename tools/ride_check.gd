extends SceneTree

## Base of the checks that ride BoardController.tscn with scripted input: a board on a plane, the
## rider's pose as it is drawn, and the count of failed checks. A check extends this script and runs
## its parts in run_checks(); the exit code is 1 if one fails.

const BOARD_SCENE := "res://assets/Scenes/BoardController.tscn"
const TIMEOUT := 20000 # steps, for all checks of a script together
const STEP := 1.0 / 60.0 # s
const STREET_SLOPE := 17.0 # degrees, as in level.tscn

const RIDING := 0 # RiderStance
const PUSHING := 1
const TUCKED := 2

const CROUCHED_HIPS := Vector2(0.12, 0.26) # m, the hips in the clip "Cruise" below those in the riding stance
const CROUCHED_FEET := 0.09 # m, the feet in it from their places in the riding stance, as it is wider

var failures := 0
var steps := 0
var stage: Node3D
var board: CharacterBody3D
var player: AnimationPlayer
var skeleton: Skeleton3D
var shown: Array[Transform3D] = [] # bone poses as drawn, after the leg IK, in the board's space
var standing: Array[Transform3D] = [] # the same in the riding stance


## The parts of a check.
func run_checks() -> void:
	pass


func _initialize() -> void:
	await physics_frame
	await run_checks()
	print("%s: %d failed checks" % ["FAIL" if failures > 0 else "PASS", failures])
	quit(1 if failures > 0 else 0)


func _physics_process(_delta: float) -> bool:
	steps += 1
	if steps > TIMEOUT:
		print("FAIL: not finished after %d steps" % TIMEOUT)
		quit(1)
	return false


func check(text: String, ok: bool) -> void:
	print("   %s %s" % ["ok  " if ok else "FAIL", text])
	if not ok:
		failures += 1


## A new board at rest in the riding stance on a plane that descends toward +Z, or on a ledge of the
## given height and length on it.
func start(slope_deg: float, ledge_height := 0.0, ledge_length := 0.0) -> void:
	await clear_stage()
	var tilt := Basis(Vector3.RIGHT, deg_to_rad(slope_deg))
	add_box(Vector3(400.0, 1.0, 1000.0), Transform3D(tilt, tilt * Vector3(0.0, -0.5, 450.0)))
	if ledge_height > 0.0:
		add_box(Vector3(4.0, ledge_height, ledge_length + 2.0), Transform3D(tilt, tilt * Vector3(0.0, 0.5 * ledge_height, 0.5 * ledge_length - 1.0)))

	board = add_board(Vector3(0.0, ledge_height + 0.11, 0.0))
	player = board.get_node("Rider/RiderAnimationPlayer") as AnimationPlayer
	skeleton = board.find_children("*", "Skeleton3D", true, false)[0] as Skeleton3D
	shown.clear()
	board.find_child("RiderLegIK", true, false).connect("modification_processed", _on_pose_shown)
	while not board.get("Grounded") or shown.is_empty():
		await physics_frame
	await run(5)
	standing = shown.duplicate()


## An empty stage, and no input.
func clear_stage() -> void:
	for action in ["Forward", "Left", "Right", "SpeedRotate", "Jump"]:
		Input.action_release(action)
	if stage != null:
		stage.queue_free()
		await physics_frame
	stage = Node3D.new()
	root.add_child(stage)


## A board with the overrides of level.tscn, and a place to respawn where it stands.
func add_board(at: Vector3) -> CharacterBody3D:
	var respawn := Marker3D.new()
	respawn.add_to_group("Respawn")
	respawn.position = at
	stage.add_child(respawn)

	var added := (load(BOARD_SCENE) as PackedScene).instantiate() as CharacterBody3D
	added.set("floor_stop_on_slope", false)
	added.set("SlideYawAngleDeg", 90.0)
	added.set("RollingResistance", 0.0)
	added.position = at
	stage.add_child(added)
	# It would pause the tree for its replay after a fall.
	added.get_node("CrashReplay").process_mode = Node.PROCESS_MODE_DISABLED
	return added


func add_box(size: Vector3, at: Transform3D) -> StaticBody3D:
	var body := StaticBody3D.new()
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = size
	shape.shape = box
	body.add_child(shape)
	body.transform = at
	stage.add_child(body)
	return body


## The ground under a point: position and normal, empty if there is none.
func ground_below(point: Vector3) -> Dictionary:
	var query := PhysicsRayQueryParameters3D.create(point + 0.5 * Vector3.UP, point + 20.0 * Vector3.DOWN)
	query.exclude = [board.get_rid()]
	return board.get_world_3d().direct_space_state.intersect_ray(query)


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
		largest = maxf(largest, farthest_apart(before, shown))
	return largest


## Largest distance between the places of a bone in two poses.
func farthest_apart(a: Array[Transform3D], b: Array[Transform3D]) -> float:
	var bone := farthest_bone(a, b)
	return a[bone].origin.distance_to(b[bone].origin)


## The bone with that distance.
func farthest_bone(a: Array[Transform3D], b: Array[Transform3D]) -> int:
	var farthest := 0
	for bone in a.size():
		if a[bone].origin.distance_squared_to(b[bone].origin) > a[farthest].origin.distance_squared_to(b[farthest].origin):
			farthest = bone
	return farthest


## Checks that the rider is in the riding stance at speed, crouched and with both feet on the deck.
func check_cruising() -> void:
	var lowered := place("Hips", standing).y - place("Hips", shown).y
	var feet := maxf(place("LeftToeBase", shown).distance_to(place("LeftToeBase", standing)),
		place("RightToeBase", shown).distance_to(place("RightToeBase", standing)))
	check("the rider rides crouched: %.1f m/s, clip %s, hips %.2f m lower, feet at most %.3f m from their places" % [
		board.get("Speed"), player.assigned_animation, lowered, feet],
		player.assigned_animation == "Cruise" and lowered > CROUCHED_HIPS.x and lowered < CROUCHED_HIPS.y and feet < CROUCHED_FEET)


func press_once(action: String) -> void:
	Input.action_press(action)
	await physics_frame
	await physics_frame
	Input.action_release(action)


func rolls_backward() -> bool:
	return absf(wrapf(float(board.get("BoardYaw")) - float(board.get("TravelYaw")), -PI, PI)) > 0.5 * PI


## Place of a bone in a pose.
func place(bone: String, pose: Array[Transform3D]) -> Vector3:
	return pose[skeleton.find_bone(bone)].origin


func _on_pose_shown() -> void:
	var to_board := board.global_transform.affine_inverse() * skeleton.global_transform
	shown.clear()
	for bone in skeleton.get_bone_count():
		shown.append(to_board * skeleton.get_bone_global_pose(bone))

extends SceneTree

## Headless check of the rider's skeleton modifiers in BoardController.tscn: RiderMirror, which turns
## the rider around for a board that rolls backward, and RiderLegIK after it.
##
## Poses the board through BoardController.PoseBoardAndRider with fixed deck tilts, pitches of the
## board and balance leans, captures the skeleton pose when each modifier has run and compares it with
## the pose that the modifier started from. The capture is the modifier's own result, which is what
## is drawn while the modifiers are active with influence 1. Checks of the leg IK that:
## - with no tilt, no pitch and no lean the animated pose is unchanged, but for the soles, which are
##   put down on the deck;
## - the feet move rigidly with the tilted and pitched deck, but for the same;
## - the hips and every bone above them keep their animated orientation;
## - the legs keep their bone lengths and the knees bend to the animated side;
## - the soles keep their clearance above the deck top (CPU skinning of the mesh).
##
## The poses are the riding stance, the full tuck, three moments of a push, three of an ollie and one
## of its landing. In the push the trailing foot, the right one, is on the ground: it does not follow
## the deck, and its sole touches the ground.
##
## Checks of the turned rider, in the same poses, that:
## - without a turn the animated pose is unchanged;
## - turned around the rider looks toward the tail as far as before toward the nose, with every bone
##   as long as before;
## - the feet that the clip leaves on the deck stand in their places, also halfway through the turn,
##   when a foot that the clip has on the ground is back on the deck too;
## - a foot that the clip moves takes the mirrored path of the other one: the left foot pushes, and in
##   an ollie the feet slide toward the other ends of the board.
##
## Run from the project root after building the C# project:
##   godot --headless --path . -s res://tools/rider_ik_check.gd
## Exits with code 1 if a check fails.

const SCENE := "res://assets/Scenes/BoardController.tscn"
const ANIMATION_TIME := 0.4 # s into a clip, unless the case sets another; the end of "Tuck"
const WAIT_FRAMES := 4
const GROUND_HEIGHT := -0.1 # m, of the ground in the board's space

const IDENTITY_POSITION_TOLERANCE := 1e-5 # m
const ROTATION_TOLERANCE := 0.01 # degrees
const PUT_DOWN_TOLERANCE := 0.004 # m, from the sole of a clip's foot to the deck
const PUT_DOWN_ROTATION_TOLERANCE := 0.5 # degrees, of the bones of the leg when the foot is put down
const FOOT_POSITION_TOLERANCE := 1e-4 # m, along the deck
const BONE_LENGTH_TOLERANCE := 1e-3 # m
const SOLE_CLEARANCE_TOLERANCE := 0.003 # m, heel vertices are weighted partly to the shin
const SOLE_GROUND_TOLERANCE := 0.01 # m
const KNEE_SIDE_MIN_COS := 0.9
const PUSH_KNEE_SIDE_MIN_COS := 0.85 # the pushing leg gets almost straight, so a hip shift turns its bend further
const PLACE_TOLERANCE := 0.001 # m, the ball of a standing foot of the turned rider
const STEPPED_OFF := 0.12 # m from its place, from where on a foot is exactly on the mirrored path
const PIVOT_TOLERANCE := 0.02 # m, the same in the tuck, in which one foot pivots
const LOOK_TOLERANCE := 0.02 # cosine

# Deck tilt in degrees and balance lean in radians, both positive to the right, and pitch of the board
# in degrees, positive with the nose up, 0 unless given. The clip is "Ride" unless the case names
# another; "turn" is how far the rider has turned around, 0 to 1.
var cases := [
	{"name": "no tilt, no lean", "tilt": 0.0, "lean": 0.0},
	{"name": "deck tilt +10 deg", "tilt": 10.0, "lean": 0.0},
	{"name": "deck tilt -10 deg", "tilt": -10.0, "lean": 0.0},
	{"name": "lean for 0.5 g right", "tilt": 0.0, "lean": atan(0.5)},
	{"name": "lean for 0.5 g left", "tilt": 0.0, "lean": -atan(0.5)},
	{"name": "deck +10 deg, 0.5 g right", "tilt": 10.0, "lean": atan(0.5)},
	{"name": "deck -15 deg, 1 g left", "tilt": -15.0, "lean": -atan(1.0)},
	{"name": "tuck, no tilt, no lean", "clip": "Tuck", "tilt": 0.0, "lean": 0.0},
	{"name": "tuck, deck +10 deg, 0.5 g right", "clip": "Tuck", "tilt": 10.0, "lean": atan(0.5)},
	{"name": "tuck, deck -15 deg, 1 g left", "clip": "Tuck", "tilt": -15.0, "lean": -atan(1.0)},
	{"name": "push, foot down", "clip": "Push", "time": 0.30, "tilt": 0.0, "lean": 0.0},
	{"name": "push, foot beside the board, deck +10 deg, 0.5 g right", "clip": "Push", "time": 0.47, "tilt": 10.0, "lean": atan(0.5)},
	{"name": "push, foot behind, deck -15 deg, 0.5 g left", "clip": "Push", "time": 0.65, "tilt": -15.0, "lean": -atan(0.5)},
	{"name": "ollie, popped", "clip": "Ollie", "time": 0.05, "tilt": 0.0, "pitch": 42.0, "lean": 0.0},
	{"name": "ollie, rising, deck +10 deg, 0.5 g right", "clip": "Ollie", "time": 0.20, "tilt": 10.0, "pitch": 23.0, "lean": atan(0.5)},
	{"name": "ollie, tucked", "clip": "Ollie", "time": 0.40, "tilt": 0.0, "lean": 0.0},
	{"name": "landing, absorbed", "clip": "Land", "time": 0.15, "tilt": 0.0, "lean": 0.0},
	{"name": "cruise, deep in the loop", "clip": "Cruise", "time": 1.6, "tilt": 0.0, "lean": 0.0},
	{"name": "cruise, deck +10 deg, 0.5 g right", "clip": "Cruise", "time": 1.6, "tilt": 10.0, "lean": atan(0.5)},
	{"name": "slide, chest downhill, 0.485 g left", "clip": "SlideFrontsideHold", "tilt": 0.0, "lean": -atan(0.485)},
	{"name": "slide, back downhill, 0.485 g right", "clip": "SlideBacksideHold", "tilt": 0.0, "lean": atan(0.485)},
	{"name": "out of a slide, deep crouch", "clip": "SlideRecover", "tilt": 0.0, "lean": 0.0},
	{"name": "turned around, no tilt, no lean", "turn": 1.0, "tilt": 0.0, "lean": 0.0},
	{"name": "turned around, deck +10 deg, 0.5 g right", "turn": 1.0, "tilt": 10.0, "lean": atan(0.5)},
	{"name": "turned around, tuck, no tilt, no lean", "turn": 1.0, "clip": "Tuck", "tilt": 0.0, "lean": 0.0},
	{"name": "turned around, tuck, deck -15 deg, 1 g left", "turn": 1.0, "clip": "Tuck", "tilt": -15.0, "lean": -atan(1.0)},
	{"name": "turned around, push, foot down", "turn": 1.0, "clip": "Push", "time": 0.30, "tilt": 0.0, "lean": 0.0},
	{"name": "turned around, push, foot beside the board, deck +10 deg, 0.5 g right", "turn": 1.0, "clip": "Push", "time": 0.47, "tilt": 10.0, "lean": atan(0.5)},
	{"name": "turned around, push, foot behind, deck -15 deg, 0.5 g left", "turn": 1.0, "clip": "Push", "time": 0.65, "tilt": -15.0, "lean": -atan(0.5)},
	{"name": "turned around, ollie, popped", "turn": 1.0, "clip": "Ollie", "time": 0.05, "tilt": 0.0, "pitch": -42.0, "lean": 0.0},
	{"name": "turned around, ollie, tucked", "turn": 1.0, "clip": "Ollie", "time": 0.40, "tilt": 0.0, "lean": 0.0},
	{"name": "halfway around, no tilt, no lean", "turn": 0.5, "tilt": 0.0, "lean": 0.0},
	{"name": "halfway around, push, foot down, deck +10 deg, 0.5 g right", "turn": 0.5, "clip": "Push", "time": 0.30, "tilt": 10.0, "lean": atan(0.5)},
]

var board: Node3D
var ik: SkeletonModifier3D
var mirror: SkeletonModifier3D
var skeleton: Skeleton3D
var mesh_instance: MeshInstance3D
var legs := {}
var leg_bones: Array[int] = []
var turned: Array[Transform3D] = [] # the pose after RiderMirror
var modified: Array[Transform3D] = [] # the pose after RiderLegIK
var deck_rest: Transform3D # of the deck in the board's space, level
var places := {} # ball of each foot in the riding stance, skeleton space
var rest_clearance := {}
var frame := 0
var case_index := -1
var wait := 0
var failures := 0


func _initialize() -> void:
	board = (load(SCENE) as PackedScene).instantiate()
	root.add_child(board)
	deck_rest = (board.get_node("skateboard_deck") as Node3D).transform
	skeleton = board.find_children("*", "Skeleton3D", true, false)[0] as Skeleton3D
	mesh_instance = board.find_children("*", "MeshInstance3D", true, false).filter(
		func(n: Node) -> bool: return (n as MeshInstance3D).skin != null)[0] as MeshInstance3D
	ik = board.find_child("RiderLegIK", true, false) as SkeletonModifier3D
	ik.connect("modification_processed", capture.bind(modified))
	mirror = board.find_child("RiderMirror", true, false) as SkeletonModifier3D
	mirror.connect("modification_processed", capture.bind(turned))
	for side in ["Left", "Right"]:
		legs[side] = [
			skeleton.find_bone(side + "UpLeg"), skeleton.find_bone(side + "Leg"),
			skeleton.find_bone(side + "Foot"), skeleton.find_bone(side + "ToeBase")]
		leg_bones.append_array(legs[side])


func capture(pose: Array[Transform3D]) -> void:
	pose.clear()
	for i in skeleton.get_bone_count():
		pose.append(skeleton.get_bone_global_pose(i))


func _process(_delta: float) -> bool:
	frame += 1
	if frame == 2:
		# After _ready, which turns physics processing on for scripts that define it.
		board.set_physics_process(false)
		for modifier: SkeletonModifier3D in [mirror, ik]:
			check("%s active with influence %.2f" % [modifier.name, modifier.influence], modifier.active and modifier.influence == 1.0)
		check("RiderMirror runs before RiderLegIK", mirror.get_index() < ik.get_index())
	if frame < 4:
		return false
	if case_index >= 0:
		wait += 1
		if wait < WAIT_FRAMES:
			return false
		evaluate(cases[case_index])
	case_index += 1
	if case_index >= cases.size():
		print("%s: %d failed checks" % ["FAIL" if failures > 0 else "PASS", failures])
		quit(1 if failures > 0 else 0)
		return true
	var c: Dictionary = cases[case_index]
	var player := board.get_node("Rider/RiderAnimationPlayer") as AnimationPlayer
	player.play(c.get("clip", "Ride"))
	player.seek(c.get("time", ANIMATION_TIME), true)
	player.pause()
	board.call("PoseBoardAndRider", deg_to_rad(c["tilt"]), deg_to_rad(c.get("pitch", 0.0)), c["lean"], 10.0)
	# The board stands still, so the call has put both feet on the deck and turned the rider forward.
	for side in ["Left", "Right"]:
		ik.set(side + "FootOnDeck", 0.0 if side == pushing_side(c) else 1.0)
	mirror.set("Weight", c.get("turn", 0.0))
	wait = 0
	return false


## The side of the foot that is on the ground, "" for none.
func pushing_side(c: Dictionary) -> String:
	if c.get("clip", "") != "Push":
		return ""
	return {0.0: "Right", 1.0: "Left"}.get(c.get("turn", 0.0), "")


func evaluate(c: Dictionary) -> void:
	# The leg IK starts from the pose that RiderMirror leaves.
	var animated := turned
	var to_body: Transform3D = board.global_transform.affine_inverse() * skeleton.global_transform
	var pitch: float = deg_to_rad(c.get("pitch", 0.0))
	var deck_turn := Basis(Vector3.BACK, pitch) * Basis(Vector3.RIGHT, deg_to_rad(c["tilt"]))
	var deck_motion: Transform3D = deck_rest * Transform3D(deck_turn, Vector3.ZERO) * deck_rest.affine_inverse()
	var foot_motion: Transform3D = to_body.affine_inverse() * deck_motion * to_body
	var normal: Vector3 = (deck_motion.basis * Vector3.UP).normalized()
	var deck_up: Vector3 = (to_body.basis.inverse() * normal).normalized()
	var scale := to_body.basis.get_scale().x
	print("== %s: hip shift %.3f m, balance lean %.1f deg" % [c["name"], board.get("HipShift"), rad_to_deg(board.get("LeanAngle"))])
	evaluate_turn(c, scale)

	if c["tilt"] == 0.0 and pitch == 0.0 and c["lean"] == 0.0:
		var max_position := 0.0
		var max_rotation := 0.0
		for i in skeleton.get_bone_count():
			max_position = max(max_position, (modified[i].origin - animated[i].origin).length() * scale)
			max_rotation = max(max_rotation, rotation_deg(animated[i].basis, modified[i].basis))
		check("pose unchanged by the leg IK: position %.7f m, rotation %.5f deg" % [max_position, max_rotation],
			max_position < PUT_DOWN_TOLERANCE and max_rotation < PUT_DOWN_ROTATION_TOLERANCE)

	# The hips and everything above them: same rotation, same translation.
	var hips := skeleton.find_bone("Hips")
	var move: Vector3 = modified[hips].origin - animated[hips].origin
	var upper_rotation := 0.0
	var upper_spread := 0.0
	for i in skeleton.get_bone_count():
		if i in leg_bones:
			continue
		upper_rotation = max(upper_rotation, rotation_deg(animated[i].basis, modified[i].basis))
		upper_spread = max(upper_spread, ((modified[i].origin - animated[i].origin) - move).length() * scale)
	var move_body: Vector3 = to_body.basis * move
	check("upper body: hips move (%.4f, %.4f, %.4f) m, rotation change %.5f deg, translation spread %.7f m" % [
		move_body.x, move_body.y, move_body.z, upper_rotation, upper_spread],
		upper_rotation < ROTATION_TOLERANCE and upper_spread < IDENTITY_POSITION_TOLERANCE)

	for side in ["Left", "Right"]:
		var b: Array = legs[side]
		var on_ground: bool = side == pushing_side(c)
		var expected: Transform3D = animated[b[2]] if on_ground else foot_motion * animated[b[2]]
		var foot_move: Vector3 = modified[b[2]].origin - expected.origin
		var put_down := 0.0 if on_ground else -foot_move.dot(deck_up)
		var foot_error: float = (foot_move + deck_up * put_down).length() * scale
		var foot_rotation := rotation_deg(modified[b[2]].basis, expected.basis)
		var thigh_change: float = absf(modified[b[0]].origin.distance_to(modified[b[1]].origin)
			- animated[b[0]].origin.distance_to(animated[b[1]].origin)) * scale
		var shin_change: float = absf(modified[b[1]].origin.distance_to(modified[b[2]].origin)
			- animated[b[1]].origin.distance_to(animated[b[2]].origin)) * scale
		var knee_side := bend(animated[b[0]].origin, animated[b[1]].origin, animated[b[2]].origin).normalized().dot(
			bend(modified[b[0]].origin, modified[b[1]].origin, modified[b[2]].origin).normalized())
		check("%s foot %s: %.6f m, %.5f deg; put down by %.4f m; bone length change %.5f / %.5f m; knee side cos %.3f" % [
			side, "as animated" if on_ground else "on the deck", foot_error, foot_rotation, put_down * scale, thigh_change, shin_change, knee_side],
			foot_error < FOOT_POSITION_TOLERANCE and foot_rotation < ROTATION_TOLERANCE and absf(put_down) * scale < PUT_DOWN_TOLERANCE
			and thigh_change < BONE_LENGTH_TOLERANCE and shin_change < BONE_LENGTH_TOLERANCE
			and knee_side > (PUSH_KNEE_SIDE_MIN_COS if on_ground else KNEE_SIDE_MIN_COS))

	# Lowest sole vertex above the deck top, along the deck's normal, or above the ground.
	var top := deck_top(normal)
	var soles := sole_heights(to_body, normal)
	for side in ["Left", "Right"]:
		if side == pushing_side(c):
			var height: float = sole_heights(to_body, Vector3.UP)[side] - GROUND_HEIGHT
			check("%s sole %.4f m above the ground" % [side, height], absf(height) < SOLE_GROUND_TOLERANCE)
			continue
		var clearance: float = soles[side] - top
		if not rest_clearance.has(side):
			rest_clearance[side] = clearance
		check("%s sole clearance %.4f m (no tilt %.4f m)" % [side, clearance, rest_clearance[side]],
			absf(clearance - rest_clearance[side]) < SOLE_CLEARANCE_TOLERANCE)


## Compares the pose that RiderMirror leaves with the animated one, which the skeleton holds outside
## the modification.
func evaluate_turn(c: Dictionary, scale: float) -> void:
	var animated: Array[Transform3D] = []
	capture(animated)
	if places.is_empty():
		for side in ["Left", "Right"]:
			places[side] = animated[legs[side][3]].origin

	var max_position := 0.0
	var max_rotation := 0.0
	var max_length := 0.0
	for i in skeleton.get_bone_count():
		max_position = maxf(max_position, (turned[i].origin - animated[i].origin).length() * scale)
		max_rotation = maxf(max_rotation, rotation_deg(animated[i].basis, turned[i].basis))
		var parent := skeleton.get_bone_parent(i)
		if parent >= 0:
			max_length = maxf(max_length, absf(turned[i].origin.distance_to(turned[parent].origin)
				- animated[i].origin.distance_to(animated[parent].origin)) * scale)
	var turn: float = c.get("turn", 0.0)
	if turn == 0.0:
		check("not turned around: position %.7f m, rotation %.5f deg from the animated pose" % [max_position, max_rotation],
			max_position < IDENTITY_POSITION_TOLERANCE and max_rotation < ROTATION_TOLERANCE)
		return

	check("bone lengths change by %.6f m at most" % max_length, max_length < BONE_LENGTH_TOLERANCE)
	if turn == 1.0:
		var before := look_to_nose(animated)
		var after := look_to_nose(turned)
		check("looks toward the tail by %.2f, animated toward the nose by %.2f" % [-after, before], absf(before + after) < LOOK_TOLERANCE)

	for side in ["Left", "Right"]:
		var ball: Vector3 = turned[legs[side][3]].origin
		var other := "Right" if side == "Left" else "Left"
		var path: Vector3 = animated[legs[other][3]].origin
		var moved: float = path.distance_to(places[other]) * scale
		if side == pushing_side(c) or c.get("clip", "") == "Ollie":
			# Until the other foot is well off its place, the difference between the two places counts.
			var unlike: float = 0.0 if moved > STEPPED_OFF else mirrored_place(places[other]).distance_to(places[side]) * scale
			var aside := ball.distance_to(mirrored_place(path)) * scale
			check("%s foot %.4f m from the mirrored path of the other, which is %.3f m from its place" % [side, aside, moved], aside < unlike + PLACE_TOLERANCE)
		else:
			var away := ball.distance_to(places[side]) * scale
			check("%s foot %.4f m from its place on the deck" % [side, away], away < (PIVOT_TOLERANCE if c.get("clip", "") == "Tuck" else PLACE_TOLERANCE))


## A point in skeleton space, mirrored about the middle between the feet.
func mirrored_place(point: Vector3) -> Vector3:
	return Vector3(places["Left"].x + places["Right"].x - point.x, point.y, point.z)


## Cosine between the look and the direction of the nose, +X in skeleton space, seen from above.
func look_to_nose(pose: Array[Transform3D]) -> float:
	var look := pose[skeleton.find_bone("headfront")].origin - pose[skeleton.find_bone("Head")].origin
	return Vector3(look.x, 0.0, look.z).normalized().x


func check(text: String, ok: bool) -> void:
	print("   %s %s" % ["ok  " if ok else "FAIL", text])
	if not ok:
		failures += 1


## Angle between two orientations, well conditioned near zero: |qa - qb| = 2 sin(angle / 4).
func rotation_deg(a: Basis, b: Basis) -> float:
	var qa := a.get_rotation_quaternion()
	var qb := b.get_rotation_quaternion()
	var d := qa - qb if qa.dot(qb) >= 0.0 else qa + qb
	var length := sqrt(d.x * d.x + d.y * d.y + d.z * d.z + d.w * d.w)
	return rad_to_deg(4.0 * asin(clampf(length * 0.5, 0.0, 1.0)))


## The knee's offset from the hip-ankle line.
func bend(hip: Vector3, knee: Vector3, ankle: Vector3) -> Vector3:
	var line := ankle - hip
	var t := clampf((knee - hip).dot(line) / line.length_squared(), 0.0, 1.0)
	return knee - (hip + line * t)


## Height of the deck's flat top between the trucks along the given normal, in body space.
func deck_top(normal: Vector3) -> float:
	var deck := board.get_node("skateboard_deck/Deck") as MeshInstance3D
	var xf: Transform3D = board.global_transform.affine_inverse() * deck.global_transform
	var top := -INF
	for s in deck.mesh.get_surface_count():
		for v in (deck.mesh.surface_get_arrays(s)[Mesh.ARRAY_VERTEX] as PackedVector3Array):
			var q: Vector3 = xf * v
			if absf(q.z) < 0.25:
				top = max(top, normal.dot(q))
	return top


## Lowest point of each foot along the given normal, skinning the mesh with the modified pose.
func sole_heights(to_body: Transform3D, normal: Vector3) -> Dictionary:
	var feet := {}
	for side in ["Left", "Right"]:
		feet[legs[side][2]] = side
		feet[legs[side][3]] = side
	var lowest := {"Left": INF, "Right": INF}
	var skin := mesh_instance.skin
	var bind_bones: Array[int] = []
	for b in skin.get_bind_count():
		var bind_name := skin.get_bind_name(b)
		bind_bones.append(skeleton.find_bone(bind_name) if bind_name != "" else skin.get_bind_bone(b))
	var mesh := mesh_instance.mesh
	for s in mesh.get_surface_count():
		var arrays := mesh.surface_get_arrays(s)
		var vertices: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
		var bones: PackedInt32Array = arrays[Mesh.ARRAY_BONES]
		var weights: PackedFloat32Array = arrays[Mesh.ARRAY_WEIGHTS]
		var per_vertex := bones.size() / vertices.size()
		for i in vertices.size():
			var p := Vector3.ZERO
			var best_weight := 0.0
			var best_bone := -1
			for k in per_vertex:
				var w := weights[i * per_vertex + k]
				if w <= 0.0:
					continue
				var bind: int = bones[i * per_vertex + k]
				var bone := bind_bones[bind]
				p += w * ((modified[bone] * skin.get_bind_pose(bind)) * vertices[i])
				if w > best_weight:
					best_weight = w
					best_bone = bone
			if feet.has(best_bone):
				var side: String = feet[best_bone]
				lowest[side] = min(lowest[side], normal.dot(to_body * p))
	return lowest

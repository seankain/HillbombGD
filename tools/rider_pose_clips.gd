extends RefCounted

## Poses the rider clips that have no source animation: "Push" and "Tuck".
##
## Used by bake_rider_animations.gd. Both clips start from the baked "Ride" pose, and "Push" also ends
## with it, so the stances follow each other without a jump. The keys below give offsets from that
## pose in model space: +X toward the nose (the rider's left), +Y up, +Z the way the rider faces (the
## board's right side). The legs follow the hips and the feet with a two-bone IK, so a foot that is on
## the deck stays where it is.
##
## Keys, one Vector3 per time, joined by monotone cubic curves that do not overshoot:
##   hips                 shift of the hips, m
##   pelvis, chest, head  turn toward the nose, lean forward, tilt to the right, degrees; the spine and
##                        the neck are spread between them
##   left_arm, left_forearm, right_arm, right_forearm
##                        direction in the chest's own axes, that is before the chest turns and leans
##   left_ball, right_ball
##                        shift of the ball of the foot, m
##   left_foot, right_foot
##                        turn toward the nose, heel lift, toe bend, degrees, about the ball

const RIDE_ARMS := {
	"left_arm": Vector3(0.57, -0.72, 0.41),
	"left_forearm": Vector3(0.63, -0.68, 0.36),
	"right_arm": Vector3(-0.75, -0.65, 0.08),
	"right_forearm": Vector3(-0.26, -0.86, 0.43),
}

const CLIPS := {
	# One push. The right foot is on the ground beside the board from 0.30 to 0.65 of the clip, as in
	# SkateboardMotion (StrokeStart, StrokeEnd), and moves back past the tail. The ground is 0.066 m
	# below the top of the deck; the heel lifts, so the ball goes lower than that. The left foot stays
	# on the deck and turns on its ball.
	"Push": {
		"length": 1.0,
		"loop": true,
		"times": [0.0, 0.08, 0.18, 0.25, 0.30, 0.47, 0.65, 0.75, 0.84, 0.92, 1.0],
		"hips": [
			Vector3.ZERO, Vector3(0.03, -0.03, -0.01), Vector3(0.08, -0.08, 0.01), Vector3(0.10, -0.115, 0.02),
			Vector3(0.10, -0.13, 0.03), Vector3(0.09, -0.14, 0.03), Vector3(0.07, -0.115, 0.02),
			Vector3(0.05, -0.085, 0.02), Vector3(0.03, -0.05, 0.01), Vector3(0.01, -0.02, 0.0), Vector3.ZERO,
		],
		"pelvis": [
			Vector3.ZERO, Vector3(12, 4, 0), Vector3(42, 11, 0), Vector3(58, 15, 0), Vector3(62, 16, 0),
			Vector3(60, 19, 0), Vector3(54, 22, 0), Vector3(44, 17, 0), Vector3(26, 9, 0), Vector3(9, 3, 0), Vector3.ZERO,
		],
		"chest": [
			Vector3.ZERO, Vector3(16, 8, 0), Vector3(52, 21, 0), Vector3(70, 28, 0), Vector3(75, 30, 0),
			Vector3(71, 33, 0), Vector3(66, 35, 0), Vector3(54, 27, 0), Vector3(33, 15, 0), Vector3(11, 5, 0), Vector3.ZERO,
		],
		"head": [
			Vector3.ZERO, Vector3(5, 0, 0), Vector3(14, 0, 0), Vector3(20, 0, 0), Vector3(22, 0, 0),
			Vector3(22, 0, 0), Vector3(22, 0, 0), Vector3(17, 0, 0), Vector3(10, 0, 0), Vector3(3, 0, 0), Vector3.ZERO,
		],
		"left_arm": [
			RIDE_ARMS.left_arm, Vector3(0.52, -0.73, 0.45), Vector3(0.42, -0.70, 0.56), Vector3(0.37, -0.68, 0.62), Vector3(0.36, -0.68, 0.63),
			Vector3(0.42, -0.90, 0.10), Vector3(0.45, -0.80, -0.40), Vector3(0.48, -0.83, -0.25), Vector3(0.52, -0.82, 0.05), Vector3(0.56, -0.75, 0.32), RIDE_ARMS.left_arm,
		],
		"left_forearm": [
			RIDE_ARMS.left_forearm, Vector3(0.55, -0.62, 0.50), Vector3(0.32, -0.38, 0.80), Vector3(0.18, -0.25, 0.92), Vector3(0.15, -0.22, 0.95),
			Vector3(0.32, -0.75, 0.55), Vector3(0.45, -0.88, 0.05), Vector3(0.50, -0.84, 0.12), Vector3(0.56, -0.78, 0.22), Vector3(0.61, -0.71, 0.32), RIDE_ARMS.left_forearm,
		],
		"right_arm": [
			RIDE_ARMS.right_arm, Vector3(-0.68, -0.72, -0.05), Vector3(-0.54, -0.76, -0.32), Vector3(-0.46, -0.75, -0.46), Vector3(-0.45, -0.74, -0.48),
			Vector3(-0.42, -0.90, 0.08), Vector3(-0.36, -0.70, 0.62), Vector3(-0.42, -0.74, 0.50), Vector3(-0.55, -0.74, 0.32), Vector3(-0.69, -0.69, 0.15), RIDE_ARMS.right_arm,
		],
		"right_forearm": [
			RIDE_ARMS.right_forearm, Vector3(-0.32, -0.88, 0.34), Vector3(-0.42, -0.90, 0.15), Vector3(-0.46, -0.88, 0.06), Vector3(-0.46, -0.88, 0.05),
			Vector3(-0.30, -0.72, 0.60), Vector3(-0.15, -0.28, 0.95), Vector3(-0.17, -0.45, 0.86), Vector3(-0.21, -0.65, 0.70), Vector3(-0.25, -0.81, 0.50), RIDE_ARMS.right_forearm,
		],
		"left_ball": Vector3.ZERO,
		"left_foot": [
			Vector3.ZERO, Vector3(8, 0, 0), Vector3(27, 0, 0), Vector3(34, 0, 0), Vector3(35, 0, 0), Vector3(35, 0, 0),
			Vector3(34, 0, 0), Vector3(28, 0, 0), Vector3(17, 0, 0), Vector3(6, 0, 0), Vector3.ZERO,
		],
		"right_ball": [
			Vector3.ZERO, Vector3.ZERO, Vector3(0.26, 0.05, 0.14), Vector3(0.41, -0.02, 0.16), Vector3(0.39, -0.066, 0.16),
			Vector3(0.12, -0.073, 0.16), Vector3(-0.17, -0.084, 0.16), Vector3(-0.25, 0.03, 0.14), Vector3(-0.12, 0.09, 0.07), Vector3(0.0, 0.01, 0.0), Vector3.ZERO,
		],
		"right_foot": [
			Vector3.ZERO, Vector3.ZERO, Vector3(50, 8, 0), Vector3(72, 0, 0), Vector3(76, 0, 0), Vector3(78, 5, 5),
			Vector3(78, 36, 36), Vector3(66, 52, 20), Vector3(36, 30, 10), Vector3(6, 6, 6), Vector3.ZERO,
		],
	},
	# From riding into the tuck; played backward to stand up. The hips go down and back, the chest
	# comes down over the front knee, and the arms point back along the body.
	"Tuck": {
		"length": 0.4,
		"loop": false,
		"times": [0.0, 1.0],
		"hips": [Vector3.ZERO, Vector3(-0.04, -0.34, -0.045)],
		"pelvis": [Vector3.ZERO, Vector3(48, 32, 0)],
		"chest": [Vector3.ZERO, Vector3(76, 80, 0)],
		"head": [Vector3.ZERO, Vector3(24, -8, 0)],
		"left_arm": [RIDE_ARMS.left_arm, Vector3(0.24, -0.96, 0.12)],
		"left_forearm": [RIDE_ARMS.left_forearm, Vector3(0.05, -0.99, 0.08)],
		"right_arm": [RIDE_ARMS.right_arm, Vector3(-0.24, -0.96, 0.12)],
		"right_forearm": [RIDE_ARMS.right_forearm, Vector3(-0.05, -0.99, 0.08)],
		"left_ball": Vector3.ZERO,
		"left_foot": [Vector3.ZERO, Vector3(25, 0, 0)],
		"right_ball": [Vector3.ZERO, Vector3(0.0, -0.014, 0.0)],
		"right_foot": [Vector3.ZERO, Vector3(20, 14, 14)],
	},
}

const SPINE := ["Hips", "Spine02", "Spine01", "Spine"]

var _skeleton: Skeleton3D
var _to_model: Transform3D # skeleton to model space, without scale
var _order: Array[int] = [] # bones, parents first
var _ride: Array[Transform3D] = [] # model space
var _tracks := {} # bone -> rotation track path of the Ride clip
var _hips_path: NodePath


## Reads the pose at the start of the baked "Ride" clip.
func _init(skeleton: Skeleton3D, to_model: Transform3D, order: Array[int], ride: Animation) -> void:
	_skeleton = skeleton
	_to_model = to_model
	_order = order
	var rotations := {}
	var hips_position := Vector3.ZERO
	for track in ride.get_track_count():
		var bone := skeleton.find_bone(ride.track_get_path(track).get_concatenated_subnames())
		if ride.track_get_type(track) == Animation.TYPE_ROTATION_3D:
			rotations[bone] = ride.track_get_key_value(track, 0)
			_tracks[bone] = ride.track_get_path(track)
		else:
			hips_position = ride.track_get_key_value(track, 0)
			_hips_path = ride.track_get_path(track)
	_ride.resize(skeleton.get_bone_count())
	for bone in order:
		var local := skeleton.get_bone_rest(bone).orthonormalized()
		if rotations.has(bone):
			local.basis = Basis(rotations[bone])
		if bone == skeleton.find_bone(SPINE[0]):
			local.origin = hips_position
		_ride[bone] = _parent_pose(_ride, bone) * local


## Bakes a clip of CLIPS with the given number of keys per second.
func bake(clip_name: String, fps: float) -> Animation:
	var clip: Dictionary = CLIPS[clip_name]
	var anim := Animation.new()
	anim.length = clip.length
	anim.loop_mode = Animation.LOOP_LINEAR if clip.loop else Animation.LOOP_NONE
	var rotation_tracks := {}
	for bone in _tracks:
		rotation_tracks[bone] = anim.add_track(Animation.TYPE_ROTATION_3D)
		anim.track_set_path(rotation_tracks[bone], _tracks[bone])
	var hips := _skeleton.find_bone(SPINE[0])
	var hips_track := anim.add_track(Animation.TYPE_POSITION_3D)
	anim.track_set_path(hips_track, _hips_path)

	var count := roundi(clip.length * fps)
	for i in count + 1:
		var values := {}
		for key in clip:
			if key not in ["length", "loop", "times"]:
				values[key] = _sample(clip, key, float(i) / count)
		var pose := _pose(values)
		var time: float = clip.length * i / count
		for bone in rotation_tracks:
			var local := _parent_pose(pose, bone).basis.inverse() * pose[bone].basis
			anim.rotation_track_insert_key(rotation_tracks[bone], time, local.get_rotation_quaternion())
		anim.position_track_insert_key(hips_track, time, _to_model.affine_inverse() * pose[hips].origin)
	return anim


## Bone poses in model space for one value of every key row.
func _pose(v: Dictionary) -> Array[Transform3D]:
	var turns := {}
	for i in SPINE.size():
		turns[_skeleton.find_bone(SPINE[i])] = _turn(v.pelvis.lerp(v.chest, float(i) / (SPINE.size() - 1)))
	var chest: Basis = turns[_skeleton.find_bone(SPINE[-1])]
	# The rider looks toward the nose while riding; the head nods about its own axis.
	var look := _ride[_skeleton.find_bone("headfront")].origin - _ride[_skeleton.find_bone("Head")].origin
	var head := Basis(Vector3.UP, deg_to_rad(v.head.x)) * Basis(_left_of(look), deg_to_rad(v.head.y))
	turns[_skeleton.find_bone("Head")] = head
	turns[_skeleton.find_bone("neck")] = Basis(chest.get_rotation_quaternion().slerp(head.get_rotation_quaternion(), 0.5))
	for side in ["Left", "Right"]:
		var arm: String = side.to_lower()
		turns[_skeleton.find_bone(side + "Shoulder")] = chest
		turns[_skeleton.find_bone(side + "Arm")] = chest * _aim(side + "Arm", side + "ForeArm", v[arm + "_arm"])
		var forearm := chest * _aim(side + "ForeArm", side + "Hand", v[arm + "_forearm"])
		turns[_skeleton.find_bone(side + "ForeArm")] = forearm
		turns[_skeleton.find_bone(side + "Hand")] = forearm

	var pose: Array[Transform3D] = []
	pose.resize(_ride.size())
	for bone in _order:
		var parent := _skeleton.get_bone_parent(bone)
		var origin: Vector3 = _ride[bone].origin + v.hips
		if parent >= 0:
			origin = pose[parent] * (_ride[parent].affine_inverse() * _ride[bone].origin)
		var turn: Basis = turns.get(bone, turns.get(parent, Basis.IDENTITY))
		turns[bone] = turn
		pose[bone] = Transform3D(turn * _ride[bone].basis, origin)
	_pose_leg(pose, "Left", v.left_ball, v.left_foot, v.pelvis.x)
	_pose_leg(pose, "Right", v.right_ball, v.right_foot, v.pelvis.x)
	return pose


## Puts the foot down by its ball and bends the knee to reach the ankle from the hip.
func _pose_leg(pose: Array[Transform3D], side: String, ball_shift: Vector3, foot_turn: Vector3, pelvis_yaw: float) -> void:
	var thigh := _skeleton.find_bone(side + "UpLeg")
	var shin := _skeleton.find_bone(side + "Leg")
	var foot := _skeleton.find_bone(side + "Foot")
	var toe := _skeleton.find_bone(side + "ToeBase")
	var hip := pose[thigh].origin
	var ride_hip := _ride[thigh].origin
	var ride_knee := _ride[shin].origin
	var ride_ankle := _ride[foot].origin
	var ride_ball := _ride[toe].origin

	var yaw := Basis(Vector3.UP, deg_to_rad(foot_turn.x))
	var across := _left_of(ride_ball - ride_ankle)
	var ball := ride_ball + ball_shift
	var foot_basis := yaw * Basis(across, deg_to_rad(foot_turn.y))
	var ankle := ball + foot_basis * (ride_ankle - ride_ball)

	# The knee points between where the foot and the pelvis face.
	var thigh_length := ride_hip.distance_to(ride_knee)
	var shin_length := ride_knee.distance_to(ride_ankle)
	var reach := ankle - hip
	var distance := minf(reach.length(), 0.999 * (thigh_length + shin_length))
	if distance < reach.length():
		push_warning("%s leg is %.3f m too short to reach the foot" % [side, reach.length() - distance])
	var along := reach.normalized()
	var forward := Basis(Vector3.UP, deg_to_rad(0.5 * (foot_turn.x + pelvis_yaw))) * (ride_knee - ride_hip.lerp(ride_ankle, 0.5))
	var bend := (forward - along * forward.dot(along)).normalized()
	var to_knee := (thigh_length * thigh_length - shin_length * shin_length + distance * distance) / (2.0 * distance)
	var knee := hip + along * to_knee + bend * sqrt(maxf(thigh_length * thigh_length - to_knee * to_knee, 0.0))
	ankle = hip + along * distance

	var ride_plane := (ride_ankle - ride_hip).cross(ride_knee - ride_hip)
	var plane := (ankle - hip).cross(knee - hip)
	pose[thigh] = Transform3D(_swing(ride_knee - ride_hip, ride_plane, knee - hip, plane) * _ride[thigh].basis, hip)
	pose[shin] = Transform3D(_swing(ride_ankle - ride_knee, ride_plane, ankle - knee, plane) * _ride[shin].basis, knee)
	pose[foot] = Transform3D(foot_basis * _ride[foot].basis, ankle)
	pose[toe] = Transform3D(yaw * Basis(across, deg_to_rad(foot_turn.y - foot_turn.z)) * _ride[toe].basis, ball)


## Turn toward the nose, lean forward and tilt to the right, in degrees.
func _turn(angles: Vector3) -> Basis:
	return Basis(Vector3.UP, deg_to_rad(angles.x)) * Basis(Vector3.RIGHT, deg_to_rad(angles.y)) * Basis(Vector3.BACK, deg_to_rad(angles.z))


## Shortest rotation that points a bone at `direction` from where it points in the Ride pose.
func _aim(bone: String, child: String, direction: Vector3) -> Basis:
	var from := _ride[_skeleton.find_bone(child)].origin - _ride[_skeleton.find_bone(bone)].origin
	return Basis(Quaternion(from.normalized(), direction.normalized()))


## Rotation that takes a bone direction and the normal of its bend plane to new ones.
func _swing(from: Vector3, from_normal: Vector3, to: Vector3, to_normal: Vector3) -> Basis:
	return _frame(to, to_normal) * _frame(from, from_normal).transposed()


func _frame(direction: Vector3, normal: Vector3) -> Basis:
	var x := direction.normalized()
	var z := normal.normalized()
	return Basis(x, z.cross(x), z)


## Horizontal axis to the left of a direction; turning about it lowers the front and lifts the back.
func _left_of(direction: Vector3) -> Vector3:
	return Vector3.UP.cross(direction).normalized()


func _parent_pose(pose: Array[Transform3D], bone: int) -> Transform3D:
	var parent := _skeleton.get_bone_parent(bone)
	return pose[parent] if parent >= 0 else _to_model


## Value of a key row at a time of the clip, 0 to 1.
func _sample(clip: Dictionary, key: String, time: float) -> Vector3:
	if clip[key] is Vector3:
		return clip[key]
	var times: Array = clip.times
	var values: Array = clip[key]
	var i := 0
	while i < times.size() - 2 and time > times[i + 1]:
		i += 1
	var span: float = times[i + 1] - times[i]
	var t: float = (time - times[i]) / span
	var from := _tangent(clip, values, i) * span
	var to := _tangent(clip, values, i + 1) * span
	var a: Vector3 = values[i]
	var b: Vector3 = values[i + 1]
	return a + t * (from + t * (3.0 * (b - a) - 2.0 * from - to + t * (from + to - 2.0 * (b - a))))


## Slope of a key row at a key: zero at a turning point and at the ends of a clip that does not loop,
## elsewhere the harmonic mean of the slopes on both sides, which keeps the curve between the keys.
func _tangent(clip: Dictionary, values: Array, i: int) -> Vector3:
	var times: Array = clip.times
	var last := times.size() - 1
	if (i == 0 or i == last) and not clip.loop:
		return Vector3.ZERO
	var before := i - 1 if i > 0 else last - 1
	var after := i if i < last else 0
	var slope_before: Vector3 = (values[before + 1] - values[before]) / (times[before + 1] - times[before])
	var slope_after: Vector3 = (values[after + 1] - values[after]) / (times[after + 1] - times[after])
	var out := Vector3.ZERO
	for axis in 3:
		if slope_before[axis] * slope_after[axis] > 0.0:
			out[axis] = 2.0 * slope_before[axis] * slope_after[axis] / (slope_before[axis] + slope_after[axis])
	return out

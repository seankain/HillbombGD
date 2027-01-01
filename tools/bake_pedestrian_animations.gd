extends SceneTree

## Poses the pedestrian's clips that the model comes without: standing with the phone, running with
## the arms up and cowering. The model has one clip, "WalkPhone".
##
## A pose is set by the directions of the limbs in the space of the skeleton, in which the pedestrian
## faces +Z and has the left side at +X. The rotations of the bones follow from them.
##
## Prints the speed at which the feet do not slide in the walking and the running clip; MobileNpc has
## that of the running clip as RunClipSpeed.
##
## Run from the project root after changing a pose:
##   godot --headless --path . -s res://tools/bake_pedestrian_animations.gd

const SCENE := "res://assets/models/Npcs/HumanNpc.tscn"
const FOLDER := "res://assets/models/Npcs/"
const WALK := "WalkPhone"
const STAND_TIME := 0.33 # s in WalkPhone, whose upper body StandPhone takes
const FPS := 30.0

## Clip -> [length in s, id that the scene refers to].
const CLIPS := {
	"StandPhone": [3.0, "uid://b5oyqi1ib0k7j"],
	"PanicRun": [0.5, "uid://nth1d46b2vq3"],
	"PanicStand": [0.6, "uid://b137srcxcrera"],
}

## Height of the soles over the origin of the skeleton, m, as SOLES in fit_pedestrian.gd. HumanNpc.tscn
## lowers the model, so that the feet touch the ground.
const GROUND := 0.061

const ROOT_BONE := "bip_01" # carries the hips
const SIDES := ["Left", "Right"]

var skeleton: Skeleton3D
var walk: Animation
var tracked: Array[String] = []

# Of the left and the right foot: the vertices of the shoe, each with the bones that move it as
# [bone, weight, position at the bone], and the pose in which the sole is flat.
var shoes := [[], []]
var flat_foot: Array[Basis] = [Basis(), Basis()]
var flat_toes: Array[Quaternion] = [Quaternion(), Quaternion()]


func _initialize() -> void:
	var pedestrian := (load(SCENE) as PackedScene).instantiate() as Node3D
	pedestrian.process_mode = Node.PROCESS_MODE_DISABLED
	root.add_child(pedestrian)
	# Outside the tree the skeleton does not compute the poses of its bones.
	await process_frame
	skeleton = pedestrian.find_children("*", "Skeleton3D", true, false)[0]
	var player: AnimationPlayer = pedestrian.find_children("*", "AnimationPlayer", true, false)[0]
	player.active = false
	walk = player.get_animation(WALK)
	for track in walk.get_track_count():
		var bone := bone_of(walk, track)
		if walk.track_get_type(track) == Animation.TYPE_ROTATION_3D and not tracked.has(bone):
			tracked.append(bone)
	collect_shoes(pedestrian.find_children("*", "MeshInstance3D", true, false)[0])
	find_flat_feet()

	print("%s: %.2f m/s" % [WALK, ground_speed(func(time: float) -> void: apply(walk, time), walk.length)])
	for clip: String in CLIPS:
		bake(clip, CLIPS[clip][0], CLIPS[clip][1])
	quit()


func bake(clip: String, length: float, id: String) -> void:
	var animation := Animation.new()
	animation.resource_name = clip
	animation.length = length
	animation.loop_mode = Animation.LOOP_LINEAR
	var tracks := {}
	for bone in tracked:
		tracks[bone] = animation.add_track(Animation.TYPE_ROTATION_3D)
		animation.track_set_path(tracks[bone], "%GeneralSkeleton:" + bone)
	var hips := animation.add_track(Animation.TYPE_POSITION_3D)
	animation.track_set_path(hips, "%GeneralSkeleton:" + ROOT_BONE)

	var frames := roundi(length * FPS)
	var last := {}
	for frame in frames + 1:
		var time := length * frame / frames
		pose(clip, time / length)
		for bone in tracked:
			var rotation := skeleton.get_bone_pose_rotation(skeleton.find_bone(bone))
			if last.has(bone) and rotation.dot(last[bone]) < 0.0:
				rotation = -rotation
			last[bone] = rotation
			animation.rotation_track_insert_key(tracks[bone], time, rotation)
		# The player multiplies positions by the motion scale.
		animation.position_track_insert_key(hips, time, skeleton.get_bone_pose_position(skeleton.find_bone(ROOT_BONE)) / skeleton.motion_scale)
	animation.optimize(0.002, 0.002)

	var path := FOLDER + clip + ".tres"
	ResourceSaver.save(animation, path)
	ResourceSaver.set_uid(path, ResourceUID.text_to_id(id))
	print("%s: %.2f s, %d tracks" % [clip, length, animation.get_track_count()])
	if clip == "PanicRun":
		print("%s: %.2f m/s" % [clip, ground_speed(func(time: float) -> void: pose(clip, time / length), length)])


## Poses the skeleton at a share of a clip.
func pose(clip: String, part: float) -> void:
	apply(walk, STAND_TIME)
	skeleton.set_bone_pose_rotation(skeleton.find_bone("Hips"), skeleton.get_bone_rest(skeleton.find_bone("Hips")).basis.get_rotation_quaternion())
	var phase := part * TAU
	match clip:
		"StandPhone":
			tilt("Chest", 1.0 * sin(phase))
			for side: float in [1.0, -1.0]:
				leg(side, 3.0, 4.0, 3.0)
			stand(0.0)
		"PanicRun":
			skeleton.set_bone_pose_rotation(skeleton.find_bone("Spine"), rest_rotation("Spine"))
			skeleton.set_bone_pose_rotation(skeleton.find_bone("Chest"), rest_rotation("Chest"))
			skeleton.set_bone_pose_rotation(skeleton.find_bone("Head"), rest_rotation("Head"))
			tilt("Spine", 14.0)
			tilt("Head", -8.0)
			for side: float in [1.0, -1.0]:
				var swing := phase if side > 0.0 else phase + PI
				var bend := maxf(cos(swing + 0.5), 0.0)
				leg(side, 12.0 + 36.0 * sin(swing), 22.0 + 75.0 * bend * bend, 1.0)
				# The arms go up and down against each other.
				var wave := sin(swing)
				arm(side, Vector3(0.75, 0.75 + 0.25 * wave, 0.15), Vector3(0.15 + 0.35 * wave, 1.0, 0.25 - 0.2 * wave))
			stand(0.03 - 0.03 * cos(2.0 * phase))
		"PanicStand":
			tilt("Spine", 16.0)
			tilt("Head", 10.0)
			for side: float in [1.0, -1.0]:
				leg(side, 28.0, 46.0, 7.0)
				arm(side, Vector3(0.6, 0.35 + 0.05 * sin(phase * 2.0), 0.7), Vector3(-0.55, 0.8, -0.1 + 0.05 * sin(phase * 2.0)))
			stand(0.0)


## Points a leg: the angles are those of the thigh to the front, of the knee and of the thigh to the
## side, in degrees.
func leg(side: float, thigh: float, knee: float, spread: float) -> void:
	var name := "Left" if side > 0.0 else "Right"
	var shin := thigh - knee
	var aside := sin(deg_to_rad(spread)) * side
	aim(name + "UpperLeg", name + "LowerLeg", Vector3(aside, -cos(deg_to_rad(thigh)), sin(deg_to_rad(thigh))))
	aim(name + "LowerLeg", name + "Foot", Vector3(aside * 0.5, -cos(deg_to_rad(shin)), sin(deg_to_rad(shin))))
	# The sole follows the shin in the swing and is flat below the body.
	var foot := 0 if side > 0.0 else 1
	var sole := Basis(Vector3.RIGHT, deg_to_rad(-minf(shin + 25.0, 0.0) * 0.9))
	turn_to(skeleton.find_bone(name + "Foot"), sole * flat_foot[foot])
	skeleton.set_bone_pose_rotation(skeleton.find_bone(name + "Toes"), flat_toes[foot])


## Points an arm; x is the way out from the body on either side.
func arm(side: float, upper: Vector3, lower: Vector3) -> void:
	var name := "Left" if side > 0.0 else "Right"
	var mirror := Vector3(side, 1.0, 1.0)
	aim(name + "UpperArm", name + "LowerArm", upper * mirror)
	aim(name + "LowerArm", name + "Hand", lower * mirror)


## Puts the lower foot on the ground, or a distance above it.
func stand(height: float) -> void:
	var hips := skeleton.find_bone(ROOT_BONE)
	skeleton.set_bone_pose_position(hips, skeleton.get_bone_rest(hips).origin)
	var lowest := minf(shoe_heights(0).x, shoe_heights(1).x)
	skeleton.set_bone_pose_position(hips, skeleton.get_bone_rest(hips).origin + Vector3.UP * (GROUND + height - lowest))


func collect_shoes(body: MeshInstance3D) -> void:
	var surface := body.mesh.surface_get_arrays(0)
	var vertices: PackedVector3Array = surface[Mesh.ARRAY_VERTEX]
	var bones: PackedInt32Array = surface[Mesh.ARRAY_BONES]
	var weights: PackedFloat32Array = surface[Mesh.ARRAY_WEIGHTS]
	var influences := bones.size() / vertices.size()
	for vertex in vertices.size():
		var parts := []
		var on_foot := [0.0, 0.0]
		for i in range(vertex * influences, (vertex + 1) * influences):
			if weights[i] > 0.0:
				var bone := String(body.skin.get_bind_name(bones[i]))
				parts.append([skeleton.find_bone(bone), weights[i], body.skin.get_bind_pose(bones[i]) * vertices[vertex]])
				for foot in SIDES.size():
					if bone in [SIDES[foot] + "Foot", SIDES[foot] + "Toes"]:
						on_foot[foot] += weights[i]
		for foot in SIDES.size():
			if on_foot[foot] > 0.9:
				shoes[foot].append(parts)


## Lowest and highest point of a shoe in the present pose, m.
func shoe_heights(foot: int) -> Vector2:
	var heights := Vector2(INF, -INF)
	for parts: Array in shoes[foot]:
		var height := 0.0
		for part: Array in parts:
			height += part[1] * (skeleton.get_bone_global_pose(part[0]) * (part[2] as Vector3)).y
		heights = Vector2(minf(heights.x, height), maxf(heights.y, height))
	return heights


## The foot is flat on the ground at the time in the walk at which the shoe is least high.
func find_flat_feet() -> void:
	const STEPS := 60
	for foot in SIDES.size():
		var least := INF
		for step in STEPS:
			apply(walk, walk.length * step / STEPS)
			var heights := shoe_heights(foot)
			if heights.y - heights.x < least:
				least = heights.y - heights.x
				flat_foot[foot] = skeleton.get_bone_global_pose(skeleton.find_bone(SIDES[foot] + "Foot")).basis
				flat_toes[foot] = skeleton.get_bone_pose_rotation(skeleton.find_bone(SIDES[foot] + "Toes"))


func aim(bone: String, child: String, direction: Vector3) -> void:
	var index := skeleton.find_bone(bone)
	var now := skeleton.get_bone_global_pose(index)
	var along := now.origin.direction_to(skeleton.get_bone_global_pose(skeleton.find_bone(child)).origin)
	turn_to(index, Basis(Quaternion(along, direction.normalized())) * now.basis)


## Bends a bone to the front, degrees.
func tilt(bone: String, angle: float) -> void:
	var index := skeleton.find_bone(bone)
	turn_to(index, Basis(Vector3.RIGHT, deg_to_rad(angle)) * skeleton.get_bone_global_pose(index).basis)


func turn_to(index: int, basis: Basis) -> void:
	var parent := skeleton.get_bone_global_pose(skeleton.get_bone_parent(index)).basis
	skeleton.set_bone_pose_rotation(index, (parent.inverse() * basis).get_rotation_quaternion())


func rest_rotation(bone: String) -> Quaternion:
	return skeleton.get_bone_rest(skeleton.find_bone(bone)).basis.get_rotation_quaternion()


func apply(animation: Animation, time: float) -> void:
	skeleton.reset_bone_poses()
	for track in animation.get_track_count():
		var bone := skeleton.find_bone(bone_of(animation, track))
		match animation.track_get_type(track):
			Animation.TYPE_ROTATION_3D:
				skeleton.set_bone_pose_rotation(bone, animation.rotation_track_interpolate(track, time))
			Animation.TYPE_POSITION_3D:
				skeleton.set_bone_pose_position(bone, animation.position_track_interpolate(track, time) * skeleton.motion_scale)


func bone_of(animation: Animation, track: int) -> String:
	return animation.track_get_path(track).get_concatenated_subnames()


## Mean speed at which a foot moves back below the body, which is the speed over the ground.
func ground_speed(pose_at: Callable, length: float) -> float:
	const STEPS := 100
	var way := 0.0
	var steps := 0
	for step in STEPS:
		for side: String in SIDES:
			var bone := skeleton.find_bone(side + "Foot")
			pose_at.call(length * step / STEPS)
			var before := skeleton.get_bone_global_pose(bone).origin.z
			pose_at.call(length * (step + 1) / STEPS)
			var back := before - skeleton.get_bone_global_pose(bone).origin.z
			if back > 0.0:
				way += back
				steps += 1
	return way / (length * steps / STEPS)

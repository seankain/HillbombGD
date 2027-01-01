extends SceneTree

## Puts the models of bake_pedestrian.py into the scenes of the pedestrians and fits the rig to them.
##
## All pedestrians share the clips, which only turn the bones. So a model keeps the axes of the bones
## and gets its own lengths: of the bones, of the capsules of the ragdoll, and with motion_scale of the
## way of the hips. The scene of the woman inherits that of the man and holds only what differs.
##
## Run from the project root after changing a model or a clip:
##   godot --headless --path . --import
##   godot --headless --path . -s res://tools/fit_pedestrian.gd

const FOLDER := "res://assets/models/Npcs/"

## Model -> [scene, id of the scene, id of the mesh].
const MODELS := {
	"pedestrian_male": [FOLDER + "HumanNpc.tscn", "uid://clll8hhfeikj8", "uid://by68rtgxyrhhw"],
	"pedestrian_female": [FOLDER + "HumanNpcFemale.tscn", "uid://6w0jd0ov5vxi", "uid://descw1yqrrsu2"],
}

## Bind poses of the rig in its T-pose, in cm. They tell how the axes of the bones lie in the limbs.
const T_POSE := FOLDER + "t_pose.tres"

## Limb -> joint to which it points. The models have an A-pose, so these turn out of the T-pose, and
## what hangs on them turns along.
const LIMBS := {
	"UpperArm": "LowerArm", "LowerArm": "Hand", "Hand": "IndexIntermediate",
	"UpperLeg": "LowerLeg", "LowerLeg": "Foot",
}
const FINGERS := ["ThumbMetacarpal", "ThumbProximal", "IndexProximal", "IndexIntermediate"]

const STAND := FOLDER + "StandPhone.tres"
const ROOT_BONE := "bip_01" # carries the hips

## Height of the soles over the origin of the skeleton, m: HumanNpc.tscn lowers the model by 0.07 m and
## has the lower end of the capsule 0.009 m below its origin.
const SOLES := 0.061

const CAPSULE_RADIUS := 0.1 # of the length of the bone, as in the editor


func _initialize() -> void:
	for model: String in MODELS:
		fit(model)
	quit()


func fit(model: String) -> void:
	var path: String = MODELS[model][0]
	var source := (load(FOLDER + model + ".glb") as PackedScene).instantiate()
	var bones: Skeleton3D = source.find_children("*", "Skeleton3D", true, false)[0]
	var body: MeshInstance3D = source.find_children("*", "MeshInstance3D", true, false)[0]
	var joints := {}
	for bone in bones.get_bone_count():
		joints[bones.get_bone_name(bone)] = bones.get_bone_global_rest(bone).origin

	var pedestrian := (load(path) as PackedScene).instantiate(PackedScene.GEN_EDIT_STATE_MAIN)
	var skeleton: Skeleton3D = pedestrian.find_children("*", "Skeleton3D", true, false)[0]
	var poses := get_bind_poses(skeleton, joints)
	fit_bones(skeleton, poses)
	fit_ragdoll(skeleton, path)

	var skin := Skin.new()
	for bind in body.skin.get_bind_count():
		var bone := String(body.skin.get_bind_name(bind))
		if bone.is_empty():
			bone = bones.get_bone_name(body.skin.get_bind_bone(bind))
		skin.add_named_bind(bone, (poses[bone] as Transform3D).affine_inverse())
	skeleton.motion_scale = get_motion_scale(skeleton, body.mesh, skin)

	var mesh_path := FOLDER + model + ".res"
	var mesh := body.mesh.duplicate() as ArrayMesh
	mesh.resource_name = model
	mesh.surface_set_material(0, null)
	save(mesh, mesh_path, MODELS[model][2])
	var shown: MeshInstance3D = skeleton.get_node("Body")
	shown.mesh = load(mesh_path)
	shown.skin = skin

	var scene := PackedScene.new()
	scene.pack(pedestrian)
	save(scene, path, MODELS[model][1])
	write_ids(path)
	print("%s: motion scale %.4f, hips at %.3f m" % [path, skeleton.motion_scale, (joints["Hips"] as Vector3).y])
	pedestrian.free()
	source.free()


## Poses of the bones in which the model is bound, in the space of the skeleton.
func get_bind_poses(skeleton: Skeleton3D, joints: Dictionary) -> Dictionary:
	var t_pose: Skin = load(T_POSE)
	var straight := {}
	for bind in t_pose.get_bind_count():
		straight[String(t_pose.get_bind_name(bind))] = t_pose.get_bind_pose(bind).affine_inverse()
	var turns := {}
	var poses := {}
	# A bone comes after its parent.
	for index in skeleton.get_bone_count():
		var bone := skeleton.get_bone_name(index)
		if not joints.has(bone):
			continue
		var side := "Left" if bone.begins_with("Left") else ("Right" if bone.begins_with("Right") else "")
		var limb := bone.trim_prefix(side)
		var turn := Quaternion.IDENTITY
		if LIMBS.has(limb):
			var end: String = side + LIMBS[limb]
			var before: Vector3 = straight[end].origin - straight[bone].origin
			var after: Vector3 = joints[end] - joints[bone]
			if limb == "Hand":
				# The joint of the finger lies in the middle of the hand in one model and at its edge in the other.
				before.z = 0.0
				after.z = 0.0
			turn = Quaternion(before.normalized(), after.normalized())
		elif limb in FINGERS:
			turn = turns[side + "Hand"]
		turns[bone] = turn
		poses[bone] = Transform3D(Basis(turn) * (straight[bone] as Transform3D).basis.orthonormalized(), joints[bone])
	return poses


## Gives the bones the lengths of the model. Their axes stay.
func fit_bones(skeleton: Skeleton3D, poses: Dictionary) -> void:
	for bone in skeleton.get_bone_count():
		var place := Vector3.ZERO
		if skeleton.get_bone_name(bone) == ROOT_BONE:
			place = poses["Hips"].origin
		elif poses.has(skeleton.get_bone_name(bone)) and skeleton.get_bone_name(bone) != "Hips":
			var parent: Transform3D = poses[skeleton.get_bone_name(skeleton.get_bone_parent(bone))]
			place = parent.affine_inverse() * (poses[skeleton.get_bone_name(bone)] as Transform3D).origin
		skeleton.set_bone_rest(bone, Transform3D(skeleton.get_bone_rest(bone).basis, place))
		skeleton.set_bone_pose_position(bone, place)


## Gives the capsules of the ragdoll the lengths of the bones, in the way in which the editor creates
## them: from the joint to that of the first child.
func fit_ragdoll(skeleton: Skeleton3D, path: String) -> void:
	for physical: PhysicalBone3D in skeleton.find_children("*", "PhysicalBone3D", true, false):
		var bone := skeleton.find_bone(physical.bone_name)
		var way := skeleton.get_bone_rest(skeleton.get_bone_children(bone)[0]).origin
		if not way.is_zero_approx():
			var is_upright := way.cross(Vector3.UP).is_zero_approx()
			var turn := Basis.looking_at(way, Vector3.BACK if is_upright else Vector3.UP)
			physical.body_offset = Transform3D(turn, 0.5 * way)
			physical.joint_offset = Transform3D(Basis.IDENTITY, Vector3(0.0, 0.0, 0.5 * way.length()))
			# The capsule of the hips is thicker than long.
			if physical.bone_name != "Hips":
				var holder: CollisionShape3D = physical.get_child(0)
				if not holder.shape.resource_path.begins_with(path + "::"):
					holder.shape = holder.shape.duplicate()
				var capsule := holder.shape as CapsuleShape3D
				capsule.radius = CAPSULE_RADIUS * way.length()
				capsule.height = way.length()
		physical.transform = skeleton.get_bone_global_rest(bone) * physical.body_offset


## The scale of the way of the hips with which the soles are on the ground while standing.
func get_motion_scale(skeleton: Skeleton3D, mesh: Mesh, skin: Skin) -> float:
	var clip: Animation = load(STAND)
	var hips := 0.0
	var turns := {}
	for track in clip.get_track_count():
		var bone := clip.track_get_path(track).get_concatenated_subnames()
		if clip.track_get_type(track) == Animation.TYPE_ROTATION_3D:
			turns[bone] = clip.rotation_track_interpolate(track, 0.0)
		elif bone == ROOT_BONE:
			hips = clip.position_track_interpolate(track, 0.0).y
	var poses: Array[Transform3D] = []
	for bone in skeleton.get_bone_count():
		var name := skeleton.get_bone_name(bone)
		var rest := skeleton.get_bone_rest(bone)
		if name == ROOT_BONE:
			rest.origin.y = 0.0
		if turns.has(name):
			rest.basis = Basis(turns[name])
		var parent := skeleton.get_bone_parent(bone)
		poses.append(rest if parent < 0 else poses[parent] * rest)

	var surface := mesh.surface_get_arrays(0)
	var vertices: PackedVector3Array = surface[Mesh.ARRAY_VERTEX]
	var bones: PackedInt32Array = surface[Mesh.ARRAY_BONES]
	var weights: PackedFloat32Array = surface[Mesh.ARRAY_WEIGHTS]
	var influences := bones.size() / vertices.size()
	var lowest := INF
	for vertex in vertices.size():
		var height := 0.0
		for i in range(vertex * influences, (vertex + 1) * influences):
			if weights[i] > 0.0:
				var pose := poses[skeleton.find_bone(skin.get_bind_name(bones[i]))]
				height += weights[i] * (pose * (skin.get_bind_pose(bones[i]) * vertices[vertex])).y
		lowest = minf(lowest, height)
	return (SOLES - lowest) / hips


func save(resource: Resource, path: String, id: String) -> void:
	var uid := ResourceUID.text_to_id(id)
	ResourceSaver.save(resource, path)
	ResourceSaver.set_uid(path, uid)
	# For write_ids, if Godot has not imported the file yet.
	if not ResourceUID.has_id(uid):
		ResourceUID.add_id(uid, path)


## Only the editor writes the ids of the resources to which a scene refers. This adds them.
func write_ids(path: String) -> void:
	var lines := FileAccess.get_file_as_string(path).split("\n")
	for i in lines.size():
		if lines[i].begins_with("[ext_resource ") and not lines[i].contains(" uid="):
			var target := lines[i].get_slice(" path=\"", 1).get_slice("\"", 0)
			var id := ResourceUID.id_to_text(ResourceLoader.get_resource_uid(target))
			lines[i] = lines[i].replace(" path=", " uid=\"%s\" path=" % id)
	FileAccess.open(path, FileAccess.WRITE).store_string("\n".join(lines))

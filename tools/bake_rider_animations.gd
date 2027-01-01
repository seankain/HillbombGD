extends SceneTree

## Bakes the metarig skateboard animations onto the hilldude_v4 skeleton.
##
## The source FBX files use a Blender metarig whose exported rest pose is not a
## T-pose, so Godot's import-time humanoid retargeting (which treats animation
## keys as offsets from the rest pose) produces visibly wrong poses. Each source
## file does contain a single-frame "0TPose" clip; this tool uses that clip as
## the source reference pose instead of the rest pose.
##
## Method, per mapped bone b and sample time t (all rotations in model space):
##   target_ref(b)   = target rest, with each bone's direction aligned to the
##                     direction of the matching source bone in 0TPose
##   target(b, t)    = source(b, t) * source_0TPose(b)^-1 * target_ref(b)
## Bone-local rotations are then derived from the target hierarchy. The hips
## translation is scaled by the ratio of hip-to-toe heights of the two skeletons.
##
## The source files have no clip for pushing, tucking, riding crouched, sliding or sitting, and in their
## ollies the feet leave the board, so rider_pose_clips.gd poses those clips on top of the baked "Ride"
## pose.
##
## Run from the project root after changing the source animations:
##   godot --headless --path . -s res://tools/bake_rider_animations.gd

const TARGET_SCENE := "res://assets/models/Character/hilldude_v4.fbx"
const TARGET_SKELETON := "Armature/Skeleton3D"
const OUTPUT_PATH := "res://assets/models/Character/HillDudeV4AnimationLibrary.tres"
const REFERENCE_CLIP := "0TPose"
const SAMPLE_FPS := 30.0
const RiderPoseClips := preload("res://tools/rider_pose_clips.gd")

## Clips to bake: output name -> [source scene, source clip, loop].
## "Ride" is the first frame of the source's Ollie clip, held as a static riding stance.
const CLIPS := {
	"Ride": ["res://assets/models/Character/hilldude_animations.fbx", "metarig|Ollie", true, 0.0],
	"Ollie_001": ["res://assets/models/Character/ollie_1.fbx", "metarig|Ollie_001", false, -1.0],
}

## Target (Meshy rig) bone -> source (metarig) bone.
const BONE_MAP := {
	"Hips": "spine",
	"Spine02": "spine.001",
	"Spine01": "spine.002",
	"Spine": "spine.003",
	"neck": "spine.004",
	"Head": "spine.006",
	"LeftShoulder": "shoulder.L",
	"LeftArm": "upper_arm.L",
	"LeftForeArm": "forearm.L",
	"LeftHand": "hand.L",
	"RightShoulder": "shoulder.R",
	"RightArm": "upper_arm.R",
	"RightForeArm": "forearm.R",
	"RightHand": "hand.R",
	"LeftUpLeg": "thigh.L",
	"LeftLeg": "shin.L",
	"LeftFoot": "foot.L",
	"LeftToeBase": "toe.L",
	"RightUpLeg": "thigh.R",
	"RightLeg": "shin.R",
	"RightFoot": "foot.R",
	"RightToeBase": "toe.R",
}

## Target bone -> child used to measure that bone's direction for alignment.
## Bones without an entry keep their rest orientation relative to their parent.
const ALIGN_CHILD := {
	"Hips": "Spine02",
	"Spine02": "Spine01",
	"Spine01": "Spine",
	"Spine": "neck",
	"neck": "Head",
	"LeftShoulder": "LeftArm",
	"LeftArm": "LeftForeArm",
	"LeftForeArm": "LeftHand",
	"RightShoulder": "RightArm",
	"RightArm": "RightForeArm",
	"RightForeArm": "RightHand",
	"LeftUpLeg": "LeftLeg",
	"LeftLeg": "LeftFoot",
	"LeftFoot": "LeftToeBase",
	"RightUpLeg": "RightLeg",
	"RightLeg": "RightFoot",
	"RightFoot": "RightToeBase",
}

const ROOT_BONE := "Hips"
const TOE_BONE := "LeftToeBase"


func _init() -> void:
	var target_root: Node3D = load(TARGET_SCENE).instantiate()
	get_root().add_child(target_root)
	var target_skel: Skeleton3D = target_root.get_node(TARGET_SKELETON)

	var sources := {}
	for clip_name in CLIPS:
		var source_path: String = CLIPS[clip_name][0]
		if not sources.has(source_path):
			var src_root: Node3D = load(source_path).instantiate()
			get_root().add_child(src_root)
			sources[source_path] = src_root

	# Global transforms are only valid once the nodes are inside the tree.
	await process_frame

	var library := AnimationLibrary.new()
	for clip_name in CLIPS:
		var spec: Array = CLIPS[clip_name]
		var anim := _bake_clip(sources[spec[0]], spec[1], spec[3], target_root, target_skel)
		anim.loop_mode = Animation.LOOP_LINEAR if spec[2] else Animation.LOOP_NONE
		library.add_animation(clip_name, anim)
		print("Baked '%s' from %s:%s (%.3f s, %d tracks)" % [clip_name, spec[0], spec[1], anim.length, anim.get_track_count()])

	var skinned := target_root.find_children("*", "MeshInstance3D", true, false).filter(
		func(node: Node) -> bool: return (node as MeshInstance3D).skin != null)
	var ride := library.get_animation("Ride")
	var poser := RiderPoseClips.new(target_skel, _model_space_skeleton(target_skel, target_root),
		_bones_parent_first(target_skel), ride, skinned[0])
	poser.stand(ride)
	for clip_name in RiderPoseClips.CLIPS:
		var anim := poser.bake(clip_name, SAMPLE_FPS)
		library.add_animation(clip_name, anim)
		print("Posed '%s' (%.3f s, %d tracks)" % [clip_name, anim.length, anim.get_track_count()])

	# Fixed ids in the file, so that baking again changes only the clips that differ.
	for clip_name in library.get_animation_list():
		library.get_animation(clip_name).resource_scene_unique_id = "Animation_%s" % clip_name

	# Keep the existing UID so scenes referencing the library stay valid.
	var uid := _existing_uid(OUTPUT_PATH)
	if uid == ResourceUID.INVALID_ID:
		uid = ResourceUID.create_id()
	var err := ResourceSaver.save(library, OUTPUT_PATH)
	if err == OK:
		err = ResourceSaver.set_uid(OUTPUT_PATH, uid)
	if err != OK:
		push_error("Saving %s failed: %s" % [OUTPUT_PATH, error_string(err)])
		quit(1)
		return
	print("Saved %s (%s)" % [OUTPUT_PATH, ResourceUID.id_to_text(uid)])
	quit()


## Bakes one clip. A non-negative single_frame_time bakes a one-key pose.
func _bake_clip(src_root: Node3D, clip: String, single_frame_time: float, target_root: Node3D, target_skel: Skeleton3D) -> Animation:
	var src_player: AnimationPlayer = src_root.find_children("*", "AnimationPlayer", true, false)[0]
	var src_skel: Skeleton3D = src_root.find_children("*", "Skeleton3D", true, false)[0]

	var src_ref := _sample_source(src_player, src_skel, src_root, REFERENCE_CLIP, 0.0)
	var target_rest := _model_space_rest(target_skel, target_root)
	var target_ref := _aligned_reference(target_skel, target_root, src_ref)
	var skel_basis := _model_space_skeleton(target_skel, target_root).basis
	var motion_scale := _motion_scale(target_skel, target_rest, src_ref)

	var length: float = src_player.get_animation(clip).length
	var times: Array[float] = []
	if single_frame_time >= 0.0:
		times.append(single_frame_time)
		length = 1.0 / SAMPLE_FPS
	else:
		var count := int(ceil(length * SAMPLE_FPS))
		for i in count:
			times.append(i / SAMPLE_FPS)
		times.append(length)

	var anim := Animation.new()
	anim.length = length
	var rot_tracks := {}
	for bone in target_skel.get_bone_count():
		if not BONE_MAP.has(target_skel.get_bone_name(bone)):
			continue
		var track := anim.add_track(Animation.TYPE_ROTATION_3D)
		anim.track_set_path(track, "%s:%s" % [TARGET_SKELETON, target_skel.get_bone_name(bone)])
		rot_tracks[bone] = track
	var pos_track := anim.add_track(Animation.TYPE_POSITION_3D)
	anim.track_set_path(pos_track, "%s:%s" % [TARGET_SKELETON, ROOT_BONE])

	var root_bone := target_skel.find_bone(ROOT_BONE)
	var src_root_bone: String = BONE_MAP[ROOT_BONE]
	for i in times.size():
		var src_pose := _sample_source(src_player, src_skel, src_root, clip, times[i])
		var key_time := 0.0 if single_frame_time >= 0.0 else times[i]
		var model_rot := {}
		for bone in _bones_parent_first(target_skel):
			var name := target_skel.get_bone_name(bone)
			var parent := target_skel.get_bone_parent(bone)
			var parent_rot: Basis = model_rot[parent] if parent >= 0 else skel_basis
			var rot: Basis
			if BONE_MAP.has(name):
				var src_name: String = BONE_MAP[name]
				var delta: Basis = src_pose[src_name].basis * src_ref[src_name].basis.inverse()
				rot = (delta * target_ref[bone]).orthonormalized()
				anim.rotation_track_insert_key(rot_tracks[bone], key_time, (parent_rot.inverse() * rot).get_rotation_quaternion())
			else:
				rot = parent_rot * target_skel.get_bone_rest(bone).basis.orthonormalized()
			model_rot[bone] = rot

		var offset: Vector3 = (src_pose[src_root_bone].origin - src_ref[src_root_bone].origin) * motion_scale
		var model_pos: Vector3 = target_rest[root_bone].origin + offset
		var skel_pos := _model_space_skeleton(target_skel, target_root).affine_inverse() * model_pos
		anim.position_track_insert_key(pos_track, key_time, skel_pos)
	return anim


## Source bone transforms (model space, rotation without scale) at a clip time.
func _sample_source(player: AnimationPlayer, skel: Skeleton3D, root: Node3D, clip: String, time: float) -> Dictionary:
	player.play(clip)
	player.seek(time, true)
	player.pause()
	var skel_xform := root.global_transform.affine_inverse() * skel.global_transform
	var out := {}
	for bone in skel.get_bone_count():
		var g := skel_xform * skel.get_bone_global_pose(bone)
		out[skel.get_bone_name(bone)] = Transform3D(g.basis.orthonormalized(), g.origin)
	return out


func _model_space_skeleton(skel: Skeleton3D, root: Node3D) -> Transform3D:
	var t := root.global_transform.affine_inverse() * skel.global_transform
	return Transform3D(t.basis.orthonormalized(), t.origin)


func _model_space_rest(skel: Skeleton3D, root: Node3D) -> Dictionary:
	var skel_xform := root.global_transform.affine_inverse() * skel.global_transform
	var out := {}
	for bone in skel.get_bone_count():
		var g := skel_xform * skel.get_bone_global_rest(bone)
		out[bone] = Transform3D(g.basis.orthonormalized(), g.origin)
	return out


## Target rest rotations with bone directions aligned to the source reference pose.
func _aligned_reference(skel: Skeleton3D, root: Node3D, src_ref: Dictionary) -> Dictionary:
	var skel_xform := _model_space_skeleton(skel, root)
	var rot := {}
	var pos := {}
	for bone in _bones_parent_first(skel):
		var name := skel.get_bone_name(bone)
		var parent := skel.get_bone_parent(bone)
		var rest := skel.get_bone_rest(bone)
		var parent_rot: Basis = rot[parent] if parent >= 0 else skel_xform.basis
		var parent_pos: Vector3 = pos[parent] if parent >= 0 else skel_xform.origin
		var current := parent_rot * rest.basis.orthonormalized()
		pos[bone] = parent_pos + parent_rot * rest.origin
		if ALIGN_CHILD.has(name):
			var child := skel.find_bone(ALIGN_CHILD[name])
			var target_dir := (current * skel.get_bone_rest(child).origin).normalized()
			var src_dir: Vector3 = (src_ref[BONE_MAP[ALIGN_CHILD[name]]].origin - src_ref[BONE_MAP[name]].origin).normalized()
			current = Basis(Quaternion(target_dir, src_dir)) * current
		rot[bone] = current
	return rot


## Ratio of the hip-to-toe heights of the target rest and the source reference pose.
func _motion_scale(skel: Skeleton3D, target_rest: Dictionary, src_ref: Dictionary) -> float:
	var target_height: float = target_rest[skel.find_bone(ROOT_BONE)].origin.y - target_rest[skel.find_bone(TOE_BONE)].origin.y
	var src_height: float = src_ref[BONE_MAP[ROOT_BONE]].origin.y - src_ref[BONE_MAP[TOE_BONE]].origin.y
	return target_height / src_height


## Reads the uid from a text resource header; the UID cache is not available
## when running as a script outside the editor.
func _existing_uid(path: String) -> int:
	if not FileAccess.file_exists(path):
		return ResourceUID.INVALID_ID
	var header := FileAccess.open(path, FileAccess.READ).get_line()
	var regex := RegEx.create_from_string("uid=\"(uid://[^\"]+)\"")
	var found := regex.search(header)
	return ResourceUID.text_to_id(found.get_string(1)) if found else ResourceUID.INVALID_ID


func _bones_parent_first(skel: Skeleton3D) -> Array[int]:
	var order: Array[int] = []
	var pending: Array = Array(skel.get_parentless_bones())
	while not pending.is_empty():
		var bone: int = pending.pop_front()
		order.append(bone)
		pending.append_array(Array(skel.get_bone_children(bone)))
	return order

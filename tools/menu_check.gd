extends SceneTree

## Headless check of MainMenu.tscn, the scene with which the game begins.
##
## Loads the menu several times and checks that:
## - it is the main scene of the project;
## - every load has a seed of its own, and with it other houses and parked cars; the same seed gives the
##   same street and the same stoop again;
## - on every lot that it uses there is a stoop, all with the same steps, and the skateboarder and the
##   skateboard are in the picture, in windows of several shapes, with nothing in front of them and no
##   place for an obstacle near the line of sight.
##
## Then measures the skateboarder against the drawn stairs (CPU skinning of the mesh) and checks that:
## - in the whole clip "Sit" both soles are on a tread, the seat is on the landing and the hands rest in
##   one place;
## - the skateboard stands beside the skateboarder with its wheels on the landing.
##
## Then lets the street run and checks that vehicles and pedestrians move through it, and that the pools of
## the menu have the same vehicles and obstacles as those of the level.
##
## Then clicks and types and checks that:
## - the print on the wheel faces the camera and stands upright at first;
## - a click on the wheel makes it faster, up to its maximum, a click beside it does not, and without
##   clicks it slows down until it stands still;
## - it turns about its middle, and its picture fills the area that takes the clicks;
## - "Options" opens the options, in which a press changes a setting at once and in the file, and "Back"
##   and Escape return to the menu. The file is in a user directory of this check, which it removes again,
##   so that it does not change the settings of this computer;
## - exactly one button is highlighted, whether the mouse or the keys chose it;
## - "Start" loads the level, in a window without the scale of the menu;
## - "Exit" ends the program.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/menu_check.gd
## Exits with code 1 if a check fails.

const MENU := "res://assets/Scenes/MainMenu.tscn"
const LEVEL := "res://assets/Scenes/level.tscn"
const SETTINGS := "user://settings.cfg"
const USER_DIR := "Hillbomb3D menu check"

const SEED := 7
const WINDOWS: Array[Vector2i] = [Vector2i(1152, 648), Vector2i(1024, 768), Vector2i(1280, 800), Vector2i(1720, 720)]
const CLEARANCE := 3.0 # m, between the line of sight and the places for obstacles
const LANDING_TOLERANCE := 0.001 # m
const FOOT_BONES := ["LeftFoot", "LeftToeBase", "RightFoot", "RightToeBase"]
const HANDS := ["LeftHand", "RightHand"]
const POSE_STEP := 1.0 # s, between the poses of the clip that are measured
const SOLE_TOLERANCE := 0.01 # m
const SEAT_RANGE := Vector2(-0.03, 0.01) # m, from the landing to the lowest point of the seat; clothes give way
const HAND_TOLERANCE := 0.01 # m
const WHEEL_TOLERANCE := 0.005 # m
const BOARD_GAP := 0.02 # m, at least, between the skateboard and the skateboarder

const PRINT_TILT := 1.0 # degrees, at most
const WOBBLE := 0.005 # at most, of its radius
const WHEEL_FILL := 0.85 # at least, of the ellipse that takes the clicks
const OUTLINE_PARTS := 16 # directions

const STREET_TIME := 25.0 # s
const MOVED := 1.0 # m, in the last second of it
const TIMEOUT := 30000 # frames, for all checks together
const EXIT_TIMEOUT := 20 # frames, from the click on "Exit" to the end of the program

var failures := 0
var frames := 0
var menu: Node
var finished := false
var exiting := false # by the button of the menu
var exit_frames := 0 # since then


func _initialize() -> void:
	ProjectSettings.set_setting("application/config/use_custom_user_dir", true)
	ProjectSettings.set_setting("application/config/custom_user_dir_name", USER_DIR)
	if OS.get_user_data_dir().get_file() != USER_DIR:
		print("no user directory for the check")
		finish()
		return
	DirAccess.make_dir_recursive_absolute(OS.get_user_data_dir())
	DirAccess.remove_absolute(SETTINGS)
	_run.call_deferred()


func _process(_delta: float) -> bool:
	frames += 1
	if frames > TIMEOUT:
		print("not finished after %d frames" % TIMEOUT)
		finish()
	if exiting:
		exit_frames += 1
		if exit_frames > EXIT_TIMEOUT:
			exiting = false
			check("\"Exit\" ends the program", false)
			finish()
	return false


func _finalize() -> void:
	if OS.get_user_data_dir().get_file() == USER_DIR:
		DirAccess.remove_absolute(SETTINGS)
		DirAccess.remove_absolute(OS.get_user_data_dir())
	if exiting:
		print("   ok   \"Exit\" ends the program\nPASS: 0 failed checks")
	elif not finished:
		print("FAIL: the program has ended before the checks")
		quit(1)


## Ends the check as a failed one.
func finish() -> void:
	finished = true
	print("FAIL: %d failed checks" % failures)
	quit(1)


func check(text: String, ok: bool) -> void:
	print("   %s %s" % ["ok  " if ok else "FAIL", text])
	if not ok:
		failures += 1


func _run() -> void:
	root.size = WINDOWS[0] # has no effect before the first frame
	await check_streets()
	await check_lots()
	await open_menu(SEED)
	check_pose()
	await check_street_life()
	await check_wheel()
	await check_options()
	await check_start()
	await check_exit()


## Replaces the current scene by a new menu, and waits until its physics bodies are in place. Without a
## seed the menu draws one, as in the game.
func open_menu(run_seed := 0, lot := -1) -> void:
	if current_scene != null:
		current_scene.free()
	menu = (load(MENU) as PackedScene).instantiate()
	if run_seed != 0:
		menu.get_node("HillChunks").set("RunSeed", run_seed)
	if lot >= 0:
		menu.get_node("Stoop").set("Lots", PackedInt32Array([lot]))
	root.add_child(menu)
	current_scene = menu
	for i in 3:
		await physics_frame


## What is drawn of the houses of the chunk, as one number.
func houses() -> int:
	var buffers := []
	for node: MultiMeshInstance3D in menu.get_node("HillChunks/HillChunk/Buildings").find_children("*", "MultiMeshInstance3D", true, false):
		buffers.append(node.multimesh.buffer)
	return hash(buffers)


## The collision hulls of the cars that are parked on the street of the chunk, as one number.
func parked_cars() -> int:
	var street := menu.get_node("HillChunks/HillChunk/StreetLayout")
	var hulls := []
	for shape: CollisionShape3D in street.get_node("ParkedCars").get_children().slice(0, 2 * street.get("ParkedCarCount")):
		hulls.append((shape.shape as ConvexPolygonShape3D).points)
	return hash(hulls)


func check_streets() -> void:
	print("streets")
	var main: String = ProjectSettings.get_setting("application/run/main_scene")
	check("the project starts with the menu", ResourceUID.ensure_path(main) == MENU)
	var streets := []
	for i in 3:
		await open_menu(0 if i < 2 else streets[0].seed)
		streets.append({
			"seed": menu.get_node("HillChunks").get("ActiveRunSeed"),
			"houses": houses(),
			"cars": parked_cars(),
			"stoop": (menu.get_node("Stoop") as Node3D).global_transform,
		})
	check("another load has another seed (%d, %d)" % [streets[0].seed, streets[1].seed], streets[0].seed != streets[1].seed)
	check("and other houses and parked cars", streets[0].houses != streets[1].houses and streets[0].cars != streets[1].cars)
	check("the same seed gives the same houses, parked cars and stoop", streets[0] == streets[2])


func check_lots() -> void:
	print("lots")
	await open_menu(SEED)
	var lots: PackedInt32Array = menu.get_node("Stoop").get("Lots")
	var steps := find_treads((menu.get_node("Stoop") as Node3D).global_transform.affine_inverse())
	for lot in lots:
		await open_menu(100 + lot, lot)
		var stoop := menu.get_node("Stoop") as Node3D
		var marker := menu.get_node("HillChunks/HillChunk/Buildings/LotL%02d" % lot) as Node3D
		var camera := menu.get_node("Stoop/Camera3D") as Camera3D
		check("lot %d: on its stoop, %.1f m from the middle of the lot" % [lot, absf(marker.to_local(stoop.global_position).x)],
			marker.to_local(stoop.global_position).length() < 5.0 and camera.current)
		check("lot %d: the steps are those of the other lots" % lot, same_steps(find_treads(stoop.global_transform.affine_inverse()), steps))

		var points := seen_points()
		var covered := []
		var outside := []
		for point: String in points:
			var ray := PhysicsRayQueryParameters3D.create(camera.global_position, points[point])
			var hit := root.world_3d.direct_space_state.intersect_ray(ray)
			# The collision shape of a stoop is a box around its stairs, in which the feet and the board are.
			if not hit.is_empty() and hit.position.distance_to(points[point]) > 1.0:
				covered.append("%s by %s" % [point, hit.collider.name])
		for size in WINDOWS:
			root.size = size
			for point: String in points:
				if camera.is_position_behind(points[point]) or not root.get_visible_rect().has_point(camera.unproject_position(points[point])):
					outside.append("%s at %dx%d" % [point, size.x, size.y])
		root.size = WINDOWS[0]
		check("lot %d: the skateboarder and the skateboard are in the picture %s" % [lot, outside], outside.is_empty())

		var nearest := INF
		for place: Node3D in menu.get_node("HillChunks/HillChunk/ObstacleSpawnPoints").get_children():
			for point: String in points:
				nearest = minf(nearest, distance_to_line(stoop.to_local(place.global_position), camera.position, stoop.to_local(points[point])))
		check("lot %d: nothing in front of them %s, the next place for an obstacle %.1f m beside the line of sight" % [lot, covered, nearest],
			covered.is_empty() and nearest > CLEARANCE)


func same_steps(treads: Array, others: Array) -> bool:
	if treads.is_empty() or treads.size() != others.size():
		return false
	for i in treads.size():
		for j in 3:
			if treads[i][j].distance_to(others[i][j]) > LANDING_TOLERANCE:
				return false
	return true


## Distance of a point from the line between two others, seen from above.
func distance_to_line(point: Vector3, from: Vector3, to: Vector3) -> float:
	return flat(point).distance_to(Geometry2D.get_closest_point_to_segment(flat(point), flat(from), flat(to)))


## Points of the skateboarder and the skateboard that the camera must show.
func seen_points() -> Dictionary:
	var skeleton := menu.get_node("Stoop/Rider").find_children("*", "Skeleton3D", true, false)[0] as Skeleton3D
	var points := {}
	for bone: String in ["Head", "LeftHand", "RightHand", "LeftFoot", "RightFoot"]:
		points[bone] = skeleton.global_transform * skeleton.get_bone_global_pose(skeleton.find_bone(bone)).origin
	var deck := menu.get_node("Stoop/Skateboard/Deck") as MeshInstance3D
	var box := deck.get_aabb()
	points["nose"] = deck.global_transform * Vector3(box.end.x, box.end.y, box.get_center().z)
	points["tail"] = deck.global_transform * Vector3(box.position.x, box.end.y, box.get_center().z)
	return points


func check_pose() -> void:
	print("skateboarder")
	var stoop := menu.get_node("Stoop") as Node3D
	var to_stoop := stoop.global_transform.affine_inverse()
	var treads := find_treads(to_stoop)
	var landing := tread_below(treads, Vector3(0.0, 0.1, 0.5))
	check("%d triangles of treads, the landing at %.4f m" % [treads.size(), landing], absf(landing) < 0.1)

	var rider := menu.get_node("Stoop/Rider") as Node3D
	var skeleton := rider.find_children("*", "Skeleton3D", true, false)[0] as Skeleton3D
	var instance := rider.find_children("*", "MeshInstance3D", true, false)[0] as MeshInstance3D
	var body := read_skin(instance, skeleton)
	var feet: Array[int] = []
	for bone: String in FOOT_BONES:
		feet.append(skeleton.find_bone(bone))
	var board := box_of(menu.get_node("Stoop/Skateboard"), to_stoop)

	var player := menu.get_node("Stoop/AnimationPlayer") as AnimationPlayer
	check("plays \"Sit\", a loop", player.current_animation == "Sit" and player.get_animation("Sit").loop_mode == Animation.LOOP_LINEAR)
	var soles := {"Left": Vector2(INF, -INF), "Right": Vector2(INF, -INF)}
	var seat := Vector2(INF, -INF)
	var hands := {}
	var touching := 0
	for step in int(player.current_animation_length / POSE_STEP):
		player.seek(step * POSE_STEP, true)
		var poses: Array[Transform3D] = []
		for bone in skeleton.get_bone_count():
			poses.append(to_stoop * skeleton.global_transform * skeleton.get_bone_global_pose(bone))
		var lowest := {"Left": INF, "Right": INF, "seat": INF}
		for vertex: Array in body:
			var place := Vector3.ZERO
			for part: Array in vertex:
				place += part[2] * (poses[part[0]] * (part[1] as Vector3))
			if board.grow(BOARD_GAP).has_point(place):
				touching += 1
			var height := tread_below(treads, place)
			if height == -INF:
				continue
			var strongest: int = vertex[0][0]
			if strongest in feet:
				var side := "Left" if skeleton.get_bone_name(strongest).begins_with("Left") else "Right"
				lowest[side] = minf(lowest[side], place.y - height)
			elif absf(height - landing) < LANDING_TOLERANCE:
				lowest.seat = minf(lowest.seat, place.y - height)
		for side: String in soles:
			soles[side] = Vector2(minf(soles[side].x, lowest[side]), maxf(soles[side].y, lowest[side]))
		seat = Vector2(minf(seat.x, lowest.seat), maxf(seat.y, lowest.seat))
		for hand: String in HANDS:
			var box: AABB = hands.get(hand, AABB(poses[skeleton.find_bone(hand)].origin, Vector3.ZERO))
			hands[hand] = box.expand(poses[skeleton.find_bone(hand)].origin)
	player.play("Sit")

	for side: String in soles:
		check("%s sole %.4f to %.4f m above the stairs" % [side, soles[side].x, soles[side].y],
			absf(soles[side].x) < SOLE_TOLERANCE and absf(soles[side].y) < SOLE_TOLERANCE)
	check("seat %.4f to %.4f m above the landing" % [seat.x, seat.y], seat.x > SEAT_RANGE.x and seat.y < SEAT_RANGE.y)
	for hand: String in HANDS:
		check("%s moves by %.4f m" % [hand, hands[hand].size.length()], hands[hand].size.length() < HAND_TOLERANCE)
	check("skateboard %.4f m above the landing" % (board.position.y - landing), absf(board.position.y - landing) < WHEEL_TOLERANCE)
	check("and clear of the skateboarder", touching == 0)


## Triangles of the drawn stairs that face up, in the frame of the stoop.
func find_treads(to_stoop: Transform3D) -> Array:
	var treads := []
	var place := AABB(Vector3(-0.95, -0.7, 0.0), Vector3(2.0, 0.8, 1.6))
	for node: MultiMeshInstance3D in menu.get_node("HillChunks/HillChunk/Buildings").find_children("Door", "MultiMeshInstance3D", true, false):
		var faces := node.multimesh.mesh.get_faces()
		var buffer := node.multimesh.buffer
		var stride := buffer.size() / node.multimesh.instance_count
		for i in node.multimesh.instance_count:
			var b := buffer.slice(i * stride, i * stride + 12)
			var at := Transform3D(Vector3(b[0], b[4], b[8]), Vector3(b[1], b[5], b[9]), Vector3(b[2], b[6], b[10]), Vector3(b[3], b[7], b[11]))
			var to_frame := to_stoop * node.global_transform * at
			if to_frame.origin.length() > 2.0:
				continue
			for j in range(0, faces.size(), 3):
				var triangle := PackedVector3Array([to_frame * faces[j], to_frame * faces[j + 1], to_frame * faces[j + 2]])
				var normal := (triangle[1] - triangle[0]).cross(triangle[2] - triangle[0]).normalized()
				if absf(normal.y) > 0.99 and place.has_point(triangle[0]) and place.has_point(triangle[1]) and place.has_point(triangle[2]):
					treads.append(triangle)
	return treads


## Height of the highest tread under a point, or a little above it, or -INF beside the stairs.
func tread_below(treads: Array, place: Vector3) -> float:
	var height := -INF
	for triangle: PackedVector3Array in treads:
		if triangle[0].y > height and triangle[0].y < place.y + 0.1 \
				and Geometry2D.point_is_inside_triangle(Vector2(place.x, place.z), flat(triangle[0]), flat(triangle[1]), flat(triangle[2])):
			height = triangle[0].y
	return height


func flat(point: Vector3) -> Vector2:
	return Vector2(point.x, point.z)


## The vertices of a mesh, each a list of [bone, place in the bone's space, weight], the strongest first.
func read_skin(instance: MeshInstance3D, skeleton: Skeleton3D) -> Array:
	var skin := instance.skin
	var bones: Array[int] = []
	for bind in skin.get_bind_count():
		var bone_name := skin.get_bind_name(bind)
		bones.append(skeleton.find_bone(bone_name) if bone_name else skin.get_bind_bone(bind))
	var body := []
	for surface in instance.mesh.get_surface_count():
		var arrays := instance.mesh.surface_get_arrays(surface)
		var vertices: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
		var binds: PackedInt32Array = arrays[Mesh.ARRAY_BONES]
		var weights: PackedFloat32Array = arrays[Mesh.ARRAY_WEIGHTS]
		var per_vertex := binds.size() / vertices.size()
		for i in vertices.size():
			var vertex := []
			for j in range(i * per_vertex, (i + 1) * per_vertex):
				if weights[j] > 0.0:
					vertex.append([bones[binds[j]], skin.get_bind_pose(binds[j]) * vertices[i], weights[j]])
			vertex.sort_custom(func(a: Array, b: Array) -> bool: return a[2] > b[2])
			body.append(vertex)
	return body


## Box around the meshes of a model.
func box_of(model: Node, to_frame: Transform3D) -> AABB:
	var box := AABB()
	for mesh: MeshInstance3D in model.find_children("*", "MeshInstance3D", true, false):
		var at := to_frame * mesh.global_transform
		for vertex in mesh.mesh.get_faces():
			box = box.expand(at * vertex) if box.has_surface() or box.position != Vector3.ZERO else AABB(at * vertex, Vector3.ZERO)
	return box


func check_street_life() -> void:
	print("street")
	var bodies := {"NpcCar.cs": {}, "MobileNpc.cs": {}}
	for i in int((STREET_TIME - 1.0) * 60.0):
		await physics_frame
	for node in menu.find_children("*", "PhysicsBody3D", true, false):
		var script := node.get_script() as Script
		if script != null and node.visible and bodies.has(script.resource_path.get_file()):
			bodies[script.resource_path.get_file()][node] = node.global_position
	for i in 60:
		await physics_frame
	for kind: String in bodies:
		var moving := 0
		for node: Node3D in bodies[kind]:
			if node.visible and node.global_position.distance_to(bodies[kind][node]) > MOVED:
				moving += 1
		check("%s: %d on the street after %d s, %d of them moving" % [kind.get_basename(), bodies[kind].size(), STREET_TIME, moving], moving > 0)

	var level := (load(LEVEL) as PackedScene).instantiate()
	check("the vehicles are those of the level", menu.get_node("TrafficPool").get("NpcCarScenes") == level.get_node("TrafficPool").get("NpcCarScenes"))
	check("the obstacles are those of the level", menu.get_node("ObstaclePool").get("ObstacleScenes") == level.get_node("ObstaclePool").get("ObstacleScenes"))
	level.free()


func check_wheel() -> void:
	print("wheel")
	var wheel := menu.get_node("Canvas/Menu/Wheel") as Control
	var model := wheel.get("Wheel") as Node3D
	var area := wheel.get_global_rect()
	var centre := area.get_center()
	var angle := model.rotation.x
	var tilt := print_tilt(wheel)
	check("its print faces the camera and leans by %.1f°" % tilt, absf(tilt) < PRINT_TILT)
	for i in 30:
		await process_frame
	check("stands still", wheel.get("Speed") == 0.0 and model.rotation.x == angle)
	await click(area.position + Vector2(8, 8)) # a corner of the picture
	check("a click beside it does nothing", wheel.get("Speed") == 0.0)

	var speeds := [0.0]
	for i in 12:
		await click(centre if i % 2 == 0 else area.position + area.size * Vector2(0.5, 0.06))
		speeds.append(wheel.get("Speed"))
	var highest: float = wheel.get("MaxSpeed")
	var rising := 0
	while rising < 12 and speeds[rising + 1] > speeds[rising]:
		rising += 1
	check("%d clicks in a row speed it up: %s rad/s" % [rising, speeds.slice(1, rising + 1).map(func(s: float) -> String: return "%.1f" % s)], rising >= 5)
	check("further ones keep it at its maximum, %.0f rad/s" % highest, speeds.max() <= highest and speeds[-1] > highest - 1.0)

	angle = model.rotation.x
	await process_frame
	var turned := angle_difference(angle, model.rotation.x)
	check("turns by %.3f rad in a frame" % turned, absf(absf(turned) - wheel.get("Speed") / 60.0) < 0.001)
	var time := 0.0
	var speed: float = wheel.get("Speed")
	var slower := true
	while speed > 0.0 and time < 60.0:
		await process_frame
		time += 1.0 / 60.0
		slower = slower and wheel.get("Speed") < speed
		speed = wheel.get("Speed")
	check("slows down all the time and stands still after %.1f s" % time, slower and speed == 0.0 and time > 5.0)
	angle = model.rotation.x
	await process_frame
	check("and stays there", model.rotation.x == angle)

	var wobble := wheel_wobble(wheel)
	check("the axis about which it turns is %.4f of its radius away from its middle" % wobble, wobble < WOBBLE)
	var outline := Vector2(INF, -INF)
	for i in 8:
		model.rotation.x = i * TAU / 8.0
		var part := wheel_outline(wheel)
		outline = Vector2(minf(outline.x, part.x), maxf(outline.y, part.y))
	check("its outline is %.3f to %.3f of the ellipse that takes the clicks" % [outline.x, outline.y], outline.x > WHEEL_FILL and outline.y <= 1.0)


## Angle in the picture from straight up to the top of the print, in degrees, or INF if the side with the
## print does not face the camera.
func print_tilt(wheel: Control) -> float:
	var surface := wheel.get("Surface") as ShaderMaterial
	var centre: Vector2 = surface.get_shader_parameter("print_centre")
	var radii: Vector2 = surface.get_shader_parameter("print_radii")
	var view := wheel.get("View") as SubViewport
	var camera := view.get_camera_3d()
	var mesh := view.find_children("*", "MeshInstance3D", true, false)[0] as MeshInstance3D
	var arrays := mesh.mesh.surface_get_arrays(0)
	var top := Vector2.ZERO
	var normal := Vector3.ZERO
	for i in arrays[Mesh.ARRAY_VERTEX].size():
		var place: Vector2 = (arrays[Mesh.ARRAY_TEX_UV][i] - centre) / radii
		if place.length() < 1.05:
			top -= place.y * (camera.unproject_position(mesh.global_transform * arrays[Mesh.ARRAY_VERTEX][i]) - view.size / 2.0)
			normal += mesh.global_basis * arrays[Mesh.ARRAY_NORMAL][i]
	if normal.normalized().dot(camera.global_basis.z) < 0.5:
		return INF
	return rad_to_deg(Vector2.UP.angle_to(top))


## Distance of the middle of the wheel from the axis about which it turns, relative to its radius.
func wheel_wobble(wheel: Control) -> float:
	var model := wheel.get("Wheel") as Node3D
	var mesh := model.find_children("*", "MeshInstance3D", true, false)[0] as MeshInstance3D
	var to_model := model.global_transform.affine_inverse() * mesh.global_transform
	var vertices := mesh_vertices(mesh)
	var box := AABB(to_model * vertices[0], Vector3.ZERO)
	for vertex in vertices:
		box = box.expand(to_model * vertex)
	var middle := box.get_center()
	return Vector2(middle.y, middle.z).length() / (0.5 * box.size.y)


## Mesh.get_faces() would round them to 0.0001, which is 1 % of the radius of the wheel's mesh.
func mesh_vertices(mesh: MeshInstance3D) -> PackedVector3Array:
	return mesh.mesh.surface_get_arrays(0)[Mesh.ARRAY_VERTEX]


## Least and largest distance, over all directions, of the outline of the wheel from the centre of its
## picture, relative to the ellipse that the picture encloses.
func wheel_outline(wheel: Control) -> Vector2:
	var view := wheel.get("View") as SubViewport
	var camera := view.get_camera_3d()
	var reach := PackedFloat32Array()
	reach.resize(OUTLINE_PARTS)
	for mesh: MeshInstance3D in view.find_children("*", "MeshInstance3D", true, false):
		for vertex in mesh_vertices(mesh):
			var place := camera.unproject_position(mesh.global_transform * vertex) / Vector2(view.size) * 2.0 - Vector2.ONE
			var part := posmod(roundi(place.angle() / TAU * OUTLINE_PARTS), OUTLINE_PARTS)
			reach[part] = maxf(reach[part], place.length())
	return Vector2(Array(reach).min(), Array(reach).max())


func check_options() -> void:
	print("options")
	var entries := menu.get_node("Canvas/Menu/Entries") as Control
	var options := menu.get_node("Canvas/Menu/OptionsMenu") as Control
	check("\"Start\" is highlighted first", highlighted() == ["Start"])
	await press("ui_down")
	check("a key moves the highlight to \"Options\"", highlighted() == ["Options"])
	await move(entries.get_node("Exit").get_global_rect().get_center())
	check("the mouse moves it to \"Exit\"", highlighted() == ["Exit"])
	await click_button(entries.get_node("Options"))
	check("\"Options\" opens the options", options.visible and not entries.visible and highlighted().size() == 1)

	var samples := root.msaa_3d
	await click_button(options.get_node("AntiAliasing"))
	var file := ConfigFile.new()
	file.load(SETTINGS)
	check("a press changes the anti-aliasing (%d to %d)" % [samples, root.msaa_3d], root.msaa_3d == samples + 1 and highlighted() == ["AntiAliasing"])
	check("and the file (%s)" % file.get_value("display", "AntiAliasing", "no value"), file.get_value("display", "AntiAliasing", -1) == root.msaa_3d)
	await click_button(options.get_node("Back"))
	check("\"Back\" closes them", entries.visible and not options.visible and highlighted() == ["Options"])
	await press("ui_accept")
	check("Enter opens them", options.visible and not entries.visible)
	await press("ui_cancel")
	check("Escape closes them", entries.visible and not options.visible and highlighted() == ["Options"])

	# The settings of the file are in force after a start of the game.
	root.msaa_3d = samples
	await open_menu(SEED)
	check("the next start applies the file", root.msaa_3d == samples + 1)
	root.msaa_3d = samples


func check_start() -> void:
	print("start")
	check("the canvas of the menu is scaled", root.content_scale_mode == Window.CONTENT_SCALE_MODE_CANVAS_ITEMS)
	await click_button(menu.get_node("Canvas/Menu/Entries/Start"))
	for i in 5:
		await process_frame
	check("\"Start\" loads the level", current_scene != null and current_scene.scene_file_path == LEVEL)
	check("with a skateboarder to play", get_first_node_in_group("Player") != null)
	check("and a canvas that is not scaled", root.content_scale_mode == Window.CONTENT_SCALE_MODE_DISABLED)


func check_exit() -> void:
	print("exit")
	await open_menu(SEED)
	if failures > 0:
		finish()
		return
	exiting = true # _process and _finalize tell the result
	await click_button(menu.get_node("Canvas/Menu/Entries/Exit"))


## Names of the buttons that are drawn highlighted.
func highlighted() -> Array:
	return menu.get_node("Canvas").find_children("*", "Button", true, false) \
		.filter(func(button: Button) -> bool: return button.is_visible_in_tree() and button.has_focus(true)) \
		.map(func(button: Button) -> String: return button.name)


func move(to: Vector2) -> void:
	var event := InputEventMouseMotion.new()
	event.position = root.get_final_transform() * to
	event.global_position = event.position
	Input.parse_input_event(event)
	await process_frame


func click(at: Vector2) -> void:
	await move(at)
	for pressed: bool in [true, false]:
		var event := InputEventMouseButton.new()
		event.button_index = MOUSE_BUTTON_LEFT
		event.pressed = pressed
		event.position = root.get_final_transform() * at
		event.global_position = event.position
		Input.parse_input_event(event)
		await process_frame


func click_button(button: Button) -> void:
	await click(button.get_global_rect().get_center())


func press(action: String) -> void:
	for pressed: bool in [true, false]:
		var event := InputEventAction.new()
		event.action = action
		event.pressed = pressed
		Input.parse_input_event(event)
		await process_frame

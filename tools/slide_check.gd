extends "res://tools/ride_check.gd"

## Headless check of the clips that the rider shows at speed and in powerslides in BoardController.tscn.
##
## Rides on a plane with scripted input and the board overrides of level.tscn, and checks that:
## - the rider crouches from CruiseSpeed on and stands up again when a slide has stopped the board;
## - in a powerslide to the left the chest faces down the hill, in one to the right the back does; in
##   both the rider looks along the travel, leans uphill of it with the hips and keeps the feet on the
##   deck, also when the board rolls backward;
## - the slide gives way to the recovery and that to the crouch, or to the tuck when Forward is held;
## - a jump out of a slide shows the ollie, and a slide off a ledge lasts until the landing;
## - no bone jumps in any of these changes, nor when a slide lasts for only a few steps;
## - a slide at a standstill shows no slide.
##
## Run from the project root after building the C# project:
##   godot --headless --path . --fixed-fps 60 -s res://tools/slide_check.gd
## Exits with code 1 if a check fails.

const LARGEST_MOVE := 0.12 # m per step, of any bone, as in push_tuck_check.gd
const SLIDE_STEPS := 45 # longer than the clip into a slide and its cross-fade
const RECOVER_STEPS := 80 # longer than the clip out of a slide
const FRONTSIDE_LOOK := 0.9 # cosine of the angle between the rider's look and the travel, seen from above
const BACKSIDE_LOOK := 0.7 # the rider looks over the shoulder
const FACING := 0.8 # cosine of the angle between the hips' facing and the travel
const UPHILL_HIPS := 0.12 # m
const BALL_TOLERANCE := 0.01 # m, height of the ball of a foot against its place in the riding stance
const SPEED := 9.0 # m/s at the start of a slide


func run_checks() -> void:
	await check_cruise()
	for steer: String in ["Left", "Right"]:
		await check_slide(steer, false)
		await check_slide(steer, true)
	await check_short_slides()
	await check_tucked_slide()
	await check_jump_out()
	await check_ledge()
	await check_stop()


func check_cruise() -> void:
	print("== riding down the street")
	await start(STREET_SLOPE)
	var crouches_at := 0.0
	while player.assigned_animation == "Ride":
		await physics_frame
		crouches_at = board.get("Speed")
	check("crouches at %.2f m/s" % crouches_at, absf(crouches_at - float(board.get("CruiseSpeed"))) < 0.1)
	var moved: float = await largest_move(120)
	check_cruising()
	check("looks along the travel: %.2f, no bone moves more than %.3f m in a step" % [look(), moved], look() > FRONTSIDE_LOOK and moved < LARGEST_MOVE)


func check_slide(steer: String, backward: bool) -> void:
	print("== powerslide to the %s%s" % [steer.to_lower(), ", rolling backward" if backward else ""])
	await ride_to_speed(backward)
	var frontside := steer == "Left"
	var moved: float = await slide(steer, SLIDE_STEPS)
	var clip := "SlideFrontsideHold" if frontside else "SlideBacksideHold"
	var facing := facing_along_travel()
	check("sliding %s, clip %s, hips face the travel by %.2f, look %.2f, no bone moves more than %.3f m in a step" % [
		board.get("IsSliding"), player.assigned_animation, facing, look(), moved],
		board.get("IsSliding") and player.assigned_animation == clip and moved < LARGEST_MOVE
		and (facing > FACING if frontside else facing < -FACING) and look() > (FRONTSIDE_LOOK if frontside else BACKSIDE_LOOK))
	var feet := 0.5 * (place("LeftToeBase", shown) + place("RightToeBase", shown))
	var uphill := -along_travel(place("Hips", shown) - feet)
	check("the hips are %.2f m uphill of the balls of the feet" % uphill, uphill > UPHILL_HIPS)
	var off_deck := maxf(absf(place("LeftToeBase", shown).y - place("LeftToeBase", standing).y), absf(place("RightToeBase", shown).y - place("RightToeBase", standing).y))
	check("the balls of the feet are at most %.4f m above or below their places" % off_deck, off_deck < BALL_TOLERANCE)

	release()
	moved = await largest_move(10)
	check("released: clip %s" % player.assigned_animation, player.assigned_animation == "SlideRecover")
	moved = maxf(moved, await largest_move(RECOVER_STEPS))
	check("rides on, looks along the travel by %.2f, no bone moves more than %.3f m in a step" % [look(), moved], look() > BACKSIDE_LOOK and moved < LARGEST_MOVE)
	check_cruising()


func check_short_slides() -> void:
	print("== powerslides of a few steps, one after the other")
	await ride_to_speed(false)
	var moved := 0.0
	for steps_held: int in [1, 3, 6, 12]:
		for steer: String in ["Left", "Right"]:
			moved = maxf(moved, await slide(steer, steps_held))
			release()
			moved = maxf(moved, await largest_move(steps_held + 3))
	moved = maxf(moved, await largest_move(RECOVER_STEPS))
	check("no bone moves more than %.3f m in a step" % moved, moved < LARGEST_MOVE)
	check_cruising()


func check_tucked_slide() -> void:
	print("== powerslide out of the tuck, with Forward held")
	await ride_to_speed(false)
	Input.action_press("Forward")
	await run(SLIDE_STEPS)
	var moved: float = await slide("Left", SLIDE_STEPS)
	var clip := player.assigned_animation
	Input.action_release("Left")
	Input.action_release("SpeedRotate")
	moved = maxf(moved, await largest_move(SLIDE_STEPS))
	check("clip %s, then %s, no bone moves more than %.3f m in a step" % [clip, player.assigned_animation, moved],
		clip == "SlideFrontsideHold" and player.assigned_animation == "Tuck" and moved < LARGEST_MOVE)


func check_jump_out() -> void:
	print("== jump out of a powerslide")
	await ride_to_speed(false)
	await slide("Right", SLIDE_STEPS)
	release()
	await press_once("Jump")
	check("clip %s" % player.assigned_animation, player.assigned_animation == "Ollie")
	while not board.get("Grounded"):
		await physics_frame
	await run(RECOVER_STEPS)
	check_cruising()


func check_ledge() -> void:
	print("== powerslide off a ledge")
	await start(STREET_SLOPE, 1.0, 20.0)
	while float(board.get("Speed")) < 8.0:
		await physics_frame
	await slide("Left", 1)
	var clips := {}
	var in_air := 0
	for i in 240:
		await physics_frame
		clips[String(player.assigned_animation)] = true
		if not board.get("Grounded"):
			in_air += 1
		elif in_air > 0:
			break
	check("in the air for %.2f s: clips %s" % [in_air * STEP, clips.keys()], in_air > 5 and clips.keys() == ["SlideFrontside", "SlideFrontsideHold"])


func check_stop() -> void:
	print("== powerslide to a stop on the flat")
	await start(0.0)
	Input.action_press("SpeedRotate")
	Input.action_press("Left")
	await run(SLIDE_STEPS)
	check("at a standstill: clip %s" % player.assigned_animation, player.assigned_animation == "Ride")
	release()
	await start(0.0)
	Input.action_press("Forward")
	while float(board.get("Speed")) < 5.5:
		await physics_frame
	Input.action_release("Forward")
	while board.get("Stance") == PUSHING:
		await physics_frame
	await run(SLIDE_STEPS)
	var clips: Array[String] = []
	Input.action_press("SpeedRotate")
	Input.action_press("Left")
	for i in 240:
		await physics_frame
		if clips.is_empty() or clips[-1] != player.assigned_animation:
			clips.append(player.assigned_animation)
	check("held for 4 s, down to %.2f m/s: clips %s" % [board.get("Speed"), clips],
		clips == ["SlideFrontside", "SlideFrontsideHold", "Ride"])
	release()


## Rides down the street up to SPEED, rolling backward after half a turn in the air if asked to.
func ride_to_speed(backward: bool) -> void:
	await start(STREET_SLOPE)
	if backward:
		await run(60)
		await press_once("Jump")
		Input.action_press("SpeedRotate")
		Input.action_press("Right")
		var turned := 0.0
		var yaw: float = board.get("BoardYaw")
		while turned < 175.0 and not (board.get("Grounded") and turned > 30.0):
			await physics_frame
			turned += absf(rad_to_deg(wrapf(float(board.get("BoardYaw")) - yaw, -PI, PI)))
			yaw = board.get("BoardYaw")
		release()
		await run(90)
	while float(board.get("Speed")) < SPEED:
		await physics_frame


## Slides for some steps and returns the farthest any bone moves in one of them.
func slide(steer: String, count: int) -> float:
	Input.action_press("SpeedRotate")
	Input.action_press(steer)
	return await largest_move(count)


func release() -> void:
	for action in ["SpeedRotate", "Left", "Right"]:
		Input.action_release(action)


## Component along the travel of an offset in the board's space, m, on the deck: its height does not
## count, which on a slope would be a part of the travel.
func along_travel(offset: Vector3) -> float:
	var yaw: float = board.get("TravelYaw")
	var travel := board.global_basis.inverse() * Vector3(sin(yaw), 0.0, cos(yaw))
	return Vector2(offset.x, offset.z).dot(Vector2(travel.x, travel.z).normalized())


## Cosine of the angle between the rider's look and the travel, seen from above.
func look() -> float:
	return level_cosine(place("headfront", shown) - place("Head", shown))


## The same for the direction that the hips face.
func facing_along_travel() -> float:
	return level_cosine((place("LeftUpLeg", shown) - place("RightUpLeg", shown)).cross(Vector3.UP))


func level_cosine(direction: Vector3) -> float:
	var level := board.global_basis * direction
	var yaw: float = board.get("TravelYaw")
	return Vector2(level.x, level.z).normalized().dot(Vector2(sin(yaw), cos(yaw)))

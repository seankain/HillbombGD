extends RefCounted

## Poses the rider clips that have no source animation of their own: "Push", "Tuck", "Ollie", "Land",
## "Cruise", the powerslides and "Sit".
##
## Used by bake_rider_animations.gd. All but "Land" and "Sit" start from the baked "Ride" pose, "Push"
## and "Land" end with it, and "Land" starts where "Ollie" ends, so the stances follow each other
## without a jump. "Cruise", the crouch at speed, is held instead of "Ride"; each slide's entry ends
## where its "Hold" starts, and "SlideRecover" ends in "Cruise". "Sit", the idle of the main menu, joins
## none of them.
## The keys below give offsets from the riding pose in model space: +X toward the nose (the rider's
## left), +Y up, +Z the way the rider faces (the board's right side). The legs follow the hips and the
## feet with a two-bone IK, so a foot that is on the deck stays where it is.
##
## In the source one foot of the riding pose hovers over the deck, so stand() first puts both soles down
## to the height of the lower one, by the vertices of the mesh.
##
## Keys, joined by monotone cubic curves that do not overshoot: a list with one Vector3 per time in
## "times", s, a dictionary of time and Vector3, or one Vector3 for the whole clip:
##   hips                 shift of the hips, m
##   pelvis, chest, head  turn toward the nose, lean forward, tilt to the right, degrees; the spine and
##                        the neck are spread between them
##   left_arm, left_forearm, right_arm, right_forearm
##                        direction in the chest's own axes, that is before the chest turns and leans
##   left_ball, right_ball
##                        shift of the ball of the foot, m
##   left_foot, right_foot
##                        turn toward the nose, heel lift, toe bend, degrees, about the ball
## With "on_deck" both feet are moved up or down in every pose until their soles touch the deck.

const RIDE_ARMS := {
	"left_arm": Vector3(0.57, -0.72, 0.41),
	"left_forearm": Vector3(0.63, -0.68, 0.36),
	"right_arm": Vector3(-0.75, -0.65, 0.08),
	"right_forearm": Vector3(-0.26, -0.86, 0.43),
}

## Arms and feet at the touchdown, where "Ollie" ends and "Land" starts: the feet above the bolts.
const LANDING := {
	"left_arm": Vector3(0.80, -0.39, 0.45),
	"left_forearm": Vector3(0.25, 0.25, 0.94),
	"right_arm": Vector3(-0.90, -0.27, 0.08),
	"right_forearm": Vector3(-0.55, 0.51, 0.66),
	"left_ball": Vector3(0.145, 0.0, 0.0),
	"left_foot": Vector3(16, 0, 0),
	"right_ball": Vector3(-0.10, 0.0, -0.03),
	"right_foot": Vector3.ZERO,
}

## The pose at speed, in which "Cruise" and "SlideRecover" end and the slides start.
const CRUISING := {
	"hips": Vector3(0.0, -0.15, -0.07),
	"pelvis": Vector3(27, 13, 0),
	"chest": Vector3(50, 34, 2),
	"head": Vector3(10, 3, 0),
	"left_arm": Vector3(0.34, -0.86, 0.30),
	"left_forearm": Vector3(0.18, -0.74, 0.64),
	"right_arm": Vector3(-0.32, -0.76, 0.56),
	"right_forearm": Vector3(-0.10, -0.70, 0.70),
	"left_ball": Vector3(0.07, 0.0, 0.0),
	"left_foot": Vector3(18, 0, 0),
	"right_ball": Vector3(-0.05, 0.0, -0.01),
	"right_foot": Vector3(4, 0, 0),
}

## A powerslide with the chest downhill, which is the board's right side.
const FRONTSIDE := {
	"hips": Vector3(0.08, -0.18, -0.03),
	"pelvis": Vector3(6, 13, 0),
	"chest": Vector3(10, 30, 0),
	"head": Vector3(-60, 6, 0),
	"left_arm": Vector3(0.97, -0.02, -0.25),
	"left_forearm": Vector3(0.95, 0.12, -0.28),
	"right_arm": Vector3(-0.88, 0.42, 0.08),
	"right_forearm": Vector3(-0.78, 0.62, -0.05),
	"left_ball": Vector3(0.07, 0.0, 0.0),
	"left_foot": Vector3(4, 0, 0),
	"right_ball": Vector3(-0.05, 0.0, -0.01),
	"right_foot": Vector3(-4, 0, 0),
}

## The same with the back downhill.
const BACKSIDE := {
	"hips": Vector3(0.0, -0.23, 0.06),
	"pelvis": Vector3(32, 8, 0),
	"chest": Vector3(66, 17, 0),
	"head": Vector3(80, 2, 0),
	"left_arm": Vector3(0.94, 0.26, 0.14),
	"left_forearm": Vector3(0.90, 0.38, 0.15),
	"right_arm": Vector3(-0.96, -0.04, -0.26),
	"right_forearm": Vector3(-0.86, 0.42, 0.0),
	"left_ball": Vector3(0.07, 0.0, 0.0),
	"left_foot": Vector3(24, 0, 0),
	"right_ball": Vector3(-0.05, 0.0, -0.01),
	"right_foot": Vector3(8, 0, 0),
}

## Seated with the hands on the thighs, breathed in and out. The arms are solved for the same two places
## of the wrists, so the hands stay there while the chest moves.
const BREATHED_IN := {
	"chest": Vector3(10, 39, 2),
	"left_arm": Vector3(0.159, -0.763, 0.627),
	"left_forearm": Vector3(-0.303, -0.286, 0.909),
	"right_arm": Vector3(-0.127, -0.884, 0.450),
	"right_forearm": Vector3(0.240, -0.134, 0.962),
}

const BREATHED_OUT := {
	"chest": Vector3(10, 41, 2),
	"left_arm": Vector3(0.174, -0.762, 0.624),
	"left_forearm": Vector3(-0.314, -0.251, 0.916),
	"right_arm": Vector3(-0.131, -0.882, 0.452),
	"right_forearm": Vector3(0.245, -0.105, 0.964),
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
		"on_deck": true,
		"times": [0.0, 0.4],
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
		"right_ball": Vector3.ZERO,
		"right_foot": [Vector3.ZERO, Vector3(20, 14, 14)],
	},
	# An ollie, from the pop to the touchdown. BoardController pitches the board under the feet, tail
	# down at first and level from "tucked" on; the feet stay on the deck and are given here for a
	# level one. The board shoots up at once, so in the first tenth of a second the legs give way as
	# fast, and the hips gather speed on their own. The back foot goes to the tail and pops it off its
	# ball; the front foot slides up to the front bolts while it levels the board, and the knees come up
	# to the chest. From "tucked" to "reach" the clip is stretched over the flight; then the legs reach
	# for the ground. In a flight shorter than the clip all of it from "popped" on runs faster.
	"Ollie": {
		"fps": 60.0,
		"length": 0.75,
		"loop": false,
		"on_deck": true,
		"markers": {"popped": 0.10, "tucked": 0.38, "reach": 0.50},
		"hips": {
			0.0: Vector3.ZERO, 0.017: Vector3(-0.01, -0.079, 0.0), 0.033: Vector3(-0.02, -0.139, -0.005),
			0.05: Vector3(-0.035, -0.187, -0.01), 0.067: Vector3(-0.04, -0.21, -0.012), 0.10: Vector3(-0.04, -0.242, -0.015),
			0.22: Vector3(-0.02, -0.333, -0.035), 0.38: Vector3(0.0, -0.405, -0.055), 0.50: Vector3(0.0, -0.35, -0.045),
			0.75: Vector3(0.0, -0.10, -0.02),
		},
		"pelvis": {
			0.0: Vector3.ZERO, 0.06: Vector3(0, 6, 8), 0.12: Vector3(2, 13, 9), 0.25: Vector3(5, 21, 4),
			0.38: Vector3(6, 25, 0), 0.50: Vector3(5, 20, 0), 0.75: Vector3(3, 9, 0),
		},
		"chest": {
			0.0: Vector3.ZERO, 0.06: Vector3(3, 8, 10), 0.13: Vector3(8, 20, 13), 0.25: Vector3(12, 32, 5),
			0.38: Vector3(14, 37, 0), 0.50: Vector3(12, 30, 0), 0.75: Vector3(8, 17, 0),
		},
		"head": {0.0: Vector3.ZERO, 0.12: Vector3(0, 10, 0), 0.38: Vector3(0, 13, 0), 0.75: Vector3(0, 12, 0)},
		"left_arm": {
			0.0: RIDE_ARMS.left_arm, 0.10: Vector3(0.78, -0.50, 0.38), 0.22: Vector3(0.84, -0.18, 0.51),
			0.38: Vector3(0.82, -0.11, 0.56), 0.50: Vector3(0.83, -0.18, 0.52), 0.75: LANDING.left_arm,
		},
		"left_forearm": {
			0.0: RIDE_ARMS.left_forearm, 0.10: Vector3(0.45, -0.05, 0.89), 0.22: Vector3(0.15, 0.55, 0.82),
			0.38: Vector3(0.08, 0.72, 0.69), 0.50: Vector3(0.12, 0.55, 0.83), 0.75: LANDING.left_forearm,
		},
		"right_arm": {
			0.0: RIDE_ARMS.right_arm, 0.10: Vector3(-0.88, -0.47, -0.05), 0.22: Vector3(-0.95, 0.02, -0.18),
			0.38: Vector3(-0.92, 0.11, -0.27), 0.50: Vector3(-0.94, 0.05, -0.15), 0.75: LANDING.right_arm,
		},
		"right_forearm": {
			0.0: RIDE_ARMS.right_forearm, 0.10: Vector3(-0.56, -0.25, 0.79), 0.22: Vector3(-0.50, 0.83, 0.25),
			0.38: Vector3(-0.45, 0.89, -0.07), 0.50: Vector3(-0.50, 0.84, 0.21), 0.75: LANDING.right_forearm,
		},
		"left_ball": {0.0: Vector3.ZERO, 0.08: Vector3.ZERO, 0.30: LANDING.left_ball},
		"left_foot": {
			0.0: Vector3.ZERO, 0.12: Vector3(18, 4, 4), 0.22: Vector3(24, 5, 5), 0.38: Vector3(18, 2, 2),
			0.75: LANDING.left_foot,
		},
		"right_ball": {
			0.0: Vector3.ZERO, 0.067: Vector3(-0.155, 0.0, -0.03), 0.22: Vector3(-0.165, 0.0, -0.035),
			0.50: Vector3(-0.14, 0.0, -0.035), 0.75: LANDING.right_ball,
		},
		"right_foot": {
			0.0: Vector3.ZERO, 0.033: Vector3(0, 25, 25), 0.067: Vector3(0, 32, 32), 0.22: Vector3(-3, 9, 9),
			0.38: Vector3(0, 2, 2), 0.75: LANDING.right_foot,
		},
	},
	# The landing, from the touchdown to the riding stance. The hips come down with the speed of the
	# fall and are caught by the knees until "absorbed"; then the rider stands up, and the feet move
	# back to their places. Before the touchdown the first pose is held for a physics step, so that the
	# clip can start at any moment within the step in which the board lands.
	"Land": {
		"fps": 60.0,
		"hold": 1.0 / 60.0,
		"length": 0.65,
		"loop": false,
		"on_deck": true,
		"markers": {"touchdown": 0.0, "absorbed": 0.12},
		"hips": {
			0.0: Vector3(0.0, -0.10, -0.02), 0.017: Vector3(0.0, -0.205, -0.035), 0.033: Vector3(0.0, -0.285, -0.045),
			0.05: Vector3(-0.005, -0.335, -0.052), 0.067: Vector3(-0.008, -0.36, -0.056), 0.12: Vector3(-0.01, -0.38, -0.06),
			0.36: Vector3(0.0, -0.20, -0.03), 0.65: Vector3.ZERO,
		},
		"pelvis": {
			0.0: Vector3(3, 9, 0), 0.05: Vector3(4, 18, 0), 0.12: Vector3(5, 26, 0), 0.36: Vector3(3, 14, 0), 0.65: Vector3.ZERO,
		},
		"chest": {
			0.0: Vector3(8, 17, 0), 0.05: Vector3(10, 28, 0), 0.14: Vector3(13, 43, 0), 0.36: Vector3(7, 25, 0), 0.65: Vector3.ZERO,
		},
		"head": {0.0: Vector3(0, 12, 0), 0.14: Vector3(0, 10, 0), 0.65: Vector3.ZERO},
		"left_arm": {
			0.0: LANDING.left_arm, 0.20: Vector3(0.75, -0.58, 0.32), 0.40: Vector3(0.65, -0.68, 0.35), 0.65: RIDE_ARMS.left_arm,
		},
		"left_forearm": {
			0.0: LANDING.left_forearm, 0.20: Vector3(0.50, -0.25, 0.83), 0.40: Vector3(0.59, -0.55, 0.59), 0.65: RIDE_ARMS.left_forearm,
		},
		"right_arm": {
			0.0: LANDING.right_arm, 0.20: Vector3(-0.82, -0.56, 0.08), 0.40: Vector3(-0.77, -0.63, 0.08), 0.65: RIDE_ARMS.right_arm,
		},
		"right_forearm": {
			0.0: LANDING.right_forearm, 0.20: Vector3(-0.42, -0.25, 0.87), 0.40: Vector3(-0.34, -0.66, 0.67), 0.65: RIDE_ARMS.right_forearm,
		},
		"left_ball": {0.0: LANDING.left_ball, 0.15: LANDING.left_ball, 0.60: Vector3.ZERO},
		"left_foot": {0.0: LANDING.left_foot, 0.15: LANDING.left_foot, 0.60: Vector3.ZERO},
		"right_ball": {0.0: LANDING.right_ball, 0.15: LANDING.right_ball, 0.60: Vector3.ZERO},
		"right_foot": Vector3.ZERO,
	},
	# Riding down a hill at speed, as a loop: knees bent, the back rounded, the shoulders turned open to
	# the way ahead and the arms hanging. The rider sinks deeper once per loop and swings the back arm
	# forward for balance.
	"Cruise": {
		"length": 3.2,
		"loop": true,
		"on_deck": true,
		"times": [0.0, 0.8, 1.6, 2.4, 3.2],
		"hips": [CRUISING.hips, Vector3(0.005, -0.185, -0.075), Vector3(0.01, -0.235, -0.085), Vector3(0.005, -0.19, -0.075), CRUISING.hips],
		"pelvis": [CRUISING.pelvis, Vector3(27, 15, 0), Vector3(25, 18, 0), Vector3(26, 15, 0), CRUISING.pelvis],
		"chest": [CRUISING.chest, Vector3(50, 36, 2), Vector3(45, 40, 3), Vector3(47, 37, 2), CRUISING.chest],
		"head": [CRUISING.head, Vector3(10, 3, 0), Vector3(10, 2, 0), Vector3(10, 3, 0), CRUISING.head],
		"left_arm": [CRUISING.left_arm, Vector3(0.36, -0.86, 0.25), Vector3(0.45, -0.84, 0.15), Vector3(0.38, -0.86, 0.25), CRUISING.left_arm],
		"left_forearm": [CRUISING.left_forearm, Vector3(0.22, -0.72, 0.62), Vector3(0.32, -0.72, 0.55), Vector3(0.22, -0.72, 0.62), CRUISING.left_forearm],
		"right_arm": [CRUISING.right_arm, Vector3(-0.38, -0.70, 0.60), Vector3(-0.50, -0.55, 0.67), Vector3(-0.38, -0.70, 0.60), CRUISING.right_arm],
		"right_forearm": [CRUISING.right_forearm, Vector3(-0.18, -0.62, 0.76), Vector3(-0.34, -0.42, 0.84), Vector3(-0.20, -0.60, 0.77), CRUISING.right_forearm],
		"left_ball": CRUISING.left_ball,
		"left_foot": CRUISING.left_foot,
		"right_ball": CRUISING.right_ball,
		"right_foot": CRUISING.right_foot,
	},
	# Into a powerslide with the chest downhill. The rider drops, winds up and kicks the board across the
	# hill; the shoulders stay behind it, facing the way ahead, and both arms go up. BoardController
	# turns the board and shifts the hips uphill, and "SlideFrontsideHold" follows.
	"SlideFrontside": {
		"length": 0.42,
		"loop": false,
		"on_deck": true,
		"times": [0.0, 0.12, 0.27, 0.42],
		"hips": [CRUISING.hips, Vector3(0.0, -0.31, -0.07), Vector3(0.0, -0.24, -0.05), FRONTSIDE.hips],
		"pelvis": [CRUISING.pelvis, Vector3(24, 18, 0), Vector3(14, 14, 0), FRONTSIDE.pelvis],
		"chest": [CRUISING.chest, Vector3(42, 36, 0), Vector3(22, 30, 0), FRONTSIDE.chest],
		"head": [CRUISING.head, Vector3(-12, 2, 0), Vector3(-44, 2, 0), FRONTSIDE.head],
		"left_arm": [CRUISING.left_arm, Vector3(0.62, -0.62, -0.30), Vector3(0.86, -0.20, -0.30), FRONTSIDE.left_arm],
		"left_forearm": [CRUISING.left_forearm, Vector3(0.62, -0.55, 0.20), Vector3(0.85, 0.05, -0.15), FRONTSIDE.left_forearm],
		"right_arm": [CRUISING.right_arm, Vector3(-0.70, 0.05, 0.65), Vector3(-0.80, 0.42, 0.35), FRONTSIDE.right_arm],
		"right_forearm": [CRUISING.right_forearm, Vector3(-0.62, 0.30, 0.66), Vector3(-0.76, 0.60, 0.25), FRONTSIDE.right_forearm],
		"left_ball": FRONTSIDE.left_ball,
		"left_foot": [CRUISING.left_foot, Vector3(14, 0, 0), Vector3(8, 0, 0), FRONTSIDE.left_foot],
		"right_ball": FRONTSIDE.right_ball,
		"right_foot": FRONTSIDE.right_foot,
	},
	# The slide itself, as a loop: the arms wave for balance and the knees take up the chatter.
	"SlideFrontsideHold": {
		"length": 1.2,
		"loop": true,
		"on_deck": true,
		"times": [0.0, 0.4, 0.8, 1.2],
		"hips": [FRONTSIDE.hips, Vector3(0.11, -0.21, -0.035), Vector3(0.04, -0.17, -0.03), FRONTSIDE.hips],
		"pelvis": [FRONTSIDE.pelvis, Vector3(8, 14, 2), Vector3(4, 12, -1), FRONTSIDE.pelvis],
		"chest": [FRONTSIDE.chest, Vector3(14, 32, 4), Vector3(6, 34, -2), FRONTSIDE.chest],
		"head": FRONTSIDE.head,
		"left_arm": [FRONTSIDE.left_arm, Vector3(0.95, 0.02, -0.30), Vector3(0.96, 0.10, -0.24), FRONTSIDE.left_arm],
		"left_forearm": [FRONTSIDE.left_forearm, Vector3(0.42, 0.72, 0.30), Vector3(0.66, 0.74, -0.10), FRONTSIDE.left_forearm],
		"right_arm": [FRONTSIDE.right_arm, Vector3(-0.96, 0.20, 0.12), Vector3(-0.96, 0.08, 0.06), FRONTSIDE.right_arm],
		"right_forearm": [FRONTSIDE.right_forearm, Vector3(-0.90, 0.42, 0.10), Vector3(-0.68, 0.72, 0.0), FRONTSIDE.right_forearm],
		"left_ball": FRONTSIDE.left_ball,
		"left_foot": FRONTSIDE.left_foot,
		"right_ball": FRONTSIDE.right_ball,
		"right_foot": FRONTSIDE.right_foot,
	},
	# The same with the back downhill. The rider looks over the front shoulder, leans uphill over the
	# toes and stretches the front arm down the hill.
	"SlideBackside": {
		"length": 0.42,
		"loop": false,
		"on_deck": true,
		"times": [0.0, 0.12, 0.27, 0.42],
		"hips": [CRUISING.hips, Vector3(0.0, -0.31, -0.06), Vector3(0.0, -0.27, 0.0), BACKSIDE.hips],
		"pelvis": [CRUISING.pelvis, Vector3(24, 18, 0), Vector3(30, 11, 0), BACKSIDE.pelvis],
		"chest": [CRUISING.chest, Vector3(50, 34, 0), Vector3(60, 22, 0), BACKSIDE.chest],
		"head": [CRUISING.head, Vector3(26, 2, 0), Vector3(54, 2, 0), BACKSIDE.head],
		"left_arm": [CRUISING.left_arm, Vector3(0.70, -0.35, 0.50), Vector3(0.88, 0.15, 0.25), BACKSIDE.left_arm],
		"left_forearm": [CRUISING.left_forearm, Vector3(0.68, 0.0, 0.62), Vector3(0.86, 0.32, 0.22), BACKSIDE.left_forearm],
		"right_arm": [CRUISING.right_arm, Vector3(-0.62, -0.62, -0.30), Vector3(-0.88, -0.10, -0.25), BACKSIDE.right_arm],
		"right_forearm": [CRUISING.right_forearm, Vector3(-0.60, -0.45, 0.30), Vector3(-0.72, 0.45, 0.10), BACKSIDE.right_forearm],
		"left_ball": BACKSIDE.left_ball,
		"left_foot": [CRUISING.left_foot, Vector3(20, 0, 0), Vector3(23, 0, 0), BACKSIDE.left_foot],
		"right_ball": BACKSIDE.right_ball,
		"right_foot": BACKSIDE.right_foot,
	},
	"SlideBacksideHold": {
		"length": 1.2,
		"loop": true,
		"on_deck": true,
		"times": [0.0, 0.4, 0.8, 1.2],
		"hips": [BACKSIDE.hips, Vector3(0.01, -0.26, 0.055), Vector3(-0.01, -0.22, 0.06), BACKSIDE.hips],
		"pelvis": [BACKSIDE.pelvis, Vector3(33, 9, 2), Vector3(31, 7, -1), BACKSIDE.pelvis],
		"chest": [BACKSIDE.chest, Vector3(69, 20, 4), Vector3(63, 16, -2), BACKSIDE.chest],
		"head": BACKSIDE.head,
		"left_arm": [BACKSIDE.left_arm, Vector3(0.95, 0.12, 0.18), Vector3(0.93, 0.34, 0.10), BACKSIDE.left_arm],
		"left_forearm": [BACKSIDE.left_forearm, Vector3(0.82, 0.46, 0.22), Vector3(0.88, 0.46, 0.08), BACKSIDE.left_forearm],
		"right_arm": [BACKSIDE.right_arm, Vector3(-0.95, 0.06, -0.28), Vector3(-0.96, -0.12, -0.24), BACKSIDE.right_arm],
		"right_forearm": [BACKSIDE.right_forearm, Vector3(-0.55, 0.78, 0.12), Vector3(-0.90, 0.25, 0.05), BACKSIDE.right_forearm],
		"left_ball": BACKSIDE.left_ball,
		"left_foot": BACKSIDE.left_foot,
		"right_ball": BACKSIDE.right_ball,
		"right_foot": BACKSIDE.right_foot,
	},
	# Out of a powerslide of either kind, blended in while the board turns back: the rider drops into a
	# deep crouch as the wheels grip, lets the arms sink and rises into "Cruise".
	"SlideRecover": {
		"length": 1.1,
		"loop": false,
		"on_deck": true,
		"times": [0.0, 0.22, 0.45, 0.75, 1.1],
		"hips": [Vector3(0.0, -0.29, -0.08), Vector3(0.0, -0.42, -0.13), Vector3(0.0, -0.44, -0.14), Vector3(0.0, -0.31, -0.10), CRUISING.hips],
		"pelvis": [Vector3(22, 16, 0), Vector3(26, 28, 0), Vector3(27, 31, 0), Vector3(27, 22, 0), CRUISING.pelvis],
		"chest": [Vector3(38, 32, 0), Vector3(46, 48, 0), Vector3(46, 55, 0), Vector3(48, 45, 0), CRUISING.chest],
		"head": [Vector3(-6, 2, 0), Vector3(6, -2, 0), Vector3(8, -4, 0), Vector3(8, 0, 0), CRUISING.head],
		"left_arm": [Vector3(0.70, -0.55, -0.25), Vector3(0.50, -0.82, -0.05), Vector3(0.40, -0.88, 0.15), Vector3(0.36, -0.88, 0.22), CRUISING.left_arm],
		"left_forearm": [Vector3(0.70, -0.60, 0.05), Vector3(0.40, -0.80, 0.35), Vector3(0.22, -0.76, 0.58), Vector3(0.20, -0.74, 0.62), CRUISING.left_forearm],
		"right_arm": [Vector3(-0.78, 0.48, 0.38), Vector3(-0.66, -0.15, 0.72), Vector3(-0.45, -0.60, 0.66), Vector3(-0.36, -0.72, 0.60), CRUISING.right_arm],
		"right_forearm": [Vector3(-0.72, 0.58, 0.45), Vector3(-0.45, -0.35, 0.80), Vector3(-0.22, -0.66, 0.70), Vector3(-0.14, -0.68, 0.70), CRUISING.right_forearm],
		"left_ball": CRUISING.left_ball,
		"left_foot": CRUISING.left_foot,
		"right_ball": CRUISING.right_ball,
		"right_foot": CRUISING.right_foot,
	},
	# Seated on a staircase, as a loop: the hands on the thighs and both feet on a tread 0.38 m below the
	# seat, whose front edge is at z = 0.07 m. The rider breathes, looks to the left and once per loop to
	# the right.
	"Sit": {
		"length": 12.0,
		"fps": 10.0,
		"loop": true,
		"times": [0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0],
		"hips": Vector3(0.0, -0.42, 0.0),
		"pelvis": Vector3(4, 2, 0),
		"chest": [BREATHED_OUT.chest, BREATHED_IN.chest, BREATHED_OUT.chest, BREATHED_IN.chest, BREATHED_OUT.chest, BREATHED_IN.chest, BREATHED_OUT.chest],
		"head": {0.0: Vector3(-22, -8, 2), 4.5: Vector3(-22, -8, 2), 6.0: Vector3(-80, -6, 0), 8.0: Vector3(-80, -6, 0), 10.0: Vector3(-22, -8, 2), 12.0: Vector3(-22, -8, 2)},
		"left_arm": [BREATHED_OUT.left_arm, BREATHED_IN.left_arm, BREATHED_OUT.left_arm, BREATHED_IN.left_arm, BREATHED_OUT.left_arm, BREATHED_IN.left_arm, BREATHED_OUT.left_arm],
		"left_forearm": [BREATHED_OUT.left_forearm, BREATHED_IN.left_forearm, BREATHED_OUT.left_forearm, BREATHED_IN.left_forearm, BREATHED_OUT.left_forearm, BREATHED_IN.left_forearm, BREATHED_OUT.left_forearm],
		"right_arm": [BREATHED_OUT.right_arm, BREATHED_IN.right_arm, BREATHED_OUT.right_arm, BREATHED_IN.right_arm, BREATHED_OUT.right_arm, BREATHED_IN.right_arm, BREATHED_OUT.right_arm],
		"right_forearm": [BREATHED_OUT.right_forearm, BREATHED_IN.right_forearm, BREATHED_OUT.right_forearm, BREATHED_IN.right_forearm, BREATHED_OUT.right_forearm, BREATHED_IN.right_forearm, BREATHED_OUT.right_forearm],
		"left_ball": Vector3(0.06, 0.0, 0.61),
		"left_foot": Vector3(14, 0, 0),
		"right_ball": Vector3(-0.03, 0.0, 0.57),
		"right_foot": Vector3(-16, 0, 0),
	},
}

const SPINE := ["Hips", "Spine02", "Spine01", "Spine"]
const SIDES := ["Left", "Right"]
const SOLE_THICKNESS := 0.03 # m, vertices of a foot this close to its lowest one can touch the ground

var _skeleton: Skeleton3D
var _to_model: Transform3D # skeleton to model space, without scale
var _order: Array[int] = [] # bones, parents first
var _ride: Array[Transform3D] = [] # model space
var _tracks := {} # bone -> rotation track path of the Ride clip
var _hips_path: NodePath
var _soles := {} # side -> vertices of the sole, each a list of [bone, place in the bone's space, weight]
var _deck_height := 0.0 # m, model space


## Reads the pose at the start of the baked "Ride" clip and the soles of the rider's mesh.
func _init(skeleton: Skeleton3D, to_model: Transform3D, order: Array[int], ride: Animation, mesh: MeshInstance3D) -> void:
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
	for side: String in SIDES:
		_soles[side] = _read_sole(mesh, side)


## Puts both soles down on the deck in the riding pose, at the height of the lower one, and writes the
## moved leg into the "Ride" clip.
func stand(ride: Animation) -> void:
	_deck_height = minf(_sole_height(_ride, "Left"), _sole_height(_ride, "Right"))
	for side: String in SIDES:
		var pose := _ride.duplicate()
		_pose_leg(pose, side, Vector3.ZERO, Vector3.ZERO, 0.0, true)
		_ride = pose
	for bone in _tracks:
		var local: Basis = _parent_pose(_ride, bone).basis.inverse() * _ride[bone].basis
		ride.track_set_key_value(ride.find_track(_tracks[bone], Animation.TYPE_ROTATION_3D), 0, local.get_rotation_quaternion())


## Bakes a clip of CLIPS, with the given number of keys per second unless the clip has its own.
func bake(clip_name: String, fps: float) -> Animation:
	var clip: Dictionary = CLIPS[clip_name]
	var hold: float = clip.get("hold", 0.0)
	var anim := Animation.new()
	anim.length = hold + clip.length
	anim.loop_mode = Animation.LOOP_LINEAR if clip.loop else Animation.LOOP_NONE
	for marker: String in clip.get("markers", {}):
		anim.add_marker(marker, hold + clip.markers[marker])
	var rotation_tracks := {}
	for bone in _tracks:
		rotation_tracks[bone] = anim.add_track(Animation.TYPE_ROTATION_3D)
		anim.track_set_path(rotation_tracks[bone], _tracks[bone])
	var hips := _skeleton.find_bone(SPINE[0])
	var hips_track := anim.add_track(Animation.TYPE_POSITION_3D)
	anim.track_set_path(hips_track, _hips_path)

	var count := roundi(anim.length * clip.get("fps", fps))
	for i in count + 1:
		var time := anim.length * i / count
		var values := {}
		for key in clip:
			if key not in ["fps", "hold", "length", "loop", "markers", "on_deck", "times"]:
				values[key] = _sample(clip, key, maxf(time - hold, 0.0))
		var pose := _pose(values, clip.get("on_deck", false))
		for bone in rotation_tracks:
			var local := _parent_pose(pose, bone).basis.inverse() * pose[bone].basis
			anim.rotation_track_insert_key(rotation_tracks[bone], time, local.get_rotation_quaternion())
		anim.position_track_insert_key(hips_track, time, _to_model.affine_inverse() * pose[hips].origin)
	return anim


## Bone poses in model space for one value of every key row.
func _pose(v: Dictionary, on_deck: bool) -> Array[Transform3D]:
	var turns := {}
	for i in SPINE.size():
		turns[_skeleton.find_bone(SPINE[i])] = _turn(v.pelvis.lerp(v.chest, float(i) / (SPINE.size() - 1)))
	var chest: Basis = turns[_skeleton.find_bone(SPINE[-1])]
	# The rider looks toward the nose while riding; the head nods about its own axis.
	var look := _ride[_skeleton.find_bone("headfront")].origin - _ride[_skeleton.find_bone("Head")].origin
	var head := Basis(Vector3.UP, deg_to_rad(v.head.x)) * Basis(_left_of(look), deg_to_rad(v.head.y))
	turns[_skeleton.find_bone("Head")] = head
	turns[_skeleton.find_bone("neck")] = Basis(chest.get_rotation_quaternion().slerp(head.get_rotation_quaternion(), 0.5))
	for side: String in SIDES:
		var arm := side.to_lower()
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
	_pose_leg(pose, "Left", v.left_ball, v.left_foot, v.pelvis.x, on_deck)
	_pose_leg(pose, "Right", v.right_ball, v.right_foot, v.pelvis.x, on_deck)
	return pose


## Poses a leg by its foot; on the deck the foot is moved up or down until the sole touches it.
func _pose_leg(pose: Array[Transform3D], side: String, ball_shift: Vector3, foot_turn: Vector3, pelvis_yaw: float, on_deck: bool) -> void:
	_reach_foot(pose, side, ball_shift, foot_turn, pelvis_yaw)
	if on_deck:
		var gap := _sole_height(pose, side) - _deck_height
		_reach_foot(pose, side, ball_shift + Vector3.DOWN * gap, foot_turn, pelvis_yaw)


## Puts the foot down by its ball and bends the knee to reach the ankle from the hip.
func _reach_foot(pose: Array[Transform3D], side: String, ball_shift: Vector3, foot_turn: Vector3, pelvis_yaw: float) -> void:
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


## The vertices of a foot's sole: those that its bones carry and that are lowest in the riding pose.
func _read_sole(instance: MeshInstance3D, side: String) -> Array:
	var foot_bones := [_skeleton.find_bone(side + "Foot"), _skeleton.find_bone(side + "ToeBase")]
	var skin := instance.skin
	var bones: Array[int] = []
	for bind in skin.get_bind_count():
		var bone_name := skin.get_bind_name(bind)
		bones.append(_skeleton.find_bone(bone_name) if bone_name else skin.get_bind_bone(bind))
	var foot := []
	var lowest := INF
	for surface in instance.mesh.get_surface_count():
		var arrays := instance.mesh.surface_get_arrays(surface)
		var vertices: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
		var binds: PackedInt32Array = arrays[Mesh.ARRAY_BONES]
		var weights: PackedFloat32Array = arrays[Mesh.ARRAY_WEIGHTS]
		var per_vertex := binds.size() / vertices.size()
		for i in vertices.size():
			var vertex := []
			var strongest := i * per_vertex
			for j in range(i * per_vertex, (i + 1) * per_vertex):
				if weights[j] > weights[strongest]:
					strongest = j
				if weights[j] > 0.0:
					vertex.append([bones[binds[j]], skin.get_bind_pose(binds[j]) * vertices[i], weights[j]])
			if bones[binds[strongest]] in foot_bones:
				foot.append(vertex)
				lowest = minf(lowest, _skinned(_ride, vertex).y)
	return foot.filter(func(vertex: Array) -> bool: return _skinned(_ride, vertex).y < lowest + SOLE_THICKNESS)


## Height of the lowest point of a foot's sole, model space.
func _sole_height(pose: Array[Transform3D], side: String) -> float:
	var lowest := INF
	for vertex: Array in _soles[side]:
		lowest = minf(lowest, _skinned(pose, vertex).y)
	return lowest


func _skinned(pose: Array[Transform3D], vertex: Array) -> Vector3:
	var place := Vector3.ZERO
	for influence: Array in vertex:
		place += influence[2] * (pose[influence[0]] * influence[1])
	return place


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


## Value of a key row at a time of the clip, s.
func _sample(clip: Dictionary, key: String, time: float) -> Vector3:
	if clip[key] is Vector3:
		return clip[key]
	var times := _times(clip, key)
	var values: Array = clip[key].values() if clip[key] is Dictionary else clip[key]
	if time >= times[-1]:
		return values[-1]
	var i := 0
	while i < times.size() - 2 and time > times[i + 1]:
		i += 1
	var span: float = times[i + 1] - times[i]
	var t: float = (time - times[i]) / span
	var from := _tangent(times, values, i, clip.loop) * span
	var to := _tangent(times, values, i + 1, clip.loop) * span
	var a: Vector3 = values[i]
	var b: Vector3 = values[i + 1]
	return a + t * (from + t * (3.0 * (b - a) - 2.0 * from - to + t * (from + to - 2.0 * (b - a))))


## Times of the keys of a row, s.
func _times(clip: Dictionary, key: String) -> Array:
	return clip[key].keys() if clip[key] is Dictionary else clip.times


## Slope of a key row at a key: zero at a turning point and at the ends of a clip that does not loop,
## elsewhere the harmonic mean of the slopes on both sides, which keeps the curve between the keys.
func _tangent(times: Array, values: Array, i: int, loop: bool) -> Vector3:
	var last := times.size() - 1
	if (i == 0 or i == last) and not loop:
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

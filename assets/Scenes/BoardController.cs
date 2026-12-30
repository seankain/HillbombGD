using System;
using System.Collections.Generic;
using System.Linq;
using Godot;
using HillBomb3d.Board;
using HillBomb3d.Board.Physics;
using HillBomb3d.Pedestrians;
using HillBomb3d.Rider;

/// <summary>
/// Skateboard controller for downhill gameplay.
/// The planar motion (speed, direction of travel, board heading, deck tilt, wheel grip, skids,
/// powerslides, pushes, the tuck and speed wobble) comes from <see cref="SkateboardMotion"/>, driven by the
/// equipment in <see cref="Setup"/>: truck tightness limits the deck tilt and with it the steer
/// angle, bushing hardness sets how fast the deck tilts into a turn and returns, wheel hardness
/// sets the grip. This node turns that motion into a <see cref="CharacterBody3D"/> velocity on the
/// ground under it, and handles jumps, air, grinds, crashes and the board and rider visuals.
/// </summary>
public partial class BoardController : CharacterBody3D, IRespawnablePlayer, IChaseCameraTarget
{
	/// <summary>Truck tightness, bushing and wheel hardness and truck geometry; null uses the street setup.</summary>
	[ExportGroup("Setup")]
	[Export] public SkateboardSetupResource Setup;

	[ExportGroup("Rider")]
	[Export] public float Mass = 75f;                // kg, rider + board
	/// <summary>
	/// Largest body lean the rider uses to balance a turn, degrees. Full steer input asks for the
	/// side acceleration g·tan(lean); the trucks or the wheel grip limit it below that.
	/// </summary>
	[Export(PropertyHint.Range, "5,60,0.5,suffix:°")] public float RiderMaxLeanDeg = 35f;
	[Export] public float MinSteerSpeed = 1f;        // m/s, the board turns as if rolling at least this fast (pivots at a standstill)
	[Export] public float RiderLeanRate = 10f;       // 1/s, how fast the rider's balance lean follows the turn
	/// <summary>
	/// Hip shift toward the inside of a turn per g of side acceleration, metres. The torso stays
	/// upright and the legs bend to keep the feet on the deck; 0 keeps the hips over the board.
	/// </summary>
	[Export(PropertyHint.Range, "0,1,0.01,suffix:m")] public float HipShiftPerG = 0.3f;
	[Export(PropertyHint.Range, "0,0.4,0.01,suffix:m")] public float MaxHipShift = 0.18f;
	[Export] public float CruiseSpeed = 5f;          // m/s, from this speed on the rider rides crouched instead of upright (visual only)

	[ExportGroup("Speed Wobble")]
	[Export] public float WobbleSpeedThreshold = 18f;  // m/s, onset on a medium board; tighter trucks and harder bushings raise it
	[Export] public float WobbleRampSpeed = 10f;       // m/s above the onset to full strength
	[Export] public float WobbleMaxLateralAccel = 3.5f;// m/s², side acceleration amplitude at full strength
	[Export] public float WobbleFrequency = 8f;        // Hz
	[Export] public float WobbleVisualTiltDeg = 4f;    // degrees of deck shimmy at full strength (visual only)

	[ExportGroup("Powerslide")]
	[Export] public float SlideYawAngleDeg = 75f;    // board angle to the direction of travel
	[Export] public float SlideYawSnapSpeed = 10f;   // 1/s, how fast the board swings into the slide
	[Export] public float SlideRecoveryRate = 6f;    // 1/s, how fast the rider straightens a skidding board

	/// <summary>
	/// Speed below which the forward input pushes on the flat, m/s. From this speed on, and downhill at
	/// any speed, it tucks.
	/// </summary>
	[ExportGroup("Push and Tuck")]
	[Export] public float PushMaxSpeed = 6f;
	[Export] public float PushSpeedGain = 1.5f;      // m/s, added by one push
	[Export(PropertyHint.Range, "0.3,3,0.05,suffix:s")] public float PushDuration = 1f; // s, one push; the animation keeps pace
	[Export] public float TuckMinSlopeDeg = 5f;      // degrees, slope along the direction of travel that counts as downhill
	[Export] public float TuckAcceleration = 1.5f;   // m/s², speed boost while tucked
	[Export] public float TuckDragFactor = 0.7f;     // air drag while tucked, share of the upright drag
	[Export] public float TuckSteerFactor = 0.5f;    // steering while tucked, share of the upright steering

	[ExportGroup("Aerodynamics and Friction")]
	[Export] public float AirDensity = 1.225f;       // kg/m³
	[Export] public float DragCoefficient = 1.0f;    // dimensionless
	[Export] public float FrontalArea = 0.5f;        // m²
	[Export] public float RollingResistance = 0.01f; // dimensionless

	[ExportGroup("Airborne Control")]
	[Export] public float AirSteerRate = 1.5f;      // rad/s, yaw adjustment from Left/Right in air
	[Export] public float AirSpinRate = 6f;          // rad/s, spin speed when powerslide + direction in air

	[ExportGroup("Jump")]
	[Export] public float JumpSpeed = 5f;           // m/s vertical impulse
	[Export] public float FallGravityMultiplier = 2.5f; // extra gravity when falling
	/// <summary>
	/// Extra gravity in the air over ground that falls away under the flight, such as the street beyond
	/// a crest: m/s² for every m/s at which it does. With gravity alone the board flies farther the
	/// faster it goes downhill; this pull brings it back to the street within the same time at any speed.
	/// </summary>
	[Export(PropertyHint.Range, "0,10,0.1,suffix:1/s")] public float DownhillPull = 2.5f;
	[Export(PropertyHint.Range, "0,60,1,suffix:°")] public float OlliePitchDeg = 42f; // steepest pitch of the board after the pop (visual only)

	[ExportGroup("Crash Bail")]
	[Export] public float CrashImpactThreshold = 450f; // closing speed × mass (kg·m/s) to count as a crash
	[Export] public float CrashBailDuration = 1.5f;    // s, time with no control before respawn
	[Export] public float CrashWallNormalMaxY = 0.7f;  // ignore impacts whose normal is more vertical than this (floors/landings)
	[Export] public float CrashGroundFriction = 2.5f;  // how quickly the bailing board bleeds off momentum on the ground

	/// <summary>
	/// When true a bail lasts until <see cref="Respawn"/> is called, as the crash replay does when the
	/// player resets; when false the rider respawns after <see cref="CrashBailDuration"/>.
	/// </summary>
	public bool HoldBailUntilRespawn { get; set; }

	[ExportGroup("Grind")]
	[Export] public float GrindMinEntrySpeed = 4f;       // m/s, minimum speed to latch onto a rail
	[Export] public float GrindMaxAlignmentAngleDeg = 45f;// max angle between travel and rail to enter
	[Export] public float GrindHeightOffset = 0.12f;     // m, how far the board sits above the rail line
	[Export] public float GrindFriction = 0.5f;          // m/s², speed bleed while grinding (flat rail)
	[Export] public float GrindMinSpeed = 3f;            // m/s, grind never slows below this
	[Export] public float GrindBalanceInstabilityDeg = 200f; // deg/s² per rad of tilt; how fast you tip over
	[Export] public float GrindBalanceControl = 6f;      // rad/s² of corrective accel from lean input
	[Export] public float GrindBalanceDamping = 2f;      // 1/s, balance velocity damping
	[Export] public float GrindBalanceNoiseDeg = 35f;    // deg/s², random destabilizing nudge
	[Export] public float GrindBalanceLimitDeg = 22f;    // deg, tilt beyond this bails the grind
	[Export] public float GrindReentryCooldown = 0.4f;   // s, lockout after leaving a rail

	[ExportGroup("Raycasts")]
	[Export] public RayCast3D FrontTruckRay;
	[Export] public RayCast3D RearTruckRay;
	/// <summary>
	/// The rider's shape, cast along each step for the movable obstacles it runs into. Its collision
	/// mask holds their layer, which the board's own mask leaves out: see <see cref="PushObstacles"/>.
	/// </summary>
	[Export] public ShapeCast3D ObstacleCast;
	/// <summary>
	/// Looks for ground out of reach of the truck rays: straight down, see <see cref="GroundNormalBelow"/>,
	/// and along the flight path of an ollie, see <see cref="PredictLanding"/>.
	/// </summary>
	[Export] public RayCast3D LandingRay;

	// Physics state ───────────────────────────────────────────────────────────
	private readonly SkateboardMotion _motion = new SkateboardMotion();
	private readonly OllieMotion _ollie = new OllieMotion(); // the board's pitch and the rider's clip in a jump
	private SkateboardSetup _setup = SkateboardSetup.Street;
	private BoardStepReport _lastStep; // last grounded step; zero in the air, on a rail and while crashed
	private float _airVelY;     // m/s vertical when airborne
	private float _takeoffSink; // m/s downward with which the board left the ground or a rail
	private float _airPull;     // m/s² toward ground that falls away faster than that, on top of gravity
	private bool _isCrashed;     // true during a crash bail (no control until respawn)
	private float _crashTimer;   // s remaining in the current bail
	private bool _isGrinding;    // true while locked onto a grind rail
	private Path3D _grindPath;   // the rail's path being ridden
	private float _grindOffset;  // baked distance along the rail curve
	private int _grindDir;       // +1/-1, travel direction along the curve's natural offset
	private float _grindBalance; // rad, board tilt while grinding (0 = balanced)
	private float _grindBalanceVel; // rad/s, rate of tilt change
	private float _grindCooldown;// s, re-entry lockout after leaving a rail

	// Visual state ────────────────────────────────────────────────────────────
	private float _riderLean;    // rad, rider's balance lean, positive right
	private float _hipShift;     // m, rider's hip shift, positive right
	private RiderStance _shownStance; // stance the rider's animation shows; an ollie shows Riding
	private float _shownSlide;        // slide direction the rider's animation shows, positive right; 0 outside of a powerslide
	private bool _cruising;           // true while the riding stance is the crouched one, at speed
	private float _riderBlend;        // s left of the cross-fade into the rider's clip
	private OllieClip _ollieClip;     // phases of the Ollie clip
	private float _landTouchdown;     // s into the Land clip, when the board touches down
	private float _landAbsorbed;      // s into it, when the rider has taken the landing
	private RiderLegIK _legIK;
	private RiderMirror _mirror; // turns the rider toward the tail when the board rolls backward
	private RiderRagdoll _ragdoll;
	private CollisionShape3D _riderShape;                           // the rider's capsule, used while riding
	private CollisionShape3D[] _boardShapes = Array.Empty<CollisionShape3D>(); // deck and trucks, used while bailing
	private readonly List<NpcCar> _carsOver = new();                // cars that have run into the bailing board and now drive over it
	private Node3D _deckNode;
	private Transform3D _deckRest = Transform3D.Identity;
	private Node3D[] _deckParts = Array.Empty<Node3D>();
	private Transform3D[] _deckPartsRest = Array.Empty<Transform3D>();
	private Node3D[] _frontTruck = Array.Empty<Node3D>();
	private Transform3D[] _frontTruckRest = Array.Empty<Transform3D>();
	private Vector3 _frontTruckPivot;
	private Node3D[] _rearTruck = Array.Empty<Node3D>();
	private Transform3D[] _rearTruckRest = Array.Empty<Transform3D>();
	private Vector3 _rearTruckPivot;

	// Debug-readable state ────────────────────────────────────────────────────
	public bool Grounded { get; private set; }
	/// <summary>True while the rider holds a powerslide.</summary>
	public bool IsSliding => _motion.Powersliding;
	/// <summary>True while the wheels slide sideways: past the grip limit or in a powerslide.</summary>
	public bool IsSkidding => _motion.Skidding;
	/// <summary>What the rider does with the forward input: rides, pushes or tucks.</summary>
	public RiderStance Stance => _motion.Stance;
	/// <summary>True while the rider pushes or tucks to go faster.</summary>
	public bool IsBoosting => Stance != RiderStance.Riding;
	/// <summary>Progress of the current push, 0 to 1; 0 when the rider is not pushing.</summary>
	public float PushProgress => _motion.PushProgress;
	/// <summary>True while the rider faces the tail because the board rolls backward.</summary>
	public bool Fakie => _motion.Fakie;
	public bool IsCrashed => _isCrashed;

	/// <summary>Mass that hits a pedestrian, kg: rider and board, or the loose board alone after a crash.</summary>
	public float StrikeMass => _isCrashed && _ragdoll != null ? Mathf.Max(Mass - _ragdoll.TotalMass, 1f) : Mass;

	public bool IsGrinding => _isGrinding;
	/// <summary>Rider's balance lean, radians, positive right: the lean that balances the turn, or the deck tilt when larger.</summary>
	public float LeanAngle => _riderLean;
	/// <summary>Rider's hip shift toward the inside of the turn, metres, positive right; the torso stays upright.</summary>
	public float HipShift => _hipShift;
	/// <summary>Deck tilt relative to the trucks, radians, positive right.</summary>
	public float DeckTilt => _motion.DeckTilt;
	/// <summary>Deck tilt shown on the model, radians, positive right: the steering tilt plus the wobble shimmy.</summary>
	public float ShownDeckTilt { get; private set; }
	/// <summary>Pitch of the board shown on the model, radians, positive with the nose up; an ollie pitches it.</summary>
	public float ShownDeckPitch { get; private set; }
	/// <summary>Speed along the direction of travel, m/s.</summary>
	public float Speed => _motion.Speed;
	/// <summary>Direction of travel, radians; forward is (sin yaw, 0, cos yaw).</summary>
	public float TravelYaw => _motion.TravelYaw;
	/// <summary>Direction the nose points, radians.</summary>
	public float BoardYaw => _motion.BoardYaw;
	/// <summary>Board heading minus direction of travel, radians.</summary>
	public float SlipAngle => _motion.SlipAngle;
	/// <summary>Side acceleration from the wheels across the direction of travel, without the speed wobble, m/s², positive right.</summary>
	public float LateralAcceleration => (_lastStep.TireLateralAccel - _lastStep.WobbleLateralAccel) * Mathf.Cos(_motion.SlipAngle);
	/// <summary>Speed wobble strength, 0..1.</summary>
	public float WobbleIntensity => _lastStep.WobbleIntensity;
	/// <summary>Steering, grip and wobble values of the last grounded physics step.</summary>
	public BoardStepReport LastStep => _lastStep;
	/// <summary>The setup in use: <see cref="Setup"/>, or the street setup when none is assigned.</summary>
	public SkateboardSetup ActiveSetup => _setup;
	public Vector3 CurrentSurfaceNormal { get; private set; }
	public float SlopeAngle { get; private set; }

	public event PlayerRespawnedEventHandler PlayerRespawned;

	/// <summary>Raised when a crash bail starts, after the rider has left the board.</summary>
	public event EventHandler<BoardCrashedEventArgs> Crashed;

	public float gravity = ProjectSettings.GetSetting("physics/3d/default_gravity").AsSingle();

	private const string RiderRideAnimation = "Ride";
	private const string RiderOllieAnimation = "Ollie";
	private const string RiderLandAnimation = "Land";
	private const string RiderPushAnimation = "Push";
	private const string RiderTuckAnimation = "Tuck";
	private const string RiderCruiseAnimation = "Cruise";
	private const string RiderFrontsideAnimation = "SlideFrontside";
	private const string RiderFrontsideHoldAnimation = "SlideFrontsideHold";
	private const string RiderBacksideAnimation = "SlideBackside";
	private const string RiderBacksideHoldAnimation = "SlideBacksideHold";
	private const string RiderSlideRecoverAnimation = "SlideRecover";
	private const float RiderBlendTime = 0.2f; // s, cross-fade between the rider's clips
	private const float OllieBlendTime = 0.1f; // s, cross-fade from a push into an ollie and from an ollie into its landing
	private const float SlideRecoverBlendTime = 0.35f; // s, cross-fade out of a powerslide; the rider may turn around in it
	private const float SlideCommitTime = 0.2f; // s into a powerslide's clip, before which the rider goes back to the crouch without a recovery
	private const float CruiseBlendTime = 0.4f; // s, the rider sinking into the crouch or standing up from it
	private const float CruiseSpeedMargin = 1f; // m/s below CruiseSpeed at which the rider stands up again
	private const float TuckFromCruise = 0.18f; // s into the "Tuck" clip, where the hips are as low as in "Cruise"
	private const float SlideShowSpeed = 1.5f;  // m/s, a slower board turns across the hill without a powerslide being shown
	private const float SlideStopSpeed = 0.5f;  // m/s, at which a powerslide that was shown has stopped the board
	private const float RiderTurnTime = 0.3f;  // s, the rider turning toward the other end of the board
	private const float OrientationRate = 12f; // 1/s, how fast the body follows the ground and heading
	private const float StraightLegPitch = 10f; // degrees of pitch from which on the legs may stretch to the deck
	private const float WheelRadius = 0.0272f; // m, from the truck rays' origins to the ground under the board
	private const float RideHeight = 0.1f;     // m, of the body's origin above that ground
	private const float LandingLookAhead = 1.5f; // s of the flight that are searched for the ground
	private const int LandingLookSteps = 15;   // straight pieces that part of the flight path is traced in
	private const float GroundMinNormalY = 0.7f; // steeper surfaces are walls, not ground to ride or land on
	private const float EdgeMinLean = 0.01f;     // share of a normal against the travel; less is an edge beside the board, or level
	private const float SurfaceMinDot = 0.999f;  // of a contact's normal with that of the ground there; less is an edge of it
	private const float EdgeInset = 0.02f;       // m behind an edge, where the ground there is searched for
	private const float EdgeSearch = 0.1f;       // m above and below the edge
	private const float LowEdgeHeight = 0.17f;   // m above the wheels, of the highest edge that the rider's shape rolls up on
	private const float LowEdgeDepth = 0.1f;     // m behind a contact, where the steep face of a low edge has ended
	private const float LowEdgeSearch = 0.5f;    // m above and below the contact, where the ground there is searched for
	private const float AirSearchDepth = 30f;    // m, from the board down to the ground under a flight
	private const float StreetMinNormalY = 0.82f; // steeper surfaces, from 35° on, are the sides of ramps and cars, not a street
	private const float MaxHeightBelowCar = 1f;  // m above the road, up to which a car drives over the board; one on a hood is 1.4 m high or higher

	// Parts of skateboard_deck.glb. Its +X axis points to the nose, +Y up and +Z to the board's
	// right; the "2" truck sits at the nose.
	private static readonly string[] _deckPartPaths =
	{
		"skateboard_deck/Deck", "skateboard_deck/TruckBasePlate1", "skateboard_deck/TruckBasePlate2",
	};
	private static readonly string[] _frontTruckPaths =
	{
		"skateboard_deck/TruckHanger2", "skateboard_deck/Axel2", "skateboard_deck/Wheels2",
	};
	private static readonly string[] _rearTruckPaths =
	{
		"skateboard_deck/TruckHanger1", "skateboard_deck/Axel1", "skateboard_deck/Wheels1",
	};
	private static readonly string[] _boardShapePaths =
	{
		"DeckCollisionShape", "FrontTruckCollisionShape", "FrontTruckCollisionShape2",
	};

	private AnimationPlayer _riderAnimPlayer;
	private CameraController _camera;

	// ─────────────────────────────────────────────────────────────────────────


	public override void _Ready()
	{
		_riderAnimPlayer = GetNodeOrNull<AnimationPlayer>("Rider/RiderAnimationPlayer");
		_camera = GetNodeOrNull<CameraController>("CameraController");
		_ragdoll = GetChildren().OfType<RiderRagdoll>().FirstOrDefault();
		_riderShape = GetNodeOrNull<CollisionShape3D>("CollisionShape3D");
		_boardShapes = _boardShapePaths
			.Select(path => GetNodeOrNull<CollisionShape3D>(path))
			.Where(shape => shape != null)
			.ToArray();
		_setup = Setup?.ToSetup() ?? SkateboardSetup.Street;
		_motion.Reset(0f);
		CacheVisualParts();

		// The riding stance, the start of the clip that plays first, shows the modifiers where the feet stand.
		_riderAnimPlayer?.Play(RiderRideAnimation);
		_riderAnimPlayer?.Advance(0.0);
		_mirror?.CaptureStance();
		PoseRiderLegs(Transform3D.Identity);
		_legIK?.CaptureStance();
		ReadOllieClips();
	}

	public override void _Input(InputEvent @event)
	{
		// No board control while bailing from a crash.
		if (_isCrashed)
		{
			return;
		}

		if (@event.IsActionPressed("Reset"))
		{
			Respawn();
		}
	}

	public override void _PhysicsProcess(double delta)
	{
		float dt = (float)delta;

		// Read every step so that edits to the resource apply while the game runs.
		_setup = Setup?.ToSetup() ?? SkateboardSetup.Street;
		_riderBlend = Mathf.Max(_riderBlend - dt, 0f);

		// While bailing from a crash the player has no control over board or
		// camera; just let the board settle until the bail timer elapses.
		if (_isCrashed)
		{
			UpdateCrash(dt);
			return;
		}

		// While grinding the board is locked to the rail path; balance + jump are
		// the only inputs, handled entirely in UpdateGrind.
		if (_isGrinding)
		{
			UpdateGrind(dt);
			return;
		}

		if (_grindCooldown > 0f)
		{
			_grindCooldown -= dt;
		}

		bool grounded = IsOnFloor();
		Grounded = grounded;
		Vector3 normal = GetSurfaceNormal();
		CurrentSurfaceNormal = normal;
		SlopeAngle = ComputeSlopeAngle(normal);

		bool heldByWall = IsHeldByWall();
		if (heldByWall)
		{
			_motion.StandUp();
		}

		SkateboardTuning tuning = BuildTuning();
		var input = new BoardInput
		{
			Steer = Input.GetAxis("Left", "Right"),
			Slide = Input.IsActionPressed("SpeedRotate"),
			Forward = Input.IsActionPressed("Forward") && !heldByWall,
		};

		// ── Board motion: steering, grip, gravity, drag ───────────────────────
		bool jumping = false;
		if (grounded)
		{
			GroundSample ground = SampleGround(normal);
			if (heldByWall)
			{
				ground.AlongTravelGravity = Mathf.Min(ground.AlongTravelGravity, 0f);
			}

			_lastStep = _motion.StepGrounded(_setup, tuning, input, ground, dt);

			if (Input.IsActionJustPressed("Jump"))
			{
				_airVelY = JumpSpeed;
				_takeoffSink = 0f;
				jumping = true;
				StartOllie();
			}
		}
		else
		{
			_motion.StepAirborne(_setup, tuning, input, dt);
			_lastStep = default;
		}

		// ── Build velocity for CharacterBody3D ────────────────────────────────
		Vector3 travel = YawToDirection(_motion.TravelYaw);

		Vector3 velocity;
		if (grounded && !jumping)
		{
			velocity = ProjectOntoPlane(travel, normal) * _motion.Speed;

			// Leaving the ground keeps the vertical speed of the slope.
			_airVelY = velocity.Y;
			_takeoffSink = -velocity.Y;
		}
		else
		{
			velocity = travel * _motion.Speed;
			_airPull = JumpArc.DownhillPull(DownhillPull, StreetFallSpeed(velocity), _takeoffSink);
			if (!jumping)
			{
				float gravMult = _airVelY < 0f ? FallGravityMultiplier : 1f;
				_airVelY -= ((gravity * gravMult) + _airPull) * dt;
			}

			velocity.Y = _airVelY;
		}

		// Movable obstacles give way to the board and take some of its momentum.
		Vector3 approachVelocity = velocity;
		float obstacleImpact = PushObstacles(ref velocity, grounded && !jumping ? normal : null, dt);

		Velocity = velocity;
		Vector3 preMoveVelocity = velocity;
		Vector3 preMoveWheels = WheelsOnGround;
		MoveAndSlide();
		KnockDownPedestrians(preMoveVelocity);

		// Latching onto a rail takes priority over crashing: a grindable contact
		// becomes a grind instead of a bail when approached along the rail.
		if (_grindCooldown <= 0f && TryEnterGrind(preMoveVelocity, dt))
		{
			return;
		}

		// A hard enough collision this frame ends the run in a crash bail.
		if (obstacleImpact >= CrashImpactThreshold)
		{
			EnterCrash(approachVelocity);
			return;
		}

		if (CheckForCrash(preMoveVelocity, preMoveWheels))
		{
			return;
		}

		// The motion model owns the speed; do NOT sync it back from Velocity.
		// Only track vertical velocity when airborne for correct jump arcs.
		if (!grounded && !jumping)
		{
			_airVelY = Velocity.Y;
		}

		// ── Orient board to surface, tilt deck, steer trucks, pose rider ──────
		UpdateOrientation(UpdateOllie(normal, dt), dt);
		UpdateRidingVisuals(normal, dt);
		ShowRiderStance(grounded && !jumping);
	}

	// ── Helpers ───────────────────────────────────────────────────────────────

	/// <summary>The point below the middle of the board, level with the lowest points of the wheels.</summary>
	private Vector3 WheelsOnGround => GlobalPosition - (GlobalBasis.Y * RideHeight);

	private SkateboardTuning BuildTuning()
	{
		return new SkateboardTuning
		{
			Gravity = gravity,
			DragPerMass = 0.5f * AirDensity * DragCoefficient * FrontalArea / Mathf.Max(Mass, 1f),
			RollingResistance = RollingResistance,
			RiderMaxLean = Mathf.DegToRad(RiderMaxLeanDeg),
			MinSteerSpeed = MinSteerSpeed,
			WobbleOnsetSpeed = WobbleSpeedThreshold,
			WobbleRampSpeed = WobbleRampSpeed,
			WobbleMaxLateralAccel = WobbleMaxLateralAccel,
			WobbleFrequency = WobbleFrequency,
			SlideAngle = Mathf.DegToRad(SlideYawAngleDeg),
			SlideRotateRate = SlideYawSnapSpeed,
			SlideRecoveryRate = SlideRecoveryRate,
			AirSteerRate = AirSteerRate,
			AirSpinRate = AirSpinRate,
			PushMaxSpeed = PushMaxSpeed,
			PushSpeedGain = PushSpeedGain,
			PushDuration = PushDuration,
			TuckMinSlope = Mathf.DegToRad(TuckMinSlopeDeg),
			TuckAcceleration = TuckAcceleration,
			TuckDragFactor = TuckDragFactor,
			TuckSteerFactor = TuckSteerFactor,
		};
	}

	/// <summary>Gravity along and across the direction of travel on the ground under the board.</summary>
	private GroundSample SampleGround(Vector3 normal)
	{
		Vector3 along = ProjectOntoPlane(YawToDirection(_motion.TravelYaw), normal);
		Vector3 left = normal.Cross(along).Normalized();
		return new GroundSample
		{
			AlongTravelGravity = -gravity * along.Y,
			LateralGravity = -gravity * left.Y,
			NormalLoadFactor = Mathf.Clamp(normal.Y, 0f, 1f),
		};
	}

	/// <summary>
	/// True while a wall or something else that is steep, such as a parked car, takes most of the board's
	/// speed. The motion model keeps that speed, so a push, a tuck or the slope down to the wall would
	/// only store up more of it, until it counts as a crash.
	/// </summary>
	private bool IsHeldByWall()
	{
		return IsOnWall() && Velocity.Dot(YawToDirection(_motion.TravelYaw)) < 0.5f * _motion.Speed;
	}

	/// <summary>
	/// Normal of the ground under the board: the mean of what the rays at the trucks hit. Where a truck
	/// has none below it, the ground behind an edge ahead that the rider's shape has run up on comes
	/// first, then the ground under the other truck, and last the contact of that shape. An edge without
	/// such ground behind it is none itself; over it the board goes on as in the step before.
	/// </summary>
	private Vector3 GetSurfaceNormal()
	{
		Vector3 front = GroundNormal(FrontTruckRay);
		Vector3 rear = GroundNormal(RearTruckRay);
		Vector3 contact = IsOnFloor() ? GetFloorNormal() : Vector3.Up;
		if ((front == Vector3.Zero || rear == Vector3.Zero) && TouchesEdgeAhead(out Vector3 behindEdge))
		{
			if (behindEdge != Vector3.Zero)
			{
				return behindEdge;
			}

			contact = CurrentSurfaceNormal;
		}

		Vector3 underTrucks = (front + rear).Normalized();
		return underTrucks != Vector3.Zero ? underTrucks : contact;
	}

	/// <summary>
	/// Whether the rider's shape stands on something that leans against the travel, such as the edge of a
	/// slab a few centimetres higher than the one before it. The contact with an edge leans back by up to
	/// <see cref="CharacterBody3D.FloorMaxAngle"/>: along its normal, the speed of the board would throw
	/// it high into the air. So would ground that rises behind an edge. It is the side of a ramp, which
	/// the rider's shape, wider than the board, can touch beside it, and it counts only once a truck is on
	/// it. A ramp straight ahead counts at once: there the contact is on its surface.
	/// </summary>
	/// <param name="ground">Normal of the ground behind the contact; zero when there is none that counts.</param>
	private bool TouchesEdgeAhead(out Vector3 ground)
	{
		ground = Vector3.Zero;
		using KinematicCollision3D contact = IsOnFloor() ? GetLastSlideCollision() : null;
		Vector3 leaning = contact?.GetNormal() ?? Vector3.Zero;
		Vector3 travel = YawToDirection(_motion.TravelYaw);
		if (leaning.Dot(travel) > -EdgeMinLean)
		{
			return false;
		}

		Vector3 normal = GroundNormalBelow(BehindContact(contact, EdgeInset) + (Vector3.Up * EdgeSearch), 2f * EdgeSearch);
		bool isOnSurface = leaning.Dot(normal) > SurfaceMinDot;
		if (isOnSurface && IsLowEdge(contact, WheelsOnGround, out Vector3 behindLip))
		{
			// The steep face of a lip ends before the board is on it.
			normal = behindLip;
			isOnSurface = leaning.Dot(normal) > SurfaceMinDot;
		}

		bool rises = normal.Dot(travel) < CurrentSurfaceNormal.Dot(travel) - EdgeMinLean;
		if (isOnSurface || !rises)
		{
			ground = normal;
		}

		return true;
	}

	/// <summary>
	/// Whether a contact is with something low that the rider's shape rolls up on, such as the lip of a
	/// driveway or the edge of a slab: the engine takes it for floor, and the ground behind it is at most
	/// <see cref="LowEdgeHeight"/> above the wheels. The normal of the contact does not tell it from a
	/// wall: the slimmer the shape, the farther it leans back from the same edge.
	/// </summary>
	/// <param name="wheels">Place of the wheels on the ground before the contact.</param>
	/// <param name="ground">Normal of the ground behind the edge; zero if the contact is with none.</param>
	private bool IsLowEdge(KinematicCollision3D contact, Vector3 wheels, out Vector3 ground)
	{
		ground = Vector3.Zero;
		if (contact.GetAngle() > FloorMaxAngle)
		{
			return false;
		}

		Vector3 above = BehindContact(contact, LowEdgeDepth) + (Vector3.Up * LowEdgeSearch);
		Vector3 normal = GroundNormalBelow(above, 2f * LowEdgeSearch);
		if (normal == Vector3.Zero || (LandingRay.GetCollisionPoint() - wheels).Dot(GlobalBasis.Y) > LowEdgeHeight)
		{
			return false;
		}

		ground = normal;
		return true;
	}

	/// <summary>The point <paramref name="depth"/> metres farther than a contact, level with it.</summary>
	private static Vector3 BehindContact(KinematicCollision3D contact, float depth)
	{
		Vector3 normal = contact.GetNormal();
		return contact.GetPosition() - (new Vector3(normal.X, 0f, normal.Z).Normalized() * depth);
	}

	/// <summary>Normal of the ground within <paramref name="depth"/> metres straight below a point; zero when there is none.</summary>
	private Vector3 GroundNormalBelow(Vector3 point, float depth)
	{
		if (LandingRay == null)
		{
			return Vector3.Zero;
		}

		LandingRay.GlobalPosition = point;
		LandingRay.TargetPosition = Vector3.Down * depth;
		LandingRay.ForceRaycastUpdate();
		return GroundNormal(LandingRay);
	}

	/// <summary>Normal of the ground that a ray hits; zero when it hits nothing, or a wall such as the end of a slab.</summary>
	private static Vector3 GroundNormal(RayCast3D ray)
	{
		if (ray == null || !ray.IsColliding())
		{
			return Vector3.Zero;
		}

		Vector3 normal = ray.GetCollisionNormal();
		return normal.Y >= GroundMinNormalY ? normal : Vector3.Zero;
	}

	/// <summary>
	/// Speed at which the street under the board falls away as the board flies on, m/s: 0 where it is
	/// level or there is none, negative where it rises.
	/// </summary>
	private float StreetFallSpeed(Vector3 horizontalVelocity)
	{
		Vector3 normal = GroundNormalBelow(GlobalPosition, AirSearchDepth);
		return normal.Y >= StreetMinNormalY ? normal.Dot(horizontalVelocity) / normal.Y : 0f;
	}

	private float ComputeSlopeAngle(Vector3 normal)
	{
		Vector3 fwdH = YawToDirection(_motion.TravelYaw);
		Vector3 right = fwdH.Cross(normal);
		if (right.LengthSquared() < 1e-6f)
		{
			return 0f;
		}

		Vector3 fwdSlope = normal.Cross(right.Normalized()).Normalized();
		return Mathf.Asin(Mathf.Clamp(-fwdSlope.Y, -1f, 1f));
	}

	private static Vector3 YawToDirection(float yaw)
	{
		return new Vector3(Mathf.Sin(yaw), 0f, Mathf.Cos(yaw));
	}

	private static Vector3 ProjectOntoPlane(Vector3 v, Vector3 normal)
	{
		Vector3 p = v - v.Dot(normal) * normal;
		return p.LengthSquared() > 1e-6f ? p.Normalized() : v;
	}

	/// <summary>Turns the body toward the board heading on the ground plane. Lean is visual only (see <see cref="UpdateRidingVisuals"/>).</summary>
	private void UpdateOrientation(Vector3 normal, float dt)
	{
		Vector3 fwdH = YawToDirection(_motion.BoardYaw);
		Vector3 right = fwdH.Cross(normal);
		if (right.LengthSquared() < 1e-4f)
		{
			return;
		}

		right = right.Normalized();
		Vector3 up = normal;
		Vector3 fwd = up.Cross(right).Normalized();

		var targetBasis = new Basis(right, up, -fwd);
		var smoothed = GlobalTransform.Basis.Slerp(targetBasis, 1f - Mathf.Exp(-OrientationRate * dt));
		GlobalTransform = new Transform3D(smoothed, GlobalTransform.Origin);
	}

	/// <summary>
	/// Tilts the deck by the steering deck tilt plus a visible wobble shimmy, steers the truck
	/// hangers, axles and wheels by their steer angles, and poses the rider's legs for the turn.
	/// </summary>
	private void UpdateRidingVisuals(Vector3 normal, float dt)
	{
		float wobble = Mathf.DegToRad(WobbleVisualTiltDeg) * _lastStep.WobbleIntensity * Mathf.Sin(_motion.WobblePhase);
		float deckTilt = Mathf.Clamp(_motion.DeckTilt + wobble, -_setup.MaxDeckTilt, _setup.MaxDeckTilt);

		// The rider balances the side force of the wheels, or follows the deck when that leans further.
		float load = gravity * Mathf.Max(normal.Y, 0.2f);
		float balanceLean = Mathf.Atan2(_lastStep.TireLateralAccel, load);
		float riderLean = Mathf.Abs(balanceLean) >= Mathf.Abs(_motion.DeckTilt) ? balanceLean : _motion.DeckTilt;

		PoseBoardAndRider(deckTilt, _ollie.Pitch, riderLean, dt);
	}

	/// <summary>
	/// Shows the deck tilted by <paramref name="deckTilt"/>, with the trucks steered to match, and the
	/// board pitched by <paramref name="deckPitch"/>, radians; the rider is left as it is. The crash
	/// replay poses the board with it.
	/// </summary>
	public void ShowDeck(float deckTilt, float deckPitch)
	{
		PoseBoard(deckTilt, deckPitch);
	}

	private void PoseBoardAndRider(float deckTilt, float deckPitch, float riderLean, float dt)
	{
		Transform3D deckMotion = PoseBoard(deckTilt, deckPitch);
		_riderLean += (riderLean - _riderLean) * (1f - Mathf.Exp(-RiderLeanRate * dt));
		_hipShift = Mathf.Clamp(HipShiftPerG * Mathf.Tan(_riderLean), -MaxHipShift, MaxHipShift);
		if (_mirror != null)
		{
			_mirror.Weight = Mathf.MoveToward(_mirror.Weight, Fakie ? 1f : 0f, dt / RiderTurnTime);
		}

		if (_legIK != null)
		{
			// The pushing foot, the one at the trailing end of the board, lets go of the deck before it
			// reaches the ground and takes hold of it again as it lands on it, or at once for an ollie.
			bool footOffDeck = PushProgress > 0.08f && PushProgress < 0.82f;
			float change = dt / Mathf.Max(_ollie.Airborne ? OllieBlendTime : 0.1f * PushDuration, dt);
			_legIK.LeftFootOnDeck = Mathf.MoveToward(_legIK.LeftFootOnDeck, footOffDeck && Fakie ? 0f : 1f, change);
			_legIK.RightFootOnDeck = Mathf.MoveToward(_legIK.RightFootOnDeck, footOffDeck && !Fakie ? 0f : 1f, change);
		}

		PoseRiderLegs(deckMotion);
	}

	/// <summary>
	/// Tilts the deck, steers the truck hangers, axles and wheels, and pitches all of them about the
	/// middle of the deck. Returns the motion of the deck in the board's space.
	/// </summary>
	private Transform3D PoseBoard(float deckTilt, float deckPitch)
	{
		var tilt = new Transform3D(new Basis(Vector3.Right, deckTilt), Vector3.Zero);
		for (int i = 0; i < _deckParts.Length; i++)
		{
			_deckParts[i].Transform = tilt * _deckPartsRest[i];
		}

		// The front axle steers toward the tilt, the rear axle away from it.
		float frontSteer = TruckKinematics.SteerAngle(deckTilt, Mathf.DegToRad(_setup.FrontPivotAngleDeg));
		float rearSteer = TruckKinematics.SteerAngle(deckTilt, Mathf.DegToRad(_setup.RearPivotAngleDeg));
		PoseTruck(_frontTruck, _frontTruckRest, _frontTruckPivot, -frontSteer);
		PoseTruck(_rearTruck, _rearTruckRest, _rearTruckPivot, rearSteer);
		ShownDeckTilt = deckTilt;

		// The model's +Z axis points to the board's right, so a turn about it lifts the nose.
		var pitch = new Transform3D(new Basis(Vector3.Back, deckPitch), Vector3.Zero);
		if (_deckNode != null)
		{
			_deckNode.Transform = _deckRest * pitch;
		}

		ShownDeckPitch = deckPitch;
		return _deckRest * pitch * tilt * _deckRest.AffineInverse();
	}

	/// <summary>
	/// Feeds the rider's leg IK: the feet move with the deck and the hips shift toward the turn,
	/// while the rider node and the torso stay upright.
	/// </summary>
	/// <param name="deckMotion">Motion of the deck in the board's space.</param>
	private void PoseRiderLegs(Transform3D deckMotion)
	{
		Skeleton3D skeleton = _legIK?.GetSkeleton();
		if (skeleton == null)
		{
			return;
		}

		Transform3D skeletonToBody = GlobalTransform.AffineInverse() * skeleton.GlobalTransform;
		Transform3D bodyToSkeleton = skeletonToBody.AffineInverse();
		_legIK.FootMotion = bodyToSkeleton * deckMotion * skeletonToBody;
		_legIK.HipShift = bodyToSkeleton.Basis * new Vector3(_hipShift, 0f, 0f);
		_legIK.Up = bodyToSkeleton.Basis * Vector3.Up;
		_legIK.Straighten = Mathf.Min(Mathf.Abs(ShownDeckPitch) / Mathf.DegToRad(StraightLegPitch), 1f);
	}

	private static void PoseTruck(Node3D[] parts, Transform3D[] rest, Vector3 pivot, float yaw)
	{
		Transform3D turn = new Transform3D(Basis.Identity, pivot)
			* new Transform3D(new Basis(Vector3.Up, yaw), Vector3.Zero)
			* new Transform3D(Basis.Identity, -pivot);
		for (int i = 0; i < parts.Length; i++)
		{
			parts[i].Transform = turn * rest[i];
		}
	}

	private void CacheVisualParts()
	{
		_deckNode = GetNodeOrNull<Node3D>("skateboard_deck");
		_deckRest = _deckNode?.Transform ?? Transform3D.Identity;
		SkeletonModifier3D[] modifiers = GetNodeOrNull<Node3D>("Rider")?
			.FindChildren("*", nameof(SkeletonModifier3D), true, false)
			.OfType<SkeletonModifier3D>()
			.ToArray() ?? Array.Empty<SkeletonModifier3D>();
		_legIK = modifiers.OfType<RiderLegIK>().FirstOrDefault();
		_mirror = modifiers.OfType<RiderMirror>().FirstOrDefault();

		(_deckParts, _deckPartsRest) = FindParts(_deckPartPaths);
		(_frontTruck, _frontTruckRest) = FindParts(_frontTruckPaths);
		(_rearTruck, _rearTruckRest) = FindParts(_rearTruckPaths);
		_frontTruckPivot = _frontTruck.Length > 0 ? _frontTruckRest[0].Origin : Vector3.Zero;
		_rearTruckPivot = _rearTruck.Length > 0 ? _rearTruckRest[0].Origin : Vector3.Zero;
	}

	private (Node3D[] Nodes, Transform3D[] RestPoses) FindParts(string[] paths)
	{
		Node3D[] nodes = paths
			.Select(path => GetNodeOrNull<Node3D>(path))
			.Where(node => node != null)
			.ToArray();
		return (nodes, nodes.Select(node => node.Transform).ToArray());
	}

	/// <summary>Reads the phases of the rider's jump from the markers in the clips.</summary>
	private void ReadOllieClips()
	{
		if (_riderAnimPlayer == null)
		{
			return;
		}

		Animation ollie = _riderAnimPlayer.GetAnimation(RiderOllieAnimation);
		_ollieClip = new OllieClip(
			(float)ollie.GetMarkerTime("popped"), (float)ollie.GetMarkerTime("tucked"), (float)ollie.GetMarkerTime("reach"), ollie.Length);
		Animation land = _riderAnimPlayer.GetAnimation(RiderLandAnimation);
		_landTouchdown = (float)land.GetMarkerTime("touchdown");
		_landAbsorbed = (float)land.GetMarkerTime("absorbed");
	}

	/// <summary>
	/// Starts an ollie: the trailing end of the board is popped, and the rider's clip begins, which
	/// <see cref="UpdateOllie"/> then moves on with the flight.
	/// </summary>
	private void StartOllie()
	{
		_ollie.Pop(_ollieClip, Mathf.DegToRad(OlliePitchDeg), Fakie);

		// The clip begins in the riding stance; out of another pose it is blended in, faster out of a
		// push, whose foot has to come back to the board.
		float blend = RiderBlendTime;
		if (_riderAnimPlayer?.AssignedAnimation == RiderPushAnimation)
		{
			blend = OllieBlendTime;
		}
		else if (_riderAnimPlayer?.AssignedAnimation == RiderRideAnimation && _riderBlend <= 0f)
		{
			blend = 0f;
		}

		PlayRider(RiderOllieAnimation, blend, 0f);
		_shownStance = RiderStance.Riding;
		_shownSlide = 0f;
	}

	/// <summary>
	/// Moves an ollie on by a step. In the air it fits the board's pitch and the rider's clip to the
	/// flight; on the ground, from the step that touches down on, it is over. Returns the direction the
	/// body should point up in: along the ground's normal, and before a landing along the normal there,
	/// so that all wheels touch down.
	/// </summary>
	private Vector3 UpdateOllie(Vector3 normal, float dt)
	{
		if (IsOnFloor())
		{
			// The ground was measured before the board moved: at the touchdown that was still in the air.
			bool touchesDown = _ollie.Airborne;
			EndOllie(dt);
			_ollie.Settle(dt);
			return touchesDown ? GetFloorNormal() : normal;
		}

		if (!_ollie.Airborne)
		{
			return normal;
		}

		// The board has moved already: the step began one step farther from the ground.
		float timeToGround = PredictLanding(out Vector3 landingNormal);
		_ollie.StepAirborne(timeToGround + dt, MaxDeckPitch(), dt);
		_riderAnimPlayer?.Seek(_ollie.ClipTime);
		return timeToGround <= _ollieClip.ReachTime ? landingNormal : normal;
	}

	/// <summary>Ends an ollie on the ground or on a rail: the rider takes up the landing and stands up.</summary>
	private void EndOllie(float dt)
	{
		if (!_ollie.Airborne)
		{
			return;
		}

		_ollie.Land();

		// The landing begins where the ollie's clip ends, at some moment within this step: the frame moves
		// it on by the whole step from as long before the touchdown as the ollie's clip still had to run.
		// When that is not within the step, the ground came early and the landing is blended in.
		float clipLeft = _ollieClip.Length - _ollie.ClipTime;
		PlayRider(RiderLandAnimation, clipLeft < dt ? 0f : OllieBlendTime);
		_riderAnimPlayer?.Seek(_landTouchdown - Mathf.Min(clipLeft, _landTouchdown));
		_riderAnimPlayer?.Queue(RiderRideAnimation);
	}

	/// <summary>Plays a clip of the rider, cross-faded from the pose shown now for <paramref name="blend"/> seconds.</summary>
	private void PlayRider(StringName clip, float blend, float speed = 1f, bool fromEnd = false)
	{
		_riderAnimPlayer?.Play(clip, blend, speed, fromEnd);
		_riderBlend = blend;
	}

	/// <summary>
	/// Follows the flight path until it meets the ground. Returns the time until then, seconds, and the
	/// normal of the ground there; <see cref="LandingLookAhead"/> and straight up when it is not that near.
	/// </summary>
	private float PredictLanding(out Vector3 normal)
	{
		normal = Vector3.Up;
		if (LandingRay == null)
		{
			return LandingLookAhead;
		}

		Vector3 start = WheelsOnGround;
		Vector3 travel = YawToDirection(_motion.TravelYaw) * _motion.Speed;
		const float step = LandingLookAhead / LandingLookSteps;
		Vector3 from = start;
		for (int i = 0; i < LandingLookSteps; i++)
		{
			float time = (i + 1) * step;
			Vector3 to = start + (travel * time);
			to.Y += JumpArc.Rise(_airVelY, gravity + _airPull, (gravity * FallGravityMultiplier) + _airPull, time);
			LandingRay.GlobalPosition = from;
			LandingRay.TargetPosition = to - from;
			LandingRay.ForceRaycastUpdate();
			if (LandingRay.IsColliding())
			{
				Vector3 surface = GroundNormal(LandingRay);
				if (surface == Vector3.Zero)
				{
					return LandingLookAhead;
				}

				normal = surface;
				return (i * step) + (step * from.DistanceTo(LandingRay.GetCollisionPoint()) / from.DistanceTo(to));
			}

			from = to;
		}

		return LandingLookAhead;
	}

	/// <summary>Pitch at which the popped end of the board would touch the ground, radians; no limit away from it.</summary>
	private float MaxDeckPitch()
	{
		RayCast3D ray = _ollie.NosePopped ? FrontTruckRay : RearTruckRay;
		if (ray == null)
		{
			return Mathf.Pi;
		}

		ray.ForceRaycastUpdate();
		if (!ray.IsColliding())
		{
			return Mathf.Pi;
		}

		float clearance = ray.GlobalPosition.DistanceTo(ray.GetCollisionPoint()) - WheelRadius;
		return OllieMotion.MaxPitch(clearance, Mathf.Abs(ray.Position.Z));
	}

	/// <summary>
	/// Plays the clip of the rider's stance or powerslide when it changes, and lets the riding stance
	/// follow the speed. The push loops at the pace of the motion model's pushes. An ollie plays on
	/// until the rider has landed, before the rider pushes, tucks or slides on the ground again.
	/// </summary>
	private void ShowRiderStance(bool onGround)
	{
		if (_riderAnimPlayer == null)
		{
			return;
		}

		RiderStance stance = _motion.Stance;
		float slide = SlideToShow(onGround);
		_cruising = !_isGrinding && _motion.Speed > (_cruising ? CruiseSpeed - CruiseSpeedMargin : CruiseSpeed);
		bool isLanding = _riderAnimPlayer.AssignedAnimation == RiderLandAnimation;
		bool hasLanded = !isLanding || _riderAnimPlayer.CurrentAnimationPosition >= _landAbsorbed;
		if (stance == _shownStance && slide == _shownSlide)
		{
			if (stance == RiderStance.Riding && slide == 0f && hasLanded)
			{
				FollowRidingSpeed(isLanding);
			}

			return;
		}

		if (!hasLanded || (stance != RiderStance.Riding && !onGround))
		{
			return;
		}

		if (slide != 0f)
		{
			// Steering left swings the nose to the left, so the rider, who faces the board's right side,
			// slides with the chest downhill; steering right, with the back downhill.
			PlayRider(slide < 0f ? RiderFrontsideAnimation : RiderBacksideAnimation, RiderBlendTime);
			_riderAnimPlayer.Queue(slide < 0f ? RiderFrontsideHoldAnimation : RiderBacksideHoldAnimation);
		}
		else if (stance == RiderStance.Pushing)
		{
			float length = _riderAnimPlayer.GetAnimation(RiderPushAnimation).Length;
			PlayRider(RiderPushAnimation, RiderBlendTime, length / PushDuration);
			_riderAnimPlayer.Seek(PushProgress * length);
		}
		else if (stance == RiderStance.Tucked)
		{
			ShowTuck(isLanding);
		}
		else if (_cruising && HasSlid())
		{
			PlayRider(RiderSlideRecoverAnimation, SlideRecoverBlendTime);
			_riderAnimPlayer.Queue(RiderCruiseAnimation);
		}
		else if (_cruising)
		{
			PlayRider(RiderCruiseAnimation, CruiseBlendTime);
		}
		else if (_shownStance == RiderStance.Tucked)
		{
			// Stand up the way the rider went down, from as far as that was. At its start the clip must
			// not be played "from the end", which would first jump to the full tuck.
			bool isDown = _riderAnimPlayer.CurrentAnimationPosition > 0.0;
			PlayRider(RiderTuckAnimation, 0f, -1f, isDown);
			_riderAnimPlayer.Queue(RiderRideAnimation);
		}
		else
		{
			PlayRider(RiderRideAnimation, _shownSlide != 0f ? CruiseBlendTime : RiderBlendTime);
		}

		_shownStance = stance;
		_shownSlide = slide;
	}

	/// <summary>
	/// Direction of the powerslide the rider shows, positive right, 0 for none. A slide that leaves the
	/// ground without a jump is shown until the board lands.
	/// </summary>
	private float SlideToShow(bool onGround)
	{
		if (!onGround && !_isGrinding)
		{
			return _shownSlide;
		}

		bool isFast = _motion.Speed > (_shownSlide == 0f ? SlideShowSpeed : SlideStopSpeed);
		return _motion.Powersliding && isFast ? _motion.SlideDirection : 0f;
	}

	/// <summary>True when the rider shows a powerslide and has got far enough into it to need a recovery.</summary>
	private bool HasSlid()
	{
		string clip = _riderAnimPlayer.AssignedAnimation;
		bool isEntering = clip == RiderFrontsideAnimation || clip == RiderBacksideAnimation;
		return _shownSlide != 0f && (!isEntering || _riderAnimPlayer.CurrentAnimationPosition >= SlideCommitTime);
	}

	/// <summary>
	/// Crouches the rider at speed and stands them up when the board slows down. After a landing at
	/// speed the rider rises only as far as the crouch.
	/// </summary>
	private void FollowRidingSpeed(bool isLanding)
	{
		string clip = _riderAnimPlayer.AssignedAnimation;
		if (_cruising && (isLanding || clip == RiderRideAnimation))
		{
			PlayRider(RiderCruiseAnimation, CruiseBlendTime);
		}
		else if (!_cruising && clip == RiderCruiseAnimation)
		{
			PlayRider(RiderRideAnimation, CruiseBlendTime);
		}
	}

	private void ShowTuck(bool isLanding)
	{
		// While the rider still stands up from the last tuck, the clip only turns around.
		string clip = _riderAnimPlayer.AssignedAnimation;
		bool isCrouched = clip == RiderCruiseAnimation || clip == RiderSlideRecoverAnimation;
		float blend = _shownSlide != 0f ? SlideRecoverBlendTime : RiderBlendTime;
		PlayRider(RiderTuckAnimation, clip == RiderTuckAnimation ? 0f : blend);
		if (isLanding)
		{
			// Down already: only the rest of the clip, for as long as the cross-fade takes.
			_riderAnimPlayer.Seek(_riderAnimPlayer.CurrentAnimationLength - RiderBlendTime);
		}
		else if (isCrouched)
		{
			_riderAnimPlayer.Seek(TuckFromCruise);
		}
	}

	/// <summary>
	/// Knocks away the movable obstacles, such as recycling bins, that the board runs into in this
	/// step. The board's own collisions leave them out, because a tipped bin would be a ramp to it.
	/// Each impulse ends the closing speed at the contact, plus the obstacle's bounce, and its
	/// reaction changes the board's speed and direction.
	/// </summary>
	/// <param name="velocity">Velocity the board is about to move with; changed by the reaction.</param>
	/// <param name="groundNormal">Normal of the ground the board rolls on; null in the air.</param>
	/// <returns>
	/// Hardest impact, closing speed × mass, kg·m/s. The mass is the reduced mass of the rider and the
	/// obstacle: one that gives way hits less hard than a wall.
	/// </returns>
	private float PushObstacles(ref Vector3 velocity, Vector3? groundNormal, float dt)
	{
		if (ObstacleCast == null)
		{
			return 0f;
		}

		ObstacleCast.TargetPosition = ObstacleCast.GlobalBasis.Inverse() * (velocity * dt);
		ObstacleCast.ForceShapecastUpdate();
		float hardestImpact = 0f;
		Vector3 change = Vector3.Zero;
		int count = ObstacleCast.GetCollisionCount();
		for (int i = 0; i < count; i++)
		{
			if (ObstacleCast.GetCollider(i) is not RigidBody3D body)
			{
				continue;
			}

			Vector3 normal = ObstacleCast.GetCollisionNormal(i);
			Vector3 offset = ObstacleCast.GetCollisionPoint(i) - body.GlobalPosition;
			PhysicsDirectBodyState3D state = PhysicsServer3D.BodyGetDirectState(body.GetRid());
			float closingSpeed = (state.GetVelocityAtLocalPosition(offset) - velocity).Dot(normal);
			if (closingSpeed <= 0f)
			{
				continue;
			}

			// Speed per impulse at the contact: off the centre of mass the obstacle also turns.
			Vector3 arm = offset - state.CenterOfMass;
			Vector3 spin = state.InverseInertiaTensor * arm.Cross(normal);
			float obstacleMobility = state.InverseMass + spin.Cross(arm).Dot(normal);
			float bounce = body.PhysicsMaterialOverride?.Bounce ?? 0f;
			float impulse = (1f + bounce) * closingSpeed / ((1f / Mass) + obstacleMobility);
			body.ApplyImpulse(-impulse * normal, offset);
			change += impulse / Mass * normal;
			hardestImpact = Mathf.Max(hardestImpact, closingSpeed * Mass * body.Mass / (Mass + body.Mass));
		}

		if (change == Vector3.Zero)
		{
			return 0f;
		}

		if (groundNormal is Vector3 ground)
		{
			// The ground takes the part that would lift the board or press it down.
			change -= change.Dot(ground) * ground;
		}

		Vector3 up = groundNormal ?? Vector3.Up;
		Vector3 along = ProjectOntoPlane(YawToDirection(_motion.TravelYaw), up);
		_motion.Bump(change.Dot(along), change.Dot(up.Cross(along)));
		_airVelY += change.Y;
		velocity += change;
		return hardestImpact;
	}

	/// <summary>
	/// Knocks down the pedestrians that the board has run into in this step, with the velocity it had
	/// before <see cref="CharacterBody3D.MoveAndSlide"/> deflected it. They cannot see to it
	/// themselves: a crash takes the rider off the board before their next step.
	/// </summary>
	private void KnockDownPedestrians(Vector3 preMoveVelocity)
	{
		for (int i = 0; i < GetSlideCollisionCount(); i++)
		{
			KinematicCollision3D collision = GetSlideCollision(i);
			for (int j = 0; j < collision.GetCollisionCount(); j++)
			{
				if (collision.GetCollider(j) is MobileNpc pedestrian)
				{
					pedestrian.KnockDown(new Strike(
						collision.GetPosition(j).ToNumerics(), -collision.GetNormal(j).ToNumerics(), preMoveVelocity.ToNumerics(), StrikeMass));
				}
			}
		}
	}

	/// <summary>
	/// Inspects this frame's slide collisions and, if any impact exceeds the
	/// crash threshold, enters the crash bail state. Floor/landing impacts
	/// (near-vertical normals) and low edges are ignored so only head-on hits
	/// against walls, cars, and obstacles can crash the rider.
	/// </summary>
	/// <param name="preMoveVelocity">Velocity before MoveAndSlide deflected it.</param>
	/// <param name="wheels">Place of the wheels before that move.</param>
	/// <returns>True if a crash was triggered this frame.</returns>
	private bool CheckForCrash(Vector3 preMoveVelocity, Vector3 wheels)
	{
		int count = GetSlideCollisionCount();
		for (int i = 0; i < count; i++)
		{
			KinematicCollision3D collision = GetSlideCollision(i);
			Vector3 normal = collision.GetNormal();

			// Skip floor/landing contacts; only roughly-horizontal impacts crash.
			if (Mathf.Abs(normal.Y) > CrashWallNormalMaxY || IsLowEdge(collision, wheels, out _))
			{
				continue;
			}

			// Closing speed into the surface, relative to a (possibly moving) collider.
			Vector3 relativeVelocity = preMoveVelocity - collision.GetColliderVelocity();
			float closingSpeed = -relativeVelocity.Dot(normal);
			if (closingSpeed <= 0f)
			{
				continue;
			}

			float impactForce = closingSpeed * Mass;
			if (impactForce >= CrashImpactThreshold)
			{
				EnterCrash(preMoveVelocity);
				return true;
			}
		}
		return false;
	}

	/// <summary>
	/// Starts a crash bail. The rider leaves the board as a ragdoll, launched with
	/// <paramref name="velocityBefore"/>, the velocity before the impact, and the velocity after
	/// it; the board goes on alone, colliding with its deck and trucks only.
	/// </summary>
	private void EnterCrash(Vector3 velocityBefore)
	{
		_isCrashed = true;
		_crashTimer = CrashBailDuration;
		_motion.Powersliding = false;
		_motion.Skidding = false;
		_motion.StandUp();
		_lastStep = default;
		_ollie.Land();

		UseBoardColliders(true);
		_ragdoll?.Activate(velocityBefore, Velocity, this);

		// Lock the camera so the player loses camera control during the bail; it keeps the rider in view.
		if (_camera != null)
		{
			_camera.Frozen = true;
			_camera.LookTarget = _ragdoll?.Pelvis;
		}

		Crashed?.Invoke(this, new BoardCrashedEventArgs(velocityBefore, Velocity));
	}

	/// <summary>Collides with the rider's capsule while riding, or with the board's deck and trucks alone while bailing.</summary>
	private void UseBoardColliders(bool boardOnly)
	{
		if (_riderShape == null || _boardShapes.Length == 0)
		{
			return;
		}

		_riderShape.Disabled = boardOnly;
		foreach (CollisionShape3D shape in _boardShapes)
		{
			shape.Disabled = !boardOnly;
		}
	}

	/// <summary>
	/// Runs while crashed: no player input is read. The board keeps its
	/// post-impact momentum, falls under gravity, and bleeds off speed on the
	/// ground. Unless <see cref="HoldBailUntilRespawn"/> is set, the rider
	/// respawns when the bail timer elapses.
	/// </summary>
	private void UpdateCrash(float dt)
	{
		Vector3 velocity = Velocity;
		if (IsOnFloor())
		{
			velocity = velocity.Lerp(Vector3.Zero, CrashGroundFriction * dt);
		}
		else
		{
			velocity.Y -= gravity * dt;
		}

		Velocity = GiveWayToCars(velocity);
		MoveAndSlide();

		// Without the rider the board drops level.
		_ollie.Settle(dt);
		PoseBoard(ShownDeckTilt, _ollie.Pitch);

		if (HoldBailUntilRespawn)
		{
			return;
		}

		_crashTimer -= dt;
		if (_crashTimer <= 0f)
		{
			Respawn();
		}
	}

	/// <summary>
	/// Lets the cars that have run into the bailing board since its last step knock it away and then
	/// drive over it. Nothing slows a car down, and <see cref="CharacterBody3D.MoveAndSlide"/> would
	/// move the board out of the car by the shortest way, which can lead through the road.
	/// </summary>
	/// <param name="velocity">Velocity of the board before the hits, m/s.</param>
	/// <returns>Its velocity after them, m/s.</returns>
	private Vector3 GiveWayToCars(Vector3 velocity)
	{
		foreach (CollisionShape3D shape in _boardShapes)
		{
			using var query = new PhysicsShapeQueryParameters3D
			{
				Shape = shape.Shape,
				Transform = shape.GlobalTransform,
				CollisionMask = CollisionMask,
			};
			foreach (Godot.Collections.Dictionary hit in GetWorld3D().DirectSpaceState.IntersectShape(query))
			{
				if (hit["collider"].AsGodotObject() is not NpcCar car || _carsOver.Contains(car))
				{
					continue;
				}

				// After a crash in a jump the board can lie on the car: there the two collide as usual.
				Vector3 place = car.ToLocal(GlobalPosition);
				if (place.Y > MaxHeightBelowCar)
				{
					continue;
				}

				_carsOver.Add(car);
				AddCollisionExceptionWith(car);

				// The origin of a car is below its front axle. Only the bumper ahead of it knocks the board away.
				float closingSpeed = car.Speed - velocity.Dot(car.Heading);
				if (place.Z < 0f && closingSpeed > 0f)
				{
					velocity += (1f + Strike.Bounce) * closingSpeed * car.Heading;
				}
			}
		}

		return velocity;
	}

	// ── Grind ───────────────────────────────────────────────────────────────────

	/// <summary>
	/// Inspects what the board has touched in this frame, and what it stands on,
	/// for a grindable rail and, if the board has enough speed and is travelling
	/// roughly along the rail, latches onto it. Grindable geometry is tagged with
	/// the "Grindable" group and carries a <see cref="Path3D"/> (via a "grind_path"
	/// NodePath metadata, by being a Path3D itself, or as a descendant) describing
	/// the rail line.
	/// </summary>
	/// <param name="preMoveVelocity">Velocity before MoveAndSlide deflected it.</param>
	/// <returns>True if a grind was entered this frame.</returns>
	private bool TryEnterGrind(Vector3 preMoveVelocity, float dt)
	{
		if (_motion.Speed < GrindMinEntrySpeed)
		{
			return false;
		}

		int count = GetSlideCollisionCount();
		for (int i = 0; i < count; i++)
		{
			if (TryEnterGrind(GetSlideCollision(i).GetCollider(), preMoveVelocity, dt))
			{
				return true;
			}
		}

		// Rolling onto a grindable that is level with the ground, such as a red kerb, is no collision.
		return IsOnFloor() && FrontTruckRay.GetColliderRid() == RearTruckRay.GetColliderRid() &&
			TryEnterGrind(FrontTruckRay.GetCollider(), preMoveVelocity, dt);
	}

	private bool TryEnterGrind(GodotObject collider, Vector3 preMoveVelocity, float dt)
	{
		Path3D path = FindGrindPath(collider);
		if (path?.Curve == null || path.Curve.GetBakedLength() <= 0f)
		{
			return false;
		}

		// Offset of the closest point on the rail to the board.
		Vector3 local = path.ToLocal(GlobalPosition);
		float offset = path.Curve.GetClosestOffset(local);

		// Rail tangent (world) in its natural increasing-offset direction.
		Vector3 tangent = GrindNaturalTangent(path, offset);
		Vector3 tangentH = new Vector3(tangent.X, 0f, tangent.Z);
		Vector3 travelH = new Vector3(preMoveVelocity.X, 0f, preMoveVelocity.Z);
		if (tangentH.LengthSquared() < 1e-6f || travelH.LengthSquared() < 1e-6f)
		{
			return false;
		}

		tangentH = tangentH.Normalized();
		travelH = travelH.Normalized();

		// Must be approaching roughly along the rail, not across it.
		float alignment = travelH.Dot(tangentH);
		if (Mathf.Abs(alignment) < Mathf.Cos(Mathf.DegToRad(GrindMaxAlignmentAngleDeg)))
		{
			return false;
		}

		EnterGrind(path, offset, alignment >= 0f ? 1 : -1, dt);
		return true;
	}

	private void EnterGrind(Path3D path, float offset, int dir, float dt)
	{
		_isGrinding = true;
		_grindPath = path;
		_grindOffset = offset;
		_grindDir = dir;
		_grindBalance = 0f;
		_grindBalanceVel = 0f;
		_airVelY = 0f;
		_motion.SetRolling(Mathf.Max(_motion.Speed, GrindMinSpeed), _motion.TravelYaw);
		_motion.DeckTilt = 0f;
		_lastStep = default;
		EndOllie(dt);
		ShowRiderStance(false);
	}

	/// <summary>
	/// Runs each frame while grinding. The board is pinned to the rail curve and
	/// driven along its tangent, accelerating downhill and bleeding a little
	/// friction. A balance mini-game runs in parallel: lean to counter the tilt,
	/// or bail when it exceeds the limit. Exits on jump, reaching a rail end, or
	/// losing balance.
	/// </summary>
	private void UpdateGrind(float dt)
	{
		Curve3D curve = _grindPath?.Curve;
		if (curve == null || curve.GetBakedLength() <= 0f)
		{
			ExitGrind(false);
			return;
		}

		float length = curve.GetBakedLength();
		Vector3 tangent = GrindNaturalTangent(_grindPath, _grindOffset) * _grindDir;

		// ── Speed along the rail: gravity downhill minus a little friction. ──────
		float slope = Mathf.Asin(Mathf.Clamp(-tangent.Y, -1f, 1f));
		_motion.Speed = Mathf.Max(_motion.Speed + ((gravity * Mathf.Sin(slope) - GrindFriction) * dt), GrindMinSpeed);

		// ── Balance mini-game ───────────────────────────────────────────────────
		float leanInput = Input.GetAxis("Left", "Right");
		float instability = Mathf.DegToRad(GrindBalanceInstabilityDeg);
		float noise = Mathf.DegToRad(GrindBalanceNoiseDeg);
		_grindBalanceVel += _grindBalance * instability * dt;          // tips over faster as it leans
		_grindBalanceVel += leanInput * GrindBalanceControl * dt;      // player correction
		_grindBalanceVel += (GD.Randf() * 2f - 1f) * noise * dt;       // random wobble
		_grindBalanceVel *= Mathf.Exp(-GrindBalanceDamping * dt);
		_grindBalance += _grindBalanceVel * dt;

		if (Mathf.Abs(_grindBalance) > Mathf.DegToRad(GrindBalanceLimitDeg))
		{
			BailGrind();
			return;
		}

		// ── Jump off the rail ───────────────────────────────────────────────────
		if (Input.IsActionJustPressed("Jump"))
		{
			ExitGrind(true);
			return;
		}

		// ── Advance along the rail; leaving either end ends the grind. ──────────
		_grindOffset += _motion.Speed * _grindDir * dt;
		if (_grindOffset <= 0f || _grindOffset >= length)
		{
			_grindOffset = Mathf.Clamp(_grindOffset, 0f, length);
			ExitGrind(false);
			return;
		}

		// ── Pin the board to the rail and orient it along the tangent. ──────────
		Vector3 railPoint = _grindPath.ToGlobal(curve.SampleBaked(_grindOffset));
		GlobalPosition = railPoint + Vector3.Up * GrindHeightOffset;

		_motion.SetRolling(_motion.Speed, Mathf.Atan2(tangent.X, tangent.Z));
		Velocity = new Vector3(tangent.X, tangent.Y, tangent.Z) * _motion.Speed;

		// The board lies along the rail, flat across it; the rider shows the balance.
		UpdateOrientation(ProjectOntoPlane(Vector3.Up, tangent), dt);
		_ollie.Settle(dt);
		PoseBoardAndRider(0f, _ollie.Pitch, _grindBalance, dt);
	}

	/// <summary>Leaves the rail, converting rail momentum back into the free-movement state.</summary>
	private void ExitGrind(bool jumped)
	{
		Vector3 travel = GrindNaturalTangent(_grindPath, _grindOffset) * _grindDir;
		_motion.SetRolling(_motion.Speed, Mathf.Atan2(travel.X, travel.Z));
		_airVelY = travel.Y * _motion.Speed;
		_takeoffSink = -_airVelY;
		if (jumped)
		{
			_airVelY += JumpSpeed;
			StartOllie();
		}

		_isGrinding = false;
		_grindPath = null;
		_grindBalance = 0f;
		_grindBalanceVel = 0f;
		_grindCooldown = GrindReentryCooldown;

		// MoveAndSlide does not move the board on the rail, so it still counts the rail as the floor. The
		// next step would then ride on it and cancel the jump; without the snap this one leaves it.
		Vector3 velocity = YawToDirection(_motion.TravelYaw) * _motion.Speed;
		velocity.Y = _airVelY;
		Velocity = velocity;
		float snapLength = FloorSnapLength;
		FloorSnapLength = 0f;
		MoveAndSlide();
		FloorSnapLength = snapLength;
	}

	/// <summary>Lost balance: drop grind state and fall into a crash bail.</summary>
	private void BailGrind()
	{
		_isGrinding = false;
		_grindPath = null;
		_grindBalance = 0f;
		_grindBalanceVel = 0f;
		_grindCooldown = GrindReentryCooldown;
		EnterCrash(Velocity);
	}

	/// <summary>World-space tangent of a rail curve at a baked offset, in the curve's natural direction.</summary>
	private static Vector3 GrindNaturalTangent(Path3D path, float offset)
	{
		Curve3D curve = path.Curve;
		float length = curve.GetBakedLength();
		const float eps = 0.05f;
		Vector3 a = path.ToGlobal(curve.SampleBaked(Mathf.Clamp(offset - eps, 0f, length)));
		Vector3 b = path.ToGlobal(curve.SampleBaked(Mathf.Clamp(offset + eps, 0f, length)));
		Vector3 t = b - a;
		return t.LengthSquared() > 1e-6f ? t.Normalized() : Vector3.Forward;
	}

	/// <summary>
	/// Resolves the grind <see cref="Path3D"/> for a collider, or null if the
	/// collider is not part of a grindable. Climbs to the nearest ancestor in the
	/// "Grindable" group, then resolves its rail path.
	/// </summary>
	public static Path3D FindGrindPath(GodotObject colliderObj)
	{
		if (colliderObj is not Node node)
		{
			return null;
		}

		Node grindable = node;
		while (grindable != null && !grindable.IsInGroup("Grindable"))
		{
			grindable = grindable.GetParent();
		}

		if (grindable == null)
		{
			return null;
		}

		if (grindable.HasMeta("grind_path"))
		{
			var np = grindable.GetMeta("grind_path").As<NodePath>();
			var p = grindable.GetNodeOrNull<Path3D>(np);
			if (p != null)
			{
				return p;
			}
		}

		if (grindable is Path3D self)
		{
			return self;
		}

		return FindFirstPath3D(grindable);
	}

	private static Path3D FindFirstPath3D(Node node)
	{
		foreach (Node child in node.GetChildren())
		{
			if (child is Path3D path)
			{
				return path;
			}

			Path3D nested = FindFirstPath3D(child);
			if (nested != null)
			{
				return nested;
			}
		}
		return null;
	}

	/// <summary>
	/// Puts the board and rider back at the respawn point, riding, and ends any bail: the ragdoll
	/// returns to the board.
	/// </summary>
	public void Respawn()
	{
		_ragdoll?.Deactivate();
		UseBoardColliders(false);
		foreach (NpcCar car in _carsOver)
		{
			RemoveCollisionExceptionWith(car);
		}

		_carsOver.Clear();

		var respawn = GetTree().GetNodesInGroup("Respawn")[0] as Node3D;
		GlobalTransform = new Transform3D(respawn.GlobalTransform.Basis, respawn.GlobalPosition);
		PlayerRespawned?.Invoke(this, new PlayerRespawnArgs());
		Velocity = Vector3.Zero;
		_motion.Reset(0f);
		_lastStep = default;
		_airVelY = 0f;
		_takeoffSink = 0f;
		_riderLean = 0f;
		if (_mirror != null)
		{
			_mirror.Weight = 0f;
		}

		_ollie.Reset();
		PoseBoardAndRider(0f, 0f, 0f, 0f);
		_isCrashed = false;
		_crashTimer = 0f;
		_isGrinding = false;
		_grindPath = null;
		_grindOffset = 0f;
		_grindDir = 0;
		_grindBalance = 0f;
		_grindBalanceVel = 0f;
		_grindCooldown = 0f;

		// Restore camera tracking after the bail.
		if (_camera != null)
		{
			_camera.Frozen = false;
			_camera.LookTarget = null;
			_camera.Snap();
		}

		PlayRider(RiderRideAnimation, 0f);
		_shownStance = RiderStance.Riding;
		_shownSlide = 0f;
		_cruising = false;
	}
}


/// <summary>Board velocities around the impact that started a crash bail.</summary>
public class BoardCrashedEventArgs : EventArgs
{
	public BoardCrashedEventArgs(Vector3 velocityBefore, Vector3 velocityAfter)
	{
		VelocityBefore = velocityBefore;
		VelocityAfter = velocityAfter;
	}

	/// <summary>Velocity before the impact, m/s.</summary>
	public Vector3 VelocityBefore { get; }

	/// <summary>Velocity after the impact deflected the board, m/s.</summary>
	public Vector3 VelocityAfter { get; }
}


public class WheelSuspensionSpring
{
	public float Offset;
	public float Strength = 100;
	public float Damping = 10;
	public float GetForce(float velocity) => (Offset * Strength) - (velocity * Damping);
}


public class WheelInfo
{
	public WheelInfo(Node3D wheelTransform) => WheelTransform = wheelTransform;
	public Node3D WheelTransform;
	public bool Hitting;
	public Vector3 SurfaceNormal;
	public Vector3 HitWorldLocation;
}

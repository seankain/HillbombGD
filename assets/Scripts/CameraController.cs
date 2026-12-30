using Godot;

/// <summary>
/// Chase camera. Follows <see cref="TrackedNode"/> from behind along its direction of travel,
/// pitched with the ground under it. Shows speed by a wider field of view with a closer and lower
/// camera and by a blur of the edges of the view, not by shake: it holds still at any speed. Rolls into
/// turns, and shakes from skids, landings and crashes. All smoothing is frame-rate independent.
/// </summary>
/// <remarks>
/// A target that implements <see cref="IChaseCameraTarget"/> supplies its direction of travel,
/// ground and handling state; any other node is followed along its velocity. The camera pose is
/// computed relative to the target every physics step and applied every frame after the other
/// nodes have processed, so a teleport or a world origin shift moves the camera with the target.
/// </remarks>
public partial class CameraController : Node3D
{
	[Export]
	public Node3D TrackedNode;

	/// <summary>The camera to drive; the first <see cref="Camera3D"/> below this node when unset.</summary>
	[Export]
	public Camera3D Camera;

	[ExportGroup("Framing")]
	[Export] public float Distance = 3.4f;       // m behind the target along the ground, at the base field of view
	[Export] public float Height = 1.7f;         // m above the target along the ground normal, at low speed
	[Export] public float HeightAtSpeed = 1.3f;  // m above the target at full speed
	[Export] public float LookHeight = 0.9f;     // m above the target the camera aims at
	[Export] public float LookAhead = 2.5f;      // m ahead of the target the camera aims at
	[Export] public float HeadingRate = 5f;      // 1/s, how fast the camera swings behind the direction of travel
	[Export] public float PitchRate = 3f;        // 1/s, how fast the camera follows the slope
	/// <summary>
	/// Fraction of the slope the view pitches down with, 0..1. The camera always keeps its height
	/// above the slope; less follow keeps more of the street and buildings ahead in view.
	/// </summary>
	[Export(PropertyHint.Range, "0,1,0.05")] public float SlopeLookFollow = 0.5f;

	[ExportGroup("Speed")]
	[Export] public float BaseFov = 68f;         // degrees, vertical, at low speed
	[Export] public float MaxFov = 84f;          // degrees, vertical, at full speed
	[Export] public float SpeedCueStart = 5f;    // m/s where the field of view starts to widen
	[Export] public float SpeedCueFull = 28f;    // m/s of full field of view and camera height
	[Export] public float SpeedCueRate = 3f;     // 1/s, how fast the speed cues follow the speed
	/// <summary>Moves the camera closer as the field of view widens so the rider keeps its size on screen.</summary>
	[Export] public bool DollyCompensation = true;

	[ExportGroup("Speed Blur")]
	/// <summary>Blurs the edges of the view at speed; they stay sharp when unset.</summary>
	[Export] public SpeedBlur Blur;
	[Export] public float BlurStartSpeed = 15f;  // m/s where the edges start to blur
	[Export] public float BlurFullSpeed = 35f;   // m/s of the full blur
	[Export] public float BlurRate = 6f;         // 1/s, how fast the blur follows the speed, and ends in a crash

	[ExportGroup("Turn Roll")]
	[Export] public float RollPerG = 10f;        // degrees of roll into the turn per g of side acceleration
	[Export] public float MaxRollDeg = 8f;
	[Export] public float RollRate = 4f;         // 1/s

	[ExportGroup("Shake")]
	[Export] public bool ShakeEnabled = true;
	[Export] public float TraumaDecay = 1.5f;          // trauma lost per second
	[Export] public float ImpactShakeDeg = 5f;         // degrees at full trauma
	[Export] public float ImpactShakeOffset = 0.12f;   // m at full trauma
	[Export] public float ImpactShakeFrequency = 12f;  // Hz
	[Export] public float SkidShakeDeg = 0.5f;         // degrees in a skid, but not while the rider boosts
	[Export] public float SkidShakeFullSpeed = 10f;    // m/s; skids at a lower speed shake less
	[Export] public float SkidShakeFrequency = 20f;    // Hz
	[Export] public float LandingMinSpeed = 2f;        // m/s into the ground below which landings do not shake
	[Export] public float LandingTraumaPerSpeed = 0.08f; // trauma per m/s into the ground above the minimum
	[Export] public float CrashTrauma = 0.9f;

	[ExportGroup("Crash View")]
	[Export] public float CrashLookRate = 6f;        // 1/s, how fast a frozen camera's aim follows the look target
	[Export] public float CrashFollowDistance = 7f;  // m; a frozen camera closes in on a look target farther away

	private const float TeleportDistance = 10f; // m in one frame; more is a teleport, not motion

	private readonly FastNoiseLite _noise = new FastNoiseLite();
	private IChaseCameraTarget _target;
	private bool _initialized;
	private float _heading;     // rad, smoothed direction of travel
	private float _pitch;       // rad, smoothed slope along the heading, positive downhill
	private float _speedCue;    // 0..1, smoothed
	private float _rollInputDeg; // smoothed once
	private float _rollDeg;     // smoothed twice
	private float _skidShake;   // 0..1
	private float _blur;        // 0..1, smoothed
	private float _noiseTime;
	private bool _wasGrounded = true;
	private bool _wasCrashed;
	private Vector3 _airVelocity;      // target velocity in the last airborne step
	private Vector3 _priorAirVelocity; // and the one before, from before any ground contact
	private Vector3 _lastTargetPosition;
	private Vector3 _estimatedVelocity;
	private Vector3 _forward = Vector3.Back; // along the ground in the smoothed direction of travel
	private Vector3 _offset;           // camera position minus target position
	private Basis _basis = Basis.Identity;
	private float _fov = 68f;
	private bool _wasFrozen;
	private Vector3 _frozenPosition;
	private Vector3 _frozenLook;
	private Vector3 _lastFrameTargetPosition;
	private Vector3 _lastBasePosition;

	/// <summary>
	/// When true the camera stops following its target and holds its position, still aiming at
	/// the target. Used during a crash bail so the player loses camera control for the duration
	/// of the bail before respawn.
	/// </summary>
	public bool Frozen { get; set; }

	/// <summary>
	/// While <see cref="Frozen"/>, the node the camera aims at, such as the falling rider; null aims
	/// above the tracked node. The camera closes in when it falls farther than
	/// <see cref="CrashFollowDistance"/>.
	/// </summary>
	public Node3D LookTarget { get; set; }

	/// <summary>Impact shake level, 0..1; the shake grows with its square and the level decays over time.</summary>
	public float Trauma { get; private set; }

	/// <summary>Adds impact shake, 0..1.</summary>
	public void AddTrauma(float amount)
	{
		Trauma = Mathf.Clamp(Trauma + amount, 0f, 1f);
	}

	/// <summary>Drops all smoothing on the next step, placing the camera straight behind the target.</summary>
	public void Snap()
	{
		_initialized = false;
	}

	public override void _Ready()
	{
		Camera ??= FindCamera(this);
		_target = TrackedNode as IChaseCameraTarget;
		_noise.NoiseType = FastNoiseLite.NoiseTypeEnum.Simplex;
		_noise.Frequency = 1f;
		_noise.Seed = 1;

		// Apply the pose after nodes at the default priority have processed, so that a world
		// origin shift made in _Process this frame is already in the target's position.
		ProcessPriority = 100;
	}

	public override void _PhysicsProcess(double delta)
	{
		if (TrackedNode == null || Camera == null)
		{
			return;
		}

		float dt = (float)delta;
		Vector3 position = TrackedNode.GlobalPosition;
		if (!_initialized)
		{
			Initialize(position);
		}

		Vector3 step = position - _lastTargetPosition;
		if (dt > 0f && step.Length() < TeleportDistance)
		{
			_estimatedVelocity = step / dt;
		}

		_lastTargetPosition = position;
		UpdateEvents();
		UpdateSmoothing(dt);
		ComputePose();
	}

	public override void _Process(double delta)
	{
		if (TrackedNode == null || Camera == null || !_initialized)
		{
			return;
		}

		float dt = (float)delta;
		Trauma = Mathf.Max(Trauma - (TraumaDecay * dt), 0f);
		_noiseTime += dt;

		Vector3 targetPosition = TrackedNode.GlobalPosition;
		Vector3 position;
		Basis basis;
		if (Frozen)
		{
			Vector3 aim = LookTarget != null && IsInstanceValid(LookTarget)
				? LookTarget.GlobalPosition
				: targetPosition + (Vector3.Up * LookHeight);
			if (!_wasFrozen)
			{
				_frozenPosition = _lastBasePosition;
				_frozenLook = targetPosition + (Vector3.Up * LookHeight);
			}

			// Follow a teleport or world origin shift of the target while frozen.
			Vector3 jump = targetPosition - _lastFrameTargetPosition;
			if (jump.Length() > TeleportDistance)
			{
				_frozenPosition += jump;
				_frozenLook += jump;
			}

			_frozenLook += (aim - _frozenLook) * Blend(CrashLookRate, dt);

			// Close in on a target that ends up far away, along the line of sight.
			Vector3 away = _frozenPosition - _frozenLook;
			float distance = away.Length();
			if (distance > CrashFollowDistance)
			{
				float closer = CrashFollowDistance + ((distance - CrashFollowDistance) * (1f - Blend(CrashLookRate, dt)));
				_frozenPosition = _frozenLook + (away / distance * closer);
			}

			position = _frozenPosition;
			Vector3 look = _frozenLook - position;
			basis = look.LengthSquared() > 1e-4f ? Basis.LookingAt(look, Vector3.Up) : _basis;
		}
		else
		{
			position = targetPosition + _offset;
			basis = _basis;
		}

		_wasFrozen = Frozen;
		_lastFrameTargetPosition = targetPosition;
		_lastBasePosition = position;

		if (ShakeEnabled)
		{
			ApplyShake(ref basis, ref position);
		}

		Camera.GlobalTransform = new Transform3D(basis, position);
		Camera.Fov = _fov;
		ApplyBlur(targetPosition);
	}

	private void Initialize(Vector3 position)
	{
		_lastTargetPosition = position;
		_lastFrameTargetPosition = position;
		_estimatedVelocity = Vector3.Zero;
		_heading = TargetHeading(0f);
		_pitch = TargetPitch(0f);
		_speedCue = SpeedCue(TargetSpeed());
		_blur = TargetBlur(TargetSpeed());
		_rollInputDeg = 0f;
		_rollDeg = 0f;
		_wasGrounded = _target?.Grounded ?? true;
		_wasCrashed = _target?.IsCrashed ?? false;
		_airVelocity = Vector3.Zero;
		_priorAirVelocity = Vector3.Zero;
		_initialized = true;
	}

	/// <summary>Landing and crash shake, from changes in the target's state.</summary>
	private void UpdateEvents()
	{
		if (_target == null)
		{
			return;
		}

		bool grounded = _target.Grounded;
		if (grounded && !_wasGrounded)
		{
			// The last airborne step may already include the ground contact; take the larger impact.
			Vector3 normal = _target.CurrentSurfaceNormal;
			float impact = Mathf.Max(-_airVelocity.Dot(normal), -_priorAirVelocity.Dot(normal));
			if (impact > LandingMinSpeed)
			{
				AddTrauma(LandingTraumaPerSpeed * (impact - LandingMinSpeed));
			}
		}

		if (!grounded)
		{
			_priorAirVelocity = _airVelocity;
			_airVelocity = _target.Velocity;
		}

		_wasGrounded = grounded;

		bool crashed = _target.IsCrashed;
		if (crashed && !_wasCrashed)
		{
			AddTrauma(CrashTrauma);
		}

		_wasCrashed = crashed;
	}

	private void UpdateSmoothing(float dt)
	{
		float speed = TargetSpeed();
		_heading = WrapAngle(_heading + (WrapAngle(TargetHeading(_heading) - _heading) * Blend(HeadingRate, dt)));
		_pitch += (TargetPitch(_pitch) - _pitch) * Blend(PitchRate, dt);
		_speedCue += (SpeedCue(speed) - _speedCue) * Blend(SpeedCueRate, dt);
		_blur += (TargetBlur(speed) - _blur) * Blend(BlurRate, dt);

		float lateral = _target?.LateralAcceleration ?? 0f;
		float rollTarget = Mathf.Clamp(RollPerG * lateral / 9.8f, -MaxRollDeg, MaxRollDeg);

		// In two stages: the side acceleration jumps whenever the wheels start to skid or grip again.
		float rollBlend = Blend(2f * RollRate, dt);
		_rollInputDeg += (rollTarget - _rollInputDeg) * rollBlend;
		_rollDeg += (_rollInputDeg - _rollDeg) * rollBlend;

		// Not while the rider boosts: at that speed the view is the hardest to read.
		bool shakes = _target != null && _target.IsSkidding && _target.Grounded && !_target.IsBoosting && !_target.IsCrashed;
		_skidShake = shakes ? Mathf.Clamp(speed / Mathf.Max(SkidShakeFullSpeed, 0.1f), 0f, 1f) : 0f;
	}

	/// <summary>Camera offset and orientation behind the target for the smoothed heading, slope and speed.</summary>
	private void ComputePose()
	{
		_fov = Mathf.Lerp(BaseFov, MaxFov, _speedCue);

		var flat = new Vector3(Mathf.Sin(_heading), 0f, Mathf.Cos(_heading));
		float cosPitch = Mathf.Cos(_pitch);
		float sinPitch = Mathf.Sin(_pitch);
		Vector3 forward = (flat * cosPitch) + (Vector3.Down * sinPitch); // along the ground
		_forward = forward;
		Vector3 up = (flat * sinPitch) + (Vector3.Up * cosPitch);        // ground normal in the heading plane

		float distance = Distance;
		if (DollyCompensation)
		{
			distance *= Mathf.Tan(Mathf.DegToRad(BaseFov) * 0.5f) / Mathf.Tan(Mathf.DegToRad(_fov) * 0.5f);
		}

		float height = Mathf.Lerp(Height, HeightAtSpeed, _speedCue);
		_offset = (-forward * distance) + (up * height);
		Vector3 aim = (forward * LookAhead) + (up * LookHeight);

		var basis = Basis.LookingAt(aim - _offset, Vector3.Up);

		// Raise the view by the part of the slope it does not follow (about the camera's right axis).
		basis *= new Basis(Vector3.Right, (1f - Mathf.Clamp(SlopeLookFollow, 0f, 1f)) * _pitch);

		// Vector3.Forward is the camera's view axis; a positive angle rolls the view to the right.
		_basis = basis * new Basis(Vector3.Forward, Mathf.DegToRad(_rollDeg));
	}

	private void ApplyShake(ref Basis basis, ref Vector3 position)
	{
		float impact = Trauma * Trauma;
		if (impact <= 0f && _skidShake <= 0f)
		{
			return;
		}

		float impactTime = _noiseTime * ImpactShakeFrequency;
		float skidTime = _noiseTime * SkidShakeFrequency;
		float impactAngle = Mathf.DegToRad(ImpactShakeDeg) * impact;
		float skidAngle = Mathf.DegToRad(SkidShakeDeg) * _skidShake;

		var angles = new Vector3(
			(impactAngle * Noise(impactTime, 0)) + (skidAngle * Noise(skidTime, 3)),
			(impactAngle * Noise(impactTime, 1)) + (skidAngle * Noise(skidTime, 4)),
			(impactAngle * Noise(impactTime, 2)) + (skidAngle * Noise(skidTime, 5)));
		var offset = new Vector3(Noise(impactTime, 6), Noise(impactTime, 7), 0f) * (ImpactShakeOffset * impact);

		position += basis * offset;
		basis *= Basis.FromEuler(angles);
	}

	/// <summary>Blurs the view, but not around the target and the way ahead of it.</summary>
	private void ApplyBlur(Vector3 targetPosition)
	{
		if (Blur == null)
		{
			return;
		}

		Blur.Strength = _blur;

		// A frozen camera turns away from the path; the blur ends around the last places on the screen.
		if (!Frozen)
		{
			// All points in one direction from the camera are at the same place on the screen.
			Blur.SetFocus(OnScreen(Camera.GlobalPosition + _forward), OnScreen(targetPosition));
		}
	}

	/// <summary>Where a point in front of the camera is on the screen, 0..1 from the top left corner.</summary>
	private Vector2 OnScreen(Vector3 point)
	{
		return Camera.UnprojectPosition(point) / Camera.GetViewport().GetVisibleRect().Size;
	}

	private float TargetSpeed()
	{
		return _target?.Speed ?? _estimatedVelocity.Length();
	}

	private float TargetHeading(float current)
	{
		if (_target != null)
		{
			return _target.TravelYaw;
		}

		Vector3 v = _estimatedVelocity;
		return (v.X * v.X) + (v.Z * v.Z) > 0.25f ? Mathf.Atan2(v.X, v.Z) : current;
	}

	/// <summary>Slope along the camera heading, positive downhill; held while the target is in the air.</summary>
	private float TargetPitch(float current)
	{
		if (_target != null)
		{
			if (!_target.Grounded)
			{
				return current;
			}

			var flat = new Vector3(Mathf.Sin(_heading), 0f, Mathf.Cos(_heading));
			Vector3 normal = _target.CurrentSurfaceNormal;
			Vector3 along = flat - (flat.Dot(normal) * normal);
			return along.LengthSquared() > 1e-6f ? Mathf.Asin(Mathf.Clamp(-along.Normalized().Y, -1f, 1f)) : current;
		}

		Vector3 v = _estimatedVelocity;
		float horizontal = Mathf.Sqrt((v.X * v.X) + (v.Z * v.Z));
		return v.Length() > 1f ? Mathf.Atan2(-v.Y, horizontal) : current;
	}

	private float SpeedCue(float speed)
	{
		return SmoothStep(SpeedCueStart, SpeedCueFull, speed);
	}

	private float TargetBlur(float speed)
	{
		return Frozen || _target?.IsCrashed == true ? 0f : SmoothStep(BlurStartSpeed, BlurFullSpeed, speed);
	}

	private float Noise(float time, int channel)
	{
		return _noise.GetNoise2D(time, channel * 31.7f);
	}

	/// <summary>Fraction of the remaining distance an exponential follow at <paramref name="rate"/> covers in <paramref name="dt"/>.</summary>
	private static float Blend(float rate, float dt)
	{
		return 1f - Mathf.Exp(-rate * dt);
	}

	private static float SmoothStep(float from, float to, float value)
	{
		if (to <= from)
		{
			return value >= to ? 1f : 0f;
		}

		float t = Mathf.Clamp((value - from) / (to - from), 0f, 1f);
		return t * t * (3f - (2f * t));
	}

	private static float WrapAngle(float angle)
	{
		float wrapped = Mathf.PosMod(angle + Mathf.Pi, Mathf.Tau) - Mathf.Pi;
		return wrapped;
	}

	private static Camera3D FindCamera(Node node)
	{
		foreach (Node child in node.GetChildren())
		{
			if (child is Camera3D camera)
			{
				return camera;
			}

			Camera3D nested = FindCamera(child);
			if (nested != null)
			{
				return nested;
			}
		}

		return null;
	}
}

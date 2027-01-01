using Godot;
using System;
using System.Linq;
using HillBomb3d.Pedestrians;
using HillBomb3d.Rider;

/// <summary>What a pedestrian is doing. See docs/pedestrians.md.</summary>
public enum PedestrianState
{
	/// <summary>Walks to the destination.</summary>
	Walking,

	/// <summary>Stands at the kerb until the light holds back the cars.</summary>
	WaitingToCross,

	/// <summary>Walks over a crosswalk, fast enough to be across before the cars get green.</summary>
	Crossing,

	/// <summary>Dashes out of the way of the skateboarder and stands until that one has passed.</summary>
	Panicking,

	/// <summary>Lies on the ground as a ragdoll until the spawner takes the pedestrian back.</summary>
	KnockedDown
}

public partial class MobileNpc : CharacterBody3D, IObstacleType
{
	public event EventHandler OnReachedExit;
	[Export]
	public float Speed = 1.0f;
	public const float JumpVelocity = 4.5f;
	[Export]
	public NavigationAgent3D navigationAgent;
	[Export]
	public AnimationPlayer animationPlayer;

	[Export]
	public CollisionShape3D agentCollisionShape;

	[Export]
	public PhysicalBoneSimulator3D boneSimulator;

	/// <summary>The skinned mesh, with a material of pedestrian_paint.gdshader.</summary>
	[Export]
	public MeshInstance3D Body;

	/// <summary>
	/// Distance above a navigation point at which the downward ground probe
	/// starts. Navigation mesh points sit above the walkable collision
	/// geometry, so spawn points and destinations are projected onto the
	/// ground before use.
	/// </summary>
	[Export]
	public float GroundProbeHeight = 0.5f;

	/// <summary>Distance below a navigation point the ground probe searches.</summary>
	[Export]
	public float GroundProbeDepth = 2.0f;

	/// <summary>
	/// Tallest ledge, such as a curb, the NPC steps up onto while walking.
	/// </summary>
	[Export]
	public float MaxStepHeight = 0.45f;

	/// <summary>
	/// Shortest and longest warning at which a pedestrian notices the skateboarder, s before that one
	/// is there. Each pedestrian draws a time of its own between them.
	/// </summary>
	[Export]
	public Vector2 AlarmTimeRange = new(0.8f, 1.8f);

	/// <summary>Time between the skateboarder's passing and the pedestrian's walking on, s.</summary>
	[Export]
	public float CalmDownTime = 1.5f;

	/// <summary>Running speed at which the feet of the clip "PanicRun" do not slide, m/s.</summary>
	[Export]
	public float RunClipSpeed = 3.7f;

	/// <summary>Mass of the pedestrian, kg. The bodies of the ragdoll share it equally.</summary>
	[Export]
	public float Mass = 70.0f;

	/// <summary>
	/// A car or a loose body knocks the pedestrian down if the hit gives a pedestrian who stands still
	/// at least this speed, m/s. The skateboarder does so at any speed.
	/// </summary>
	[Export]
	public float MinKnockdownSpeed = 0.6f;

	// Horizontal distance to the next path point below which the NPC stops
	// steering, so it neither jitters nor spins on the spot.
	private const float MinSteeringDistance = 0.05f;

	// Forward distance tested when stepping up. It must be long enough for the
	// rounded base of the capsule to land on top of the ledge, not its edge.
	private const float StepForwardDistance = 0.2f;

	// Smallest rise above the floor plane that counts as a step.
	private const float MinStepHeight = 0.01f;

	// Upper bound on bodies skipped by the ground probe (other NPCs, vehicles,
	// the player) before it gives up and keeps the original point.
	private const int MaxGroundProbeHits = 4;

	// Range of the distance at which a pedestrian stops in front of the kerb.
	private const float MinKerbDistance = 0.3f;
	private const float MaxKerbDistance = 1.2f;

	// A panicking pedestrian does not calm down while the skateboarder comes closer than this, and
	// watches for longer than it takes to be alarmed.
	private const float WatchDistance = 4.0f;
	private const float WatchTime = 1.0f;

	// Time between two decisions where to dash to.
	private const float DashPlanInterval = 0.25f;

	// Steps in which the free space beside a pedestrian is measured, and how far a point may be from
	// the navigation mesh to count as on it.
	private const float RoomStep = 0.5f;
	private const float MaxRoom = Dodge.SafeDistance + Approach.DangerDistance;
	private const float RoomTolerance = 0.3f;

	// Turning speed, rad/s.
	private const float TurnSpeed = 12.0f;

	// Below the first speed a pedestrian is shown standing, above the second one running.
	private const float StandingSpeed = 0.1f;
	private const float RunningSpeed = 3.0f;
	private const float AnimationBlendTime = 0.2f;

	// Bodies touching the pedestrian that the physics engine reports for each step.
	private const int MaxContacts = 8;

	private Node3D _player;
	private Crosswalk _crosswalk;
	private Vector3 _wayAcross;
	private bool _isOnRoad;
	private float _kerbDistance = MinKerbDistance;
	private float _alarmTime = 1.0f;
	private float _calmDownLeft;
	private float _dashPlanLeft;
	private Vector3 _refuge;
	private string _clip = "";
	private PhysicalBone3D[] _bones = [];
	private bool _ignoresCars;

	// Reused by every step-up test so no collision object is allocated per
	// physics frame.
	private readonly KinematicCollision3D _stepCollision = new();

    public ObstacleType ObstacleType => ObstacleType.Human;

	public PedestrianState State { get; private set; } = PedestrianState.Walking;

	/// <summary>The crosswalks on the way, at which the pedestrian waits for the lights.</summary>
	public Crosswalk[] Crosswalks { get; set; } = [];

    public override void _Ready()
    {
		// Destinations are assigned by the HumanNpcSpawner, which picks random
		// points on the chunk's navigation meshes.
		navigationAgent.MaxSpeed = Speed;
		// NavigationFinished is emitted after the agent clears its submitted
		// target. A destination set from TargetReached is discarded by that
		// step, which left NPCs standing still after their first trip.
		navigationAgent.NavigationFinished += HandleNavigationFinished;

		// The physics engine does not tell a character about the bodies that run into it by itself.
		PhysicsServer3D.BodySetMaxContactsReported(GetRid(), MaxContacts);
		_bones = boneSimulator.GetChildren().OfType<PhysicalBone3D>().ToArray();
		foreach (PhysicalBone3D bone in _bones)
		{
			bone.Mass = Mass / _bones.Length;
		}

		PlayClip("WalkPhone");
    }

	/// <summary>Gives the pedestrian's skin, hair, eyes and clothes their colours.</summary>
	public void Paint(PedestrianColors colors)
	{
		// The instance parameters of pedestrian_paint.gdshader.
		Body.SetInstanceShaderParameter("skin", colors.Skin);
		Body.SetInstanceShaderParameter("hair", colors.Hair);
		Body.SetInstanceShaderParameter("eyes", colors.Eyes);
		Body.SetInstanceShaderParameter("top", colors.Top);
		Body.SetInstanceShaderParameter("shirt", colors.Shirt);
		Body.SetInstanceShaderParameter("trousers", colors.Trousers);
		Body.SetInstanceShaderParameter("shoes", colors.Shoes);
	}

	/// <summary>Activates a pooled NPC at the given spot with the given speed.</summary>
	public void Activate(Vector3 spawnPosition, float speed)
	{
		Speed = speed;
		navigationAgent.MaxSpeed = speed;
		GlobalPosition = FindGroundBelow(spawnPosition);
		Velocity = Vector3.Zero;
		Enable();
		if (State == PedestrianState.KnockedDown)
		{
			Unragdoll();
		}

		State = PedestrianState.Walking;
		_kerbDistance = (float)GD.RandRange(MinKerbDistance, MaxKerbDistance);
		_alarmTime = (float)GD.RandRange(AlarmTimeRange.X, AlarmTimeRange.Y);
		PlayClip("WalkPhone");
	}

	/// <summary>Sets the NPC's navigation destination in world space.</summary>
	public void SetDestination(Vector3 worldPosition)
	{
		// The agent compares the target with the NPC's feet, so the target is
		// moved from the navigation mesh down to the ground.
		navigationAgent.TargetPosition = FindGroundBelow(worldPosition);
	}

	public void Enable()
	{
		Visible = true;
		ProcessMode = ProcessModeEnum.Inherit;
		SetProcess(true);
		SetPhysicsProcess(true);
		if (agentCollisionShape != null)
			agentCollisionShape.Disabled = false;
	}

	public void Disable()
	{
		Velocity = Vector3.Zero;
		Visible = false;
		SetProcess(false);
		SetPhysicsProcess(false);
		ProcessMode = ProcessModeEnum.Disabled;
		if (agentCollisionShape != null)
			agentCollisionShape.Disabled = true;
	}

    private void HandleNavigationFinished()
    {
		OnReachedExit?.Invoke(this,new());
    }

	/// <summary>
	/// Projects <paramref name="point"/> straight down onto the static level
	/// geometry beneath it. Returns <paramref name="point"/> unchanged when no
	/// ground is found within the probe range.
	/// </summary>
	private Vector3 FindGroundBelow(Vector3 point)
	{
		PhysicsDirectSpaceState3D spaceState = GetWorld3D().DirectSpaceState;
		var exclude = new Godot.Collections.Array<Rid> { GetRid() };
		Vector3 from = point + (Vector3.Up * GroundProbeHeight);
		Vector3 to = point + (Vector3.Down * GroundProbeDepth);

		for (int i = 0; i < MaxGroundProbeHits; i++)
		{
			using var query = PhysicsRayQueryParameters3D.Create(from, to, CollisionMask, exclude);
			Godot.Collections.Dictionary hit = spaceState.IntersectRay(query);
			if (hit.Count == 0)
			{
				break;
			}

			// Stand only on level geometry, never on other pedestrians,
			// vehicles or the player.
			GodotObject collider = hit["collider"].AsGodotObject();
			if (collider is PhysicsBody3D and not StaticBody3D)
			{
				exclude.Add(hit["rid"].AsRid());
				continue;
			}

			return hit["position"].AsVector3();
		}

		return point;
	}

	/// <summary>
	/// The navigation mesh floats above the walkable collision geometry by a
	/// varying amount (about 0.5 m on sidewalks, more where it spans a lower
	/// street). Passing the local amount to the agent as its path height
	/// offset makes its waypoint checks compare waypoints at ground level with
	/// the NPC's feet.
	/// </summary>
	private void UpdatePathHeightOffset()
	{
		Rid map = navigationAgent.GetNavigationMap();
		if (!map.IsValid || NavigationServer3D.MapGetIterationId(map) == 0)
		{
			return;
		}

		Vector3 closest = NavigationServer3D.MapGetClosestPoint(map, GlobalPosition);
		navigationAgent.PathHeightOffset = closest.Y - GlobalPosition.Y;
	}

	/// <summary>
	/// Lifts the NPC onto a ledge no taller than <see cref="MaxStepHeight"/>,
	/// such as a curb, when it blocks <paramref name="horizontalMotion"/>.
	/// </summary>
	private void TryStepUp(Vector3 horizontalMotion)
	{
		if (horizontalMotion.LengthSquared() < Mathf.Epsilon)
		{
			return;
		}

		KinematicCollision3D collision = _stepCollision;
		Transform3D start = GlobalTransform;

		// Probe along the floor plane. A horizontal probe on a slope hits the
		// slope itself first, which hides any ledge behind it.
		Vector3 motion = horizontalMotion.Slide(GetFloorNormal());

		// Only a wall-like obstacle ahead can be a step; walkable slopes are
		// handled by MoveAndSlide.
		if (!TestMove(start, motion, collision) || collision.GetAngle(0, UpDirection) <= FloorMaxAngle)
		{
			return;
		}

		Vector3 rise = UpDirection * MaxStepHeight;
		Transform3D raised = start;
		raised.Origin += TestMove(start, rise, collision) ? collision.GetTravel() : rise;

		Vector3 forward = motion.Normalized() * Mathf.Max(motion.Length(), StepForwardDistance);
		if (TestMove(raised, forward, collision))
		{
			// Still blocked at full step height: a wall, not a step.
			return;
		}

		Transform3D advanced = raised;
		advanced.Origin += forward;

		// Drop back by the height risen. Landing on walkable ground above the
		// point the floor plane leads to means there is a step to stand on.
		if (!TestMove(advanced, start.Origin - raised.Origin, collision) || collision.GetAngle(0, UpDirection) > FloorMaxAngle)
		{
			return;
		}

		Vector3 landed = advanced.Origin + collision.GetTravel();
		if ((landed - (start.Origin + forward)).Dot(UpDirection) < MinStepHeight)
		{
			return;
		}

		GlobalPosition = landed;
	}

	public override void _PhysicsProcess(double delta)
	{
		if (IsStruckByLooseBody(out Strike strike))
		{
			KnockDown(strike);
			return;
		}

		float dt = (float)delta;
		UpdatePathHeightOffset();

		Approach approach = ObservePlayer();
		if (State != PedestrianState.Panicking && approach.PassesWithin(Approach.DangerDistance, _alarmTime))
		{
			StartPanic();
		}

		Vector3 motion = State switch
		{
			PedestrianState.WaitingToCross => WaitToCross(dt),
			PedestrianState.Crossing => Cross(dt),
			PedestrianState.Panicking => Panic(approach, dt),
			_ => Walk(dt),
		};

		// Vertical motion belongs to physics: gravity pulls the body onto the
		// sidewalk collision and floor snapping keeps it there on slopes. The
		// navigation mesh floats above the walkable geometry, so only the
		// horizontal component of the path is used for steering.
		Vector3 velocity = new(motion.X, Velocity.Y, motion.Z);
		if (!IsOnFloor())
		{
			velocity += GetGravity() * dt;
		}

		Velocity = velocity;
		if (IsOnFloor())
		{
			TryStepUp(motion * dt);
		}

		MoveAndSlide();
		Animate(motion.Length());
		if (IsStruckWhileMoving(out strike))
		{
			KnockDown(strike);
		}
	}

	/// <summary>
	/// Knocks the pedestrian down with the force of <paramref name="strike"/>: the ragdoll starts in
	/// the pose shown and is thrown away from the striker. Does nothing to one who is down already.
	/// </summary>
	public void KnockDown(Strike strike)
	{
		if (State == PedestrianState.KnockedDown)
		{
			return;
		}

		Vector3 before = Velocity;
		IgnoreCars();
		Ragdoll();

		System.Numerics.Vector3[] positions = _bones.Select(bone => bone.GlobalPosition.ToNumerics()).ToArray();
		float[] masses = _bones.Select(bone => bone.Mass).ToArray();
		var velocities = new System.Numerics.Vector3[_bones.Length];
		Vector3 angular = strike.Launch(positions, masses, before.ToNumerics(), velocities).ToGodot();
		for (int i = 0; i < _bones.Length; i++)
		{
			_bones[i].LinearVelocity = velocities[i].ToGodot();
			_bones[i].AngularVelocity = angular;
		}
	}

	/// <summary>
	/// Lets cars drive over the ragdoll. Nothing slows a car down, so it would push the ragdoll along
	/// to the end of its route. The cars are pooled, so once is enough.
	/// </summary>
	private void IgnoreCars()
	{
		if (_ignoresCars)
		{
			return;
		}

		_ignoresCars = true;
		foreach (NpcCar car in GetTree().GetNodesInGroup("MovableObstacles").OfType<NpcCar>())
		{
			foreach (PhysicalBone3D bone in _bones)
			{
				bone.AddCollisionExceptionWith(car);
			}
		}
	}

	/// <summary>
	/// Whether a body that the physics engine moves, such as a recycling bin or the ragdoll of the
	/// rider, has run into the pedestrian in the last physics step.
	/// </summary>
	private bool IsStruckByLooseBody(out Strike strike)
	{
		strike = default;
		PhysicsDirectBodyState3D state = PhysicsServer3D.BodyGetDirectState(GetRid());
		for (int i = 0; i < state.GetContactCount(); i++)
		{
			// The velocity is that before the contact: the body has bounced off since.
			strike = new Strike(
				state.GetContactColliderPosition(i).ToNumerics(), state.GetContactLocalNormal(i).ToNumerics(),
				state.GetContactColliderVelocityAtPosition(i).ToNumerics(), GetStrikeMass(state.GetContactColliderObject(i)));
			if (strike.Shove(Mass) >= MinKnockdownSpeed)
			{
				return true;
			}
		}

		return false;
	}

	/// <summary>
	/// Whether <see cref="CharacterBody3D.MoveAndSlide"/> has met the skateboarder, or something that
	/// runs into the pedestrian, such as a car.
	/// </summary>
	private bool IsStruckWhileMoving(out Strike strike)
	{
		strike = default;
		for (int i = 0; i < GetSlideCollisionCount(); i++)
		{
			// Disposed at once: grounded NPCs report a floor collision every
			// physics frame, and undisposed wrappers accumulate until exit.
			using KinematicCollision3D collision = GetSlideCollision(i);
			for (int j = 0; j < collision.GetCollisionCount(); j++)
			{
				GodotObject collider = collision.GetCollider(j);
				var board = collider as BoardController;
				strike = new Strike(
					collision.GetPosition(j).ToNumerics(), collision.GetNormal(j).ToNumerics(),
					(board?.Velocity ?? collision.GetColliderVelocity(j)).ToNumerics(), GetStrikeMass(collider));
				if (board is { IsCrashed: false } || strike.Shove(Mass) >= MinKnockdownSpeed)
				{
					return true;
				}
			}
		}

		return false;
	}

	/// <summary>Mass with which a body hits the pedestrian, kg. One that moves by itself, such as a car, does not give way.</summary>
	private static float GetStrikeMass(GodotObject striker)
	{
		return striker switch
		{
			BoardController board => board.StrikeMass,
			RigidBody3D body => body.Mass,
			PhysicalBone3D bone => bone.Mass,
			_ => float.PositiveInfinity,
		};
	}

	// The methods of the states return the horizontal velocity for the physics step.

	private Vector3 Walk(float dt)
	{
		Vector3 direction = GetPathDirection();
		foreach (Crosswalk crosswalk in Crosswalks)
		{
			// Already on the road: the skateboarder interrupted the crossing.
			bool isOnRoad = crosswalk.IsOnRoad(GlobalPosition);
			if (isOnRoad || crosswalk.IsOnRoad(GlobalPosition + (direction * _kerbDistance)))
			{
				_crosswalk = crosswalk;
				_wayAcross = crosswalk.GetWayAcross(direction);
				_isOnRoad = isOnRoad;
				State = isOnRoad ? PedestrianState.Crossing : PedestrianState.WaitingToCross;
				return isOnRoad ? Cross(dt) : WaitToCross(dt);
			}
		}

		Face(direction, dt);
		return direction * Speed;
	}

	private Vector3 WaitToCross(float dt)
	{
		if (_crosswalk.CanStart(GlobalPosition, _wayAcross))
		{
			_isOnRoad = false;
			State = PedestrianState.Crossing;
			return Cross(dt);
		}

		Face(_wayAcross, dt);
		return Vector3.Zero;
	}

	private Vector3 Cross(float dt)
	{
		bool isOnRoad = _crosswalk.IsOnRoad(GlobalPosition);
		if (_isOnRoad && !isOnRoad)
		{
			State = PedestrianState.Walking;
			return Walk(dt);
		}

		_isOnRoad = isOnRoad;
		Vector3 direction = GetPathDirection();
		_wayAcross = _crosswalk.GetWayAcross(direction);
		float distance = _crosswalk.GetDistanceToFarKerb(GlobalPosition, _wayAcross);
		float pace = CrossingPace.Choose(distance, _crosswalk.RedTimeLeft, Speed, Dodge.Speed);
		Face(direction, dt);
		return direction * pace;
	}

	private void StartPanic()
	{
		State = PedestrianState.Panicking;
		_calmDownLeft = CalmDownTime;
		_dashPlanLeft = 0f;
		_refuge = GlobalPosition;
	}

	private Vector3 Panic(Approach approach, float dt)
	{
		_calmDownLeft -= dt;
		if (approach.PassesWithin(WatchDistance, _alarmTime + WatchTime))
		{
			_calmDownLeft = CalmDownTime;
		}

		if (_calmDownLeft <= 0f)
		{
			// Plans the path anew: the dash has led away from the old one.
			navigationAgent.TargetPosition = navigationAgent.TargetPosition;
			State = PedestrianState.Walking;
			return Walk(dt);
		}

		_dashPlanLeft -= dt;
		if (_dashPlanLeft <= 0f && approach.PassesWithin(Approach.DangerDistance, _alarmTime + WatchTime))
		{
			_dashPlanLeft = DashPlanInterval;
			Vector3 right = new(approach.Right.X, 0f, approach.Right.Y);
			_refuge = GlobalPosition + (right * Dodge.Choose(approach, MeasureRoom(right), MeasureRoom(-right)));
		}

		Vector3 toRefuge = (_refuge - GlobalPosition) with { Y = 0f };
		Vector3 current = Velocity with { Y = 0f };
		float distance = toRefuge.Length();
		if (distance < MinSteeringDistance)
		{
			Face((_player.GlobalPosition - GlobalPosition) with { Y = 0f }, dt);
			return current.MoveToward(Vector3.Zero, Dodge.Acceleration * dt);
		}

		Vector3 direction = toRefuge / distance;
		float speed = Mathf.Min(Dodge.Speed, Mathf.Sqrt(2f * Dodge.Acceleration * distance));
		Face(direction, dt);
		return current.MoveToward(direction * speed, Dodge.Acceleration * dt);
	}

	/// <summary>How the player is about to pass; far away if there is no player.</summary>
	private Approach ObservePlayer()
	{
		if (!IsInstanceValid(_player))
		{
			_player = GetTree().GetFirstNodeInGroup("Player") as Node3D;
		}

		if (_player is not CharacterBody3D player)
		{
			return default;
		}

		return Approach.Of(ToPlan(player.GlobalPosition), ToPlan(player.Velocity), ToPlan(GlobalPosition));
	}

	/// <summary>
	/// How far the pedestrian can run in a straight line, m: up to an obstacle, the edge of the
	/// sidewalk or a road that the pedestrian is not on.
	/// </summary>
	private float MeasureRoom(Vector3 direction)
	{
		Rid map = navigationAgent.GetNavigationMap();
		float room = 0f;
		while (room < MaxRoom)
		{
			Vector3 point = GlobalPosition + (direction * (room + RoomStep));
			Vector3 onMesh = NavigationServer3D.MapGetClosestPoint(map, point + (Vector3.Up * navigationAgent.PathHeightOffset));
			if (ToPlan(onMesh - point).Length() > RoomTolerance || IsOnOtherRoad(point))
			{
				break;
			}

			room += RoomStep;
		}

		return room;
	}

	private bool IsOnOtherRoad(Vector3 point)
	{
		foreach (Crosswalk crosswalk in Crosswalks)
		{
			if (crosswalk.IsOnRoad(point) && !crosswalk.IsOnRoad(GlobalPosition))
			{
				return true;
			}
		}

		return false;
	}

	/// <summary>Horizontal direction to the next point of the path; zero when the NPC has arrived there.</summary>
	private Vector3 GetPathDirection()
	{
		Vector3 toNextPoint = (navigationAgent.GetNextPathPosition() - GlobalPosition) with { Y = 0f };
		return (toNextPoint.Length() > MinSteeringDistance) ? toNextPoint.Normalized() : Vector3.Zero;
	}

	/// <summary>
	/// Turns toward a horizontal direction while staying upright, so the feet stay level with the
	/// ground.
	/// </summary>
	private void Face(Vector3 direction, float dt)
	{
		if (direction.LengthSquared() < Mathf.Epsilon)
		{
			return;
		}

		float yaw = Mathf.RotateToward(GlobalRotation.Y, Mathf.Atan2(-direction.X, -direction.Z), TurnSpeed * dt);
		GlobalRotation = new Vector3(0f, yaw, 0f);
	}

	private void Animate(float speed)
	{
		bool isStanding = speed < StandingSpeed;
		string clip;
		float clipSpeed = 1f;
		if (speed > RunningSpeed || (State == PedestrianState.Panicking && !isStanding))
		{
			clip = "PanicRun";
			clipSpeed = speed / RunClipSpeed;
		}
		else if (isStanding)
		{
			clip = (State == PedestrianState.Panicking) ? "PanicStand" : "StandPhone";
		}
		else
		{
			// Faster steps than usual on a crosswalk where time is short.
			clip = "WalkPhone";
			clipSpeed = speed / Speed;
		}

		animationPlayer.SpeedScale = clipSpeed;
		PlayClip(clip);
	}

	private void PlayClip(string clip)
	{
		if (_clip != clip)
		{
			_clip = clip;
			animationPlayer.Play(clip, AnimationBlendTime);
		}
	}

	private static System.Numerics.Vector2 ToPlan(Vector3 vector)
	{
		return new System.Numerics.Vector2(vector.X, vector.Z);
	}

	public void Ragdoll()
    {
		State = PedestrianState.KnockedDown;
		navigationAgent.SetProcess(false);
		this.SetProcess(false);
		this.SetPhysicsProcess(false);
		navigationAgent.SetPhysicsProcess(false);
        this.animationPlayer.Active = false;
		this.animationPlayer.SetProcess(false);
		boneSimulator.Active = true;
		boneSimulator.PhysicalBonesStartSimulation();
		agentCollisionShape.Disabled = true;

    }

	public void Unragdoll()
	{	
		boneSimulator.PhysicalBonesStopSimulation();
		boneSimulator.Active = false;
		agentCollisionShape.Disabled = false;
		this.SetProcess(true);
		this.SetPhysicsProcess(true);
		navigationAgent.SetPhysicsProcess(true);
        navigationAgent.SetProcess(true);
		this.animationPlayer.Active = true;
		this.animationPlayer.SetProcess(true);

	}
}

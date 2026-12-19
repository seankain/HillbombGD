using Godot;
using System;
public enum NpcNavigationState
{
    Entering,
	Leaving,
	Evading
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

	// Reused by every step-up test so no collision object is allocated per
	// physics frame.
	private readonly KinematicCollision3D _stepCollision = new();

    public ObstacleType ObstacleType => ObstacleType.Human;


    public override void _Ready()
    {
		// Destinations are assigned by the HumanNpcSpawner, which picks random
		// points on the chunk's navigation meshes.
		navigationAgent.MaxSpeed = Speed;
		// NavigationFinished is emitted after the agent clears its submitted
		// target. A destination set from TargetReached is discarded by that
		// step, which left NPCs standing still after their first trip.
		navigationAgent.NavigationFinished += HandleNavigationFinished;
		animationPlayer.Play("WalkPhone");
    }

	/// <summary>Activates a pooled NPC at the given spot with the given speed.</summary>
	public void Activate(Vector3 spawnPosition, float speed)
	{
		Speed = speed;
		navigationAgent.MaxSpeed = speed;
		GlobalPosition = FindGroundBelow(spawnPosition);
		Velocity = Vector3.Zero;
		Enable();
		animationPlayer.Play("WalkPhone");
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

    public override void _Process(double delta)
    {
        
    }

	public override void _PhysicsProcess(double delta)
	{
		Vector3 velocity = Velocity;

		// Vertical motion belongs to physics: gravity pulls the body onto the
		// sidewalk collision and floor snapping keeps it there on slopes. The
		// navigation mesh floats above the walkable geometry, so only the
		// horizontal component of the path is used for steering.
		if (!IsOnFloor())
		{
			velocity += GetGravity() * (float)delta;
		}

		UpdatePathHeightOffset();
		Vector3 toNextPoint = navigationAgent.GetNextPathPosition() - GlobalPosition;
		toNextPoint.Y = 0f;

		if (toNextPoint.LengthSquared() > MinSteeringDistance * MinSteeringDistance)
		{
			Vector3 direction = toNextPoint.Normalized();
			velocity.X = direction.X * Speed;
			velocity.Z = direction.Z * Speed;

			// Face the walking direction while staying upright, so the feet
			// stay level with the ground instead of pitching toward waypoints.
			LookAt(GlobalPosition + direction, Vector3.Up);
		}
		else
		{
			velocity.X = 0f;
			velocity.Z = 0f;
		}

		Velocity = velocity;
		if (IsOnFloor())
		{
			TryStepUp(new Vector3(velocity.X, 0f, velocity.Z) * (float)delta);
		}

		MoveAndSlide();
		for(var i = 0; i < this.GetSlideCollisionCount(); i++)
        {
            // Disposed at once: grounded NPCs report a floor collision every
            // physics frame, and undisposed wrappers accumulate until exit.
            using var col = this.GetSlideCollision(i);
            if (((Node)col.GetCollider()).IsInGroup("Player"))
            {
                Ragdoll();
            }
        }

	}

	public void Ragdoll()
    {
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

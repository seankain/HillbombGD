using System.Collections.Generic;
using System.Linq;
using Godot;
using HillBomb3d.Traffic;

public delegate void CarReachedSinkEventHandler(NpcCar car);

/// <summary>
/// A car of the traffic. It drives along the <see cref="TrafficWaypoint"/>s, which lie on the road. Its
/// origin is the point of the road below the middle of the front axle.
/// </summary>
public partial class NpcCar : AnimatableBody3D
{
	/// <summary>
	/// How far a car plans its route, m. A car at the highest speed has to see a standing queue or a
	/// red light early enough to brake gently.
	/// </summary>
	private const float LookAhead = 80.0f;

	/// <summary>A car does not appear in the traffic slower than this, m/s.</summary>
	private const float MinJoinSpeed = 7.0f;

	/// <summary>
	/// Drivers stay this far away from the edges of the lane, m, so a lane of 6 m leaves a car of 3 m
	/// <see cref="Driver.MaxDrift"/>. In a bend the front of the car swings out into it.
	/// </summary>
	private const float EdgeGap = 0.3f;

	// The instance parameter of vehicle_paint.gdshader.
	private static readonly StringName _paintParameter = "paint";

	/// <summary>From the car's origin to its front bumper, m. The distance to other cars depends on it.</summary>
	[Export]
	public float FrontLength = 1.63f;

	/// <summary>From the car's origin to its rear bumper, m. The distance to other cars depends on it.</summary>
	[Export]
	public float RearLength = 5.93f;

	/// <summary>From the front axle, which is above the car's origin, to the rear axle, m.</summary>
	[Export]
	public float Wheelbase = 4.36f;

	/// <summary>Width of the car with its mirrors, m. The driver drifts as far as it leaves room in the lane.</summary>
	[Export]
	public float Width = 3.0f;

	public TrafficWaypoint CurrentWaypoint { get; private set; }
	public TrafficWaypoint TargetWaypoint => _route.Count > 0 ? _route[0] : null;

	/// <summary>The waypoints ahead, starting with <see cref="TargetWaypoint"/>.</summary>
	public IReadOnlyList<TrafficWaypoint> Route => _route;

	public float Speed { get; private set; }

	/// <summary>Speed on a free road, m/s. It varies over time, see <see cref="Driver"/>.</summary>
	public float CruiseSpeed => _driver?.CruiseSpeed ?? 0.0f;

	/// <summary>Distance driven since <see cref="CurrentWaypoint"/>, m.</summary>
	public float DistanceDriven { get; private set; }

	/// <summary>Distance left to <see cref="TargetWaypoint"/>, m.</summary>
	public float DistanceToTarget => _segmentLength - DistanceDriven;

	/// <summary>
	/// Where the car is between its waypoints, in the middle of the lane. The node itself is up to
	/// <see cref="Driver.MaxDrift"/> to the side, and follows a physics step later.
	/// </summary>
	public Vector3 RoadPosition => CurrentWaypoint.GlobalPosition.Lerp(TargetWaypoint.GlobalPosition, DistanceDriven / _segmentLength);

	/// <summary>Direction from <see cref="CurrentWaypoint"/> to <see cref="TargetWaypoint"/>.</summary>
	public Vector3 Heading { get; private set; }

	public event CarReachedSinkEventHandler CarReachedSink;

	private readonly List<TrafficWaypoint> _route = new();

	// The ways between the waypoints that the car has passed, the last one at the end, as far back as
	// the rear axle is. Not the waypoints themselves, because they move with their chunk.
	private readonly List<Vector3> _passed = new();
	private Driver _driver;
	private bool _active;
	private bool _hasStepped;
	private float _segmentLength;
	private TrafficSimulator _simulator;
	private RandomNumberGenerator _rng;

	// From the rear to the front axle, without the driver's drift.
	private Vector3 _direction = Vector3.Forward;

	public override void _Ready()
	{
		_rng = new RandomNumberGenerator();
		_rng.Randomize();
		Disable();
	}

	public override void _PhysicsProcess(double delta)
	{
		if (!_active || TargetWaypoint == null)
		{
			return;
		}

		// The node follows its body a physics step later. Until then it is where the car last was,
		// possibly right next to the player, so the car is hidden for its first step.
		if (_hasStepped)
		{
			Visible = true;
		}

		_hasStepped = true;
		PlanRoute();
		float dt = (float)delta;
		_driver.Wait(dt);
		float acceleration = _simulator?.ChooseAcceleration(this) ?? 0.0f;
		Speed = Mathf.Max(Speed + (acceleration * dt), 0.0f);
		if (Speed > 0.0f)
		{
			Drive(Speed * dt);
		}
	}

	/// <summary>
	/// Places the car at a waypoint, with a driver who drives at about <paramref name="cruiseSpeed"/>,
	/// and enables it. The car starts slower if the traffic ahead requires it, and is visible from its
	/// second physics step on. Returns false and leaves the car disabled if there is no road ahead or
	/// not enough room in the traffic.
	/// </summary>
	public bool TryActivate(TrafficWaypoint startWaypoint, float cruiseSpeed)
	{
		CurrentWaypoint = startWaypoint;
		_driver = new Driver((int)_rng.Randi(), cruiseSpeed, Wheelbase);
		_route.Clear();
		PlanRoute();
		if (TargetWaypoint == null)
		{
			GD.PrintErr($"NpcCar: no valid NextWaypoints on {startWaypoint.Name}, returning to pool");
			return false;
		}

		StartSegment(0.0f);
		Speed = CruiseSpeed;
		while (_simulator != null && !_simulator.CanJoin(this))
		{
			Speed *= 0.8f;
			if (Speed < MinJoinSpeed)
			{
				return false;
			}
		}

		_simulator?.Register(this);
		_active = true;
		_passed.Clear();
		_passed.Add(startWaypoint.Approach.IsZeroApprox() ? Heading : startWaypoint.Approach);
		TurnTo(Heading);
		GlobalTransform = ComputeTransform();

		// Enabled only now: a body that is turned while it is in the physics space sweeps through the
		// turn in one step and throws whatever is near.
		Enable();
		return true;
	}

	public void SetSimulator(TrafficSimulator simulator)
	{
		_simulator = simulator;
	}

	/// <summary>Gives the bodywork a colour. The meshes whose material has no paint keep theirs.</summary>
	public void Paint(Color paint)
	{
		foreach (MeshInstance3D mesh in FindChildren("*", nameof(MeshInstance3D), true, false).Cast<MeshInstance3D>())
		{
			mesh.SetInstanceShaderParameter(_paintParameter, paint);
		}
	}

	/// <summary>Whether the car drives from or to a waypoint of <paramref name="chunk"/>.</summary>
	public bool IsOn(HillChunk chunk)
	{
		return CurrentWaypoint?.GetParent() == chunk || TargetWaypoint?.GetParent() == chunk;
	}

	/// <summary>Plans the route after <see cref="TargetWaypoint"/> anew, because chunks have moved.</summary>
	public void ForgetRoute()
	{
		if (_route.Count > 1)
		{
			_route.RemoveRange(1, _route.Count - 1);
		}
	}

	public void Reset()
	{
		_simulator?.Unregister(this);

		_active = false;
		Speed = 0f;
		_driver = null;
		CurrentWaypoint = null;
		_route.Clear();
		_passed.Clear();
		DistanceDriven = 0f;
		_segmentLength = 0f;
	}

	public void Disable()
	{
		_active = false;
		Visible = false;
		ProcessMode = ProcessModeEnum.Disabled;
		SetPhysicsProcess(false);
		SetCollisionEnabled(false);
	}

	public void Enable()
	{
		_hasStepped = false;
		// Inherit, not Always: traffic stops while the tree is paused, as during a crash replay.
		ProcessMode = ProcessModeEnum.Inherit;
		SetPhysicsProcess(true);
		SetCollisionEnabled(true);
	}

	private void Drive(float distance)
	{
		_driver.DriftLimit = ComputeDriftLimit();
		_driver.Drive(distance);
		DistanceDriven += distance;
		while (DistanceDriven >= _segmentLength)
		{
			if (_route.Count < 2)
			{
				CarReachedSink?.Invoke(this);
				return;
			}

			// At the end of a way that is longer than the wheelbase, the rear axle has left those before it.
			if (_segmentLength >= Wheelbase)
			{
				_passed.Clear();
			}

			_passed.Add(Heading * _segmentLength);
			CurrentWaypoint = _route[0];
			_route.RemoveAt(0);
			StartSegment(DistanceDriven - _segmentLength);
		}

		// The front axle follows the bends of the lane, and the rear axle rolls after it.
		TurnTo((_direction * Wheelbase) + (Heading * distance));
		GlobalTransform = ComputeTransform();
	}

	/// <summary>Where the driver has steered the car: beside the middle of the lane and turned a little.</summary>
	private Transform3D ComputeTransform()
	{
		// A street is level across. So the front axle stays on the road when it moves that way, and a car
		// that changes to the side on a slope leans with the road.
		Vector3 across = Mathf.Abs(_direction.X) < Mathf.Abs(_direction.Z) ? Vector3.Right : Vector3.Back;
		Vector3 up = across.Cross(_direction);
		Basis lane = Basis.LookingAt(_direction, up.Y > 0.0f ? up : -up);
		Vector3 drift = across * (_driver.Offset / across.Dot(lane.X));
		return new Transform3D(lane * new Basis(Vector3.Up, -_driver.Yaw), RoadPosition + drift);
	}

	/// <summary>
	/// Turns the car to a direction, with the rear axle at the height of the road that it has passed.
	/// </summary>
	private void TurnTo(Vector3 direction)
	{
		Vector3 fromRear = direction.Normalized() * Wheelbase;
		float length = LengthAlongStreet(fromRear);
		float rise = 0.0f;
		Vector3 way = Heading * DistanceDriven;
		for (int i = _passed.Count - 1; i >= 0 && LengthAlongStreet(way) < length; i--)
		{
			length -= LengthAlongStreet(way);
			rise += way.Y;
			way = _passed[i];
		}

		rise += way.Y * length / LengthAlongStreet(way);
		_direction = (fromRear with { Y = rise }).Normalized();
	}

	// The streets run along the axes of the chunks, and no lane is far off that direction.
	private static float LengthAlongStreet(Vector3 way) => Mathf.Max(Mathf.Abs(way.X), Mathf.Abs(way.Z));

	/// <summary>How far the driver may leave the middle of the lane, which is narrower beside parked cars, m.</summary>
	private float ComputeDriftLimit()
	{
		float laneWidth = Mathf.Lerp(CurrentWaypoint.LaneWidth, TargetWaypoint.LaneWidth, DistanceDriven / _segmentLength);
		return Mathf.Clamp((0.5f * (laneWidth - Width)) - EdgeGap, 0.0f, Driver.MaxDrift);
	}

	/// <summary>
	/// Starts the segment from <see cref="CurrentWaypoint"/> to <see cref="TargetWaypoint"/>, with
	/// <paramref name="driven"/> metres of it behind the car.
	/// </summary>
	private void StartSegment(float driven)
	{
		DistanceDriven = driven;
		_segmentLength = Mathf.Max(CurrentWaypoint.GlobalPosition.DistanceTo(TargetWaypoint.GlobalPosition), 0.01f);
		Heading = CurrentWaypoint.GlobalPosition.DirectionTo(TargetWaypoint.GlobalPosition);
	}

	/// <summary>Adds waypoints to the route until it reaches <see cref="LookAhead"/> metres ahead or the road ends.</summary>
	private void PlanRoute()
	{
		TrafficWaypoint last = CurrentWaypoint;
		float length = -DistanceDriven;
		foreach (TrafficWaypoint waypoint in _route)
		{
			length += last.GlobalPosition.DistanceTo(waypoint.GlobalPosition);
			last = waypoint;
		}

		while (length < LookAhead)
		{
			TrafficWaypoint next = ChooseNext(last);
			if (next == null)
			{
				return;
			}

			length += last.GlobalPosition.DistanceTo(next.GlobalPosition);
			_route.Add(next);
			last = next;
		}
	}

	/// <summary>The waypoint to drive to after another one; null where the road ends.</summary>
	private TrafficWaypoint ChooseNext(TrafficWaypoint waypoint)
	{
		TrafficWaypoint[] candidates = waypoint.NextWaypoints;
		if (candidates == null || candidates.Length == 0)
		{
			return FindEntryToNextChunk(waypoint);
		}

		int startIdx = _rng.RandiRange(0, candidates.Length - 1);
		for (int i = 0; i < candidates.Length; i++)
		{
			TrafficWaypoint candidate = candidates[(startIdx + i) % candidates.Length];
			if (candidate != null)
			{
				return candidate;
			}
		}

		GD.PrintErr($"NpcCar: NextWaypoints on {waypoint.Name} contains only null refs");
		return null;
	}

	// The lanes end short of the chunk borders. The car drives the gap: a jump across it in one physics
	// step would throw whatever the car touches, such as a recycling bin.
	private static TrafficWaypoint FindEntryToNextChunk(TrafficWaypoint exit)
	{
		if (string.IsNullOrEmpty(exit.LaneId) || exit.GetParent() is not HillChunk chunk ||
			chunk.GetParent() is not ChunkCycler cycler)
		{
			return null;
		}

		TravelDirection direction = exit.LaneId.Contains("Oncoming")
			? TravelDirection.Outbound
			: TravelDirection.Inbound;

		return cycler.TryGetNeighborChunk(chunk, direction, out HillChunk neighbor)
			? cycler.FindEntryWaypoint(neighbor, exit.LaneId)
			: null;
	}

	private void SetCollisionEnabled(bool enabled)
	{
		foreach (var child in GetChildren())
		{
			if (child is CollisionShape3D shape)
			{
				shape.Disabled = !enabled;
			}
		}
	}
}

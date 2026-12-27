using Godot;
using HillBomb3d.Rider;
using HillBomb3d.Traffic;

public partial class TrafficSpawner : Node3D
{
	[Export]
	public TrafficWaypoint[] SpawnPoints;

	[Export]
	public float MinSpawnInterval = 2.0f;

	[Export]
	public float MaxSpawnInterval = 5.0f;

	[Export]
	public float MinCarSpeed = 8.0f;

	[Export]
	public float MaxCarSpeed = 15.0f;

	/// <summary>No car appears closer to the player than this, m.</summary>
	[Export]
	public float MinPlayerDistance = 40.0f;

	/// <summary>
	/// No car appears that would come up to the player sooner than this, s, if both keep their
	/// velocities.
	/// </summary>
	[Export]
	public float MinPlayerTime = 2.5f;

	private TrafficPool _pool;
	private float[] _spawnTimers;
	private RandomNumberGenerator _rng;
	private Node3D _player;

	public void Initialize(TrafficPool pool)
	{
		_pool = pool;
		_rng = new RandomNumberGenerator();
		_rng.Randomize();

		if (SpawnPoints != null)
		{
			_spawnTimers = new float[SpawnPoints.Length];
			for (int i = 0; i < _spawnTimers.Length; i++)
			{
				_spawnTimers[i] = _rng.RandfRange(MinSpawnInterval, MaxSpawnInterval);
			}
		}
	}

	public void SpawnTick(double delta)
	{
		if (_pool == null || SpawnPoints == null)
		{
			return;
		}

		for (int i = 0; i < SpawnPoints.Length; i++)
		{
			if (SpawnPoints[i] == null)
			{
				continue;
			}

			_spawnTimers[i] -= (float)delta;
			if (_spawnTimers[i] <= 0f)
			{
				_spawnTimers[i] = _rng.RandfRange(MinSpawnInterval, MaxSpawnInterval);

				var wp = SpawnPoints[i];

				if (wp.IsStopLine && wp.StopLight != null &&
					wp.StopLight.State == TrafficLightState.Red)
				{
					continue;
				}

				float speed = _rng.RandfRange(MinCarSpeed, MaxCarSpeed);
				if (!IsClearOfPlayer(wp, speed))
				{
					continue;
				}

				var car = _pool.Checkout();
				if (car == null)
				{
					continue;
				}

				if (!car.TryActivate(wp, speed))
				{
					_pool.Return(car);
				}
			}
		}
	}

	/// <summary>
	/// Whether a car that starts at <paramref name="waypoint"/> neither appears on top of the player
	/// nor runs into the player before there is time to react.
	/// </summary>
	private bool IsClearOfPlayer(TrafficWaypoint waypoint, float speed)
	{
		if (!IsInstanceValid(_player))
		{
			_player = GetTree().GetFirstNodeInGroup("Player") as Node3D;
		}

		if (_player == null)
		{
			return true;
		}

		Vector3 carVelocity = Vector3.Zero;
		if (waypoint.NextWaypoints is [TrafficWaypoint next, ..])
		{
			carVelocity = waypoint.GlobalPosition.DirectionTo(next.GlobalPosition) * speed;
		}

		Vector3 playerVelocity = (_player as CharacterBody3D)?.Velocity ?? Vector3.Zero;
		return SpawnClearance.IsClear(
			(_player.GlobalPosition - waypoint.GlobalPosition).ToNumerics(), carVelocity.ToNumerics(), playerVelocity.ToNumerics(),
			MinPlayerDistance, MinPlayerTime);
	}

	/// <summary>
	/// Clears the chunk of cars, wherever they were spawned. Call it when the chunk has moved: the
	/// cars on it would jump with it.
	/// </summary>
	public void ReturnCarsOnChunk()
	{
		_pool?.ReturnCarsOn(GetParent<HillChunk>());
	}
}

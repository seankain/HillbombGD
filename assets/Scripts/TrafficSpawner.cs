using Godot;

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

	private TrafficPool _pool;
	private float[] _spawnTimers;
	private RandomNumberGenerator _rng;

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

				var car = _pool.Checkout();
				if (car == null)
				{
					continue;
				}

				if (!car.TryActivate(wp, _rng.RandfRange(MinCarSpeed, MaxCarSpeed)))
				{
					_pool.Return(car);
				}
			}
		}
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

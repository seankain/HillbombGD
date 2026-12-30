using Godot;
using System;
using System.Collections.Generic;
using System.Linq;
using HillBomb3d.Buildings;
using HillBomb3d.Buildings.Generation;
using HillBomb3d.Obstacles;
using HillBomb3d.Street;
public class ChunkPassedEventArgs { public HillChunk PassedChunk { get; set; } }

public delegate void ChunkPassedEventHandler(object sender, ChunkPassedEventArgs e);

public partial class HillChunk : Node3D
{
	// Keeps the obstacles' draws apart from those of the houses, which use the same chunk seed.
	private const uint ObstacleSeedSalt = 0x0b57ac1e;

	// Least distance of an obstacle's origin to a parked car and to a lane, m.
	private const float ObstacleMargin = 0.5f;

    [Export]
    public Node3D ChunkStart;
    [Export]
    public Node3D ChunkEnd;

    [Export]
    public Area3D EntryTriggerArea;
    [Export]
    public Area3D ExitTriggerArea;
    [Export]
    public bool IsPositionResetChunk;
    public bool Passed = false;
    public bool Occupied = false;
    [Export]
    public bool IsRespawnChunk = false;
    [Export]
    public TrafficSpawner Spawner;
	[Export]
	public HumanNpcSpawner PedestrianSpawner;
	[Export]
	public ChunkBuildings Buildings;

	/// <summary>Parked cars and lanes; without it no cars are parked and the lanes stay where the scene has them.</summary>
	[Export]
	public StreetLayout StreetLayout;

	/// <summary>How many obstacles of each scene the chunk gets, and where they mostly stand.</summary>
	[Export]
	public ObstacleBudget[] ObstacleBudgets = [];

    public ChunkTrigger EntryTrigger;
    public ChunkTrigger ExitTrigger;

    public event ChunkPassedEventHandler ChunkPassed;

	private readonly List<Node3D> _obstacles = [];
	private ObstacleSpawnPoint[] _obstacleSpawnPoints;

    public override void _Ready()
    {
        EntryTrigger = EntryTriggerArea as ChunkTrigger;
        EntryTrigger.ChunkEntered += HandleChunkEnter;
        ExitTrigger = ExitTriggerArea as ChunkTrigger;
        ExitTrigger.ChunkExited += HandleChunkExit;
    }

    public void InitializeTraffic(TrafficPool pool)
    {
        if (Spawner != null && pool != null)
            Spawner.Initialize(pool);
		PedestrianSpawner?.InitializeTraffic(pool?.Simulator);
    }

	/// <summary>
	/// Builds new houses on the chunk's lots from <paramref name="chunkSeed"/>. Call it before
	/// <see cref="CycleObstacles"/>: the navigation rebake requested there then includes the
	/// houses' collision boxes.
	/// </summary>
	public void RegenerateBuildings(uint chunkSeed)
	{
		Buildings?.Regenerate(chunkSeed);
	}

	/// <summary>
	/// Parks other cars along the street, lays the lanes past them and puts the grindables in other
	/// places on the kerbs, drawn from <paramref name="chunkSeed"/>. Call it once the chunk is in
	/// place, and before <see cref="PlaceObstacles"/>: obstacles keep clear of all of them.
	/// </summary>
	public void RegenerateStreet(uint chunkSeed)
	{
		StreetLayout?.Regenerate(chunkSeed);
	}

	/// <summary>
	/// Returns the chunk's obstacles to <paramref name="pool"/> and puts others on its
	/// <see cref="ObstacleSpawnPoint"/>s, as many as its <see cref="ObstacleBudgets"/> allow, drawn
	/// from <paramref name="chunkSeed"/>. Call it once the chunk is in place and before
	/// <see cref="CycleObstacles"/>: the navigation rebake requested there then includes the obstacles.
	/// </summary>
	public void PlaceObstacles(ObstaclePool pool, uint chunkSeed)
	{
		foreach (Node3D obstacle in _obstacles)
		{
			pool.Return(obstacle);
		}

		_obstacles.Clear();
		_obstacleSpawnPoints ??= FindChildren("*", nameof(Marker3D), true, false).OfType<ObstacleSpawnPoint>().ToArray();
		var random = new HouseRandom(HouseHash.Combine(chunkSeed, ObstacleSeedSalt));
		int[] budgetAt = AllocateObstacles(pool, ref random);
		for (int i = 0; i < _obstacleSpawnPoints.Length; i++)
		{
			if (budgetAt[i] == ObstacleAllocation.Empty)
			{
				continue;
			}

			ObstacleSpawnPoint point = _obstacleSpawnPoints[i];
			float turn = Mathf.DegToRad((float)random.Range(-point.MaxTurnDeg, point.MaxTurnDeg));
			Transform3D place = point.GlobalTransform.Orthonormalized() * new Transform3D(new Basis(Vector3.Up, turn), Vector3.Zero);
			Node3D placed = pool.Place(ObstacleBudgets[budgetAt[i]].Scene, this, place);
			if (placed != null)
			{
				_obstacles.Add(placed);
			}
		}
	}

	/// <summary>
	/// Draws the number of obstacles of each budget and their spawn points. Returns the index of the
	/// budget for each point, or <see cref="ObstacleAllocation.Empty"/>.
	/// </summary>
	private int[] AllocateObstacles(ObstaclePool pool, ref HouseRandom random)
	{
		var counts = new int[ObstacleBudgets.Length];
		var weights = new double[ObstacleBudgets.Length, _obstacleSpawnPoints.Length];
		bool[] isFree = _obstacleSpawnPoints
			.Select(point => StreetLayout == null || StreetLayout.IsFree(point.GlobalPosition, ObstacleMargin)).ToArray();
		for (int i = 0; i < ObstacleBudgets.Length; i++)
		{
			// An element added in the inspector is empty until a budget is assigned.
			ObstacleBudget budget = ObstacleBudgets[i];
			if (budget?.Scene == null || !pool.TryGetType(budget.Scene, out ObstacleType type))
			{
				continue;
			}

			counts[i] = random.RangeInt(budget.MinPerChunk, Mathf.Max(budget.MinPerChunk, budget.MaxPerChunk));
			for (int j = 0; j < _obstacleSpawnPoints.Length; j++)
			{
				ObstacleSpawnPoint point = _obstacleSpawnPoints[j];
				bool isAllowed = isFree[j] && point.ObstacleType == type &&
					(point.Scenes.Length == 0 || point.Scenes.Contains(budget.Scene));
				weights[i, j] = isAllowed ? budget.WeightAt(point.Location) : 0.0;
			}
		}

		return ObstacleAllocation.Allocate(counts, weights, ref random);
	}

    public void CycleObstacles()
    {
        if (Spawner != null)
            Spawner.ReturnCarsOnChunk();

		// Pedestrians respawn once the chunk's navigation mesh matches its
		// props again. Props randomized in the same frame as this call are
		// included: the rebake reads the scene at the end of the frame.
		if (PedestrianSpawner != null)
		{
			PedestrianSpawner.ReturnAll();
			PedestrianSpawner.RebakeNavigation();
		}
    }

    public override void _Process(double delta)
    {
        if (!Passed && Spawner != null)
            Spawner.SpawnTick(delta);
    }

    protected virtual void OnChunkPassed(ChunkPassedEventArgs e)
    {
        ChunkPassedEventHandler handler = ChunkPassed;
        handler?.Invoke(this, e);
    }

    void HandleChunkEnter(object sender, ChunkTransitEventArgs e)
    {
        Occupied = true;
    }
    void HandleChunkExit(object sender, ChunkTransitEventArgs e)
    {
        Passed = true;
        Occupied = false;
        OnChunkPassed(new ChunkPassedEventArgs { PassedChunk = this });
    }
}

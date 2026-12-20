using Godot;
using System;
using HillBomb3d.Buildings;
public class ChunkPassedEventArgs { public HillChunk PassedChunk { get; set; } }

public delegate void ChunkPassedEventHandler(object sender, ChunkPassedEventArgs e);

public partial class HillChunk : Node3D
{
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

    public ChunkTrigger EntryTrigger;
    public ChunkTrigger ExitTrigger;

    public event ChunkPassedEventHandler ChunkPassed;

    public override void _Ready()
    {
        EntryTrigger = EntryTriggerArea as ChunkTrigger;
        EntryTrigger.ChunkEntered += HandleChunkEnter;
        ExitTrigger = ExitTriggerArea as ChunkTrigger;
        ExitTrigger.ChunkExited += HandleChunkExit;
    }

    public void InitializeTraffic(TrafficPool pool, TrafficSimulator simulator = null)
    {
        if (Spawner != null && pool != null)
            Spawner.Initialize(pool, simulator);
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

    public void CycleObstacles()
    {
        if (Spawner != null)
            Spawner.ReturnAllCars();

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

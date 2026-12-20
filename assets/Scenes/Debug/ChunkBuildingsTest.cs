using Godot;
using HillBomb3d.Buildings;

/// <summary>
/// Debug scene for <see cref="ChunkBuildings"/>: one HillChunk with its 24 lots of generated
/// houses, built from the Buildings node's ChunkSeed when the scene starts. Space draws a new
/// chunk seed, keys 1 to 4 select a camera view, and P prints the rendering monitors and the
/// duration of the last regeneration.
/// </summary>
public partial class ChunkBuildingsTest : Node3D
{
	// Camera position and target of each view, in chunk space: the start and the middle of the
	// run, 1.5 m above the outgoing lane and looking down the 17° slope; an overview; and the
	// right-hand facades seen from the left sidewalk.
	private static readonly Vector3[] _viewPositions =
	[
		new(-3f, 2.7f, -3f),
		new(-3f, -13.8f, 47f),
		new(0f, 30f, -15f),
		new(-9f, -9.9f, 40f),
	];

	private static readonly Vector3[] _viewTargets =
	[
		new(-3f, -9.53f, 37f),
		new(-3f, -26.03f, 87f),
		new(0f, -13f, 42f),
		new(13f, -9.9f, 40f),
	];

	private readonly RandomNumberGenerator _rng = new();
	private HillChunk _chunk;
	private ChunkBuildings _buildings;
	private Camera3D _camera;

	/// <summary>False stops the chunk from spawning pedestrians, for stable rendering counts.</summary>
	[Export]
	public bool SpawnPedestrians { get; set; } = true;

	/// <summary>Camera view on start, from 0.</summary>
	[Export]
	public int View { get; set; }

	public static int ViewCount => _viewPositions.Length;

	public override void _Ready()
	{
		_chunk = GetNode<HillChunk>("HillChunk");
		_buildings = _chunk.Buildings;
		_camera = GetNode<Camera3D>("Camera3D");
		if (!SpawnPedestrians && (_chunk.PedestrianSpawner != null))
		{
			_chunk.PedestrianSpawner.MaxActive = 0;
		}

		SetView(View);
	}

	public override void _UnhandledInput(InputEvent @event)
	{
		if (@event is not InputEventKey { Pressed: true, Echo: false } key)
		{
			return;
		}

		if ((key.Keycode == Key.Space) && (_buildings != null))
		{
			Reseed(_rng.Randi());
		}
		else if ((key.Keycode >= Key.Key1) && (key.Keycode < Key.Key1 + ViewCount))
		{
			SetView((int)(key.Keycode - Key.Key1));
		}
		else if (key.Keycode == Key.P)
		{
			PrintStats();
		}
	}

	/// <summary>
	/// Regenerates the houses from <paramref name="chunkSeed"/>, then returns the chunk's cars
	/// and pedestrians and rebakes its navigation mesh, in the order of a chunk placement in
	/// ChunkCycler.
	/// </summary>
	public void Reseed(uint chunkSeed)
	{
		_chunk.RegenerateBuildings(chunkSeed);
		_chunk.CycleObstacles();
		GD.Print($"Chunk seed {chunkSeed}: {_buildings.LastPieceCount} pieces in {_buildings.LastRegenerationUsec} µs");
	}

	public void SetView(int index)
	{
		View = Mathf.PosMod(index, ViewCount);
		_camera.LookAtFromPosition(_viewPositions[View], _viewTargets[View], Vector3.Up);
	}

	private void PrintStats()
	{
		double drawCalls = Performance.GetMonitor(Performance.Monitor.RenderTotalDrawCallsInFrame);
		double objects = Performance.GetMonitor(Performance.Monitor.RenderTotalObjectsInFrame);
		double primitives = Performance.GetMonitor(Performance.Monitor.RenderTotalPrimitivesInFrame);
		GD.Print($"View {View + 1}: {drawCalls} draw calls, {objects} objects, {primitives} primitives");
		if (_buildings != null)
		{
			GD.Print($"Chunk seed {_buildings.LastSeed}: {_buildings.LastPieceCount} pieces in {_buildings.LastRegenerationUsec} µs");
		}
	}
}

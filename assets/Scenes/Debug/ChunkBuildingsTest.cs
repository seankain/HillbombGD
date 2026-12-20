using Godot;
using HillBomb3d.Buildings;

/// <summary>
/// Debug scene for <see cref="ChunkBuildings"/>: a HillChunk in which 24 lots of generated
/// houses replace the hand-placed houses, apart from the corner blocks, when the scene runs.
/// Space draws a new chunk seed, keys 1 to 4 select a camera view, and P prints the rendering
/// monitors and the duration of the last regeneration.
/// </summary>
public partial class ChunkBuildingsTest : Node3D
{
	// The hand-placed houses on the lots. The corner blocks House3 and House15 stay.
	private static readonly string[] _replacedHouses =
	[
		"sf_house1",
		"sf_house2",
		"sf_house3",
		"sf_house4",
		"house1",
		"house2",
		"House1",
		"House2",
		"House4",
		"House5",
		"House6",
		"House7",
		"House8",
		"House9",
		"House10",
		"House11",
		"House12",
		"House13",
	];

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

	/// <summary>Replaces the hand-placed houses with generated ones; false keeps them, for comparison.</summary>
	[Export]
	public bool GeneratedHouses { get; set; } = true;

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
		_buildings = _chunk.GetNode<ChunkBuildings>("Buildings");
		_camera = GetNode<Camera3D>("Camera3D");

		// Taken out of the tree at once, so that the navigation bake deferred to the end of
		// this frame does not see them.
		if (GeneratedHouses)
		{
			foreach (string name in _replacedHouses)
			{
				Remove(_chunk.GetNode(name));
			}
		}
		else
		{
			Remove(_buildings);
			_buildings = null;
		}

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
	/// and pedestrians and rebakes its navigation mesh, as chunk cycling will.
	/// </summary>
	public void Reseed(uint chunkSeed)
	{
		_buildings.Regenerate(chunkSeed);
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

	private static void Remove(Node node)
	{
		node.GetParent().RemoveChild(node);
		node.QueueFree();
	}
}

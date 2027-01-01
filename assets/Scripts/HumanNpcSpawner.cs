using Godot;
using System;
using System.Collections.Generic;
using HillBomb3d.Pedestrians;

/// <summary>
/// Spawns and recycles a pool of <see cref="MobileNpc"/> pedestrians and sends
/// them wandering to random points on the navigation meshes available in the
/// owning <see cref="HillChunk"/>.
///
/// The spawner is self driving: drop it under a HillChunk, assign the
/// HumanNpc scenes and (optionally) the NavigationRegion3D nodes to roam. If no
/// regions are assigned it discovers every NavigationRegion3D beneath the
/// parent chunk automatically.
/// </summary>
public partial class HumanNpcSpawner : Node3D
{
	/// <summary>
	/// The bodies of the pedestrians: scenes with a <see cref="MobileNpc"/> at the root. The pool holds
	/// as many of one as of another.
	/// </summary>
	[Export]
	public PackedScene[] HumanNpcScenes = [];

	/// <summary>
	/// Colours of the pedestrians. One keeps its colours while the spawner exists: a crash replay
	/// records where it was, but not what it looked like. Without a palette all look alike.
	/// </summary>
	[Export]
	public PedestrianPalette Palette;

	/// <summary>Total number of NPC instances kept alive in the pool.</summary>
	[Export]
	public int PoolSize = 8;

	/// <summary>Maximum number of NPCs roaming at the same time.</summary>
	[Export]
	public int MaxActive = 5;

	[Export]
	public float MinSpawnInterval = 2.0f;

	[Export]
	public float MaxSpawnInterval = 6.0f;

	[Export]
	public float MinSpeed = 1.0f;

	[Export]
	public float MaxSpeed = 2.5f;

	/// <summary>
	/// Navigation meshes the NPCs are allowed to roam. When left empty the
	/// spawner discovers every NavigationRegion3D under the owning chunk.
	/// </summary>
	[Export]
	public NavigationRegion3D[] NavigationRegions;

	/// <summary>
	/// Crosswalks on the navigation meshes. The NPCs wait for the lights in front of them, and none
	/// is spawned or sent to a place on the road.
	/// </summary>
	[Export]
	public Crosswalk[] Crosswalks = [];

	// Random points drawn until one is not on a crosswalk.
	private const int MaxPointDraws = 8;

	private readonly List<NavigationRegion3D> _regions = new();
	private Stack<MobileNpc> _available;
	private HashSet<MobileNpc> _active;
	private RandomNumberGenerator _rng;
	private float _spawnTimer;

	public override void _Ready()
	{
		_rng = new RandomNumberGenerator();
		_rng.Randomize();

		_available = new Stack<MobileNpc>(PoolSize);
		_active = new HashSet<MobileNpc>();

		CollectRegions();

		if (HumanNpcScenes.Length == 0)
		{
			GD.PrintErr("HumanNpcSpawner: HumanNpcScenes is empty; no NPCs will spawn.");
			return;
		}

		for (int i = 0; i < PoolSize; i++)
		{
			var npc = HumanNpcScenes[i % HumanNpcScenes.Length].Instantiate<MobileNpc>();
			AddChild(npc);
			if (Palette != null)
			{
				npc.Paint(Palette.Draw(_rng));
			}

			npc.AddToGroup("MovableObstacles");
			npc.Crosswalks = Crosswalks;

			// Pedestrians pass through each other. Colliding capsules otherwise
			// block each other head-on or climb on top of one another.
			foreach (var other in _available)
			{
				npc.AddCollisionExceptionWith(other);
				other.AddCollisionExceptionWith(npc);
			}

			npc.OnReachedExit += HandleNpcReachedTarget;
			npc.Disable();
			_available.Push(npc);
		}

		_spawnTimer = _rng.RandfRange(MinSpawnInterval, MaxSpawnInterval);
	}

	// Spawning runs in the physics step because activating an NPC ray casts
	// against the physics space to place it on the ground.
	public override void _PhysicsProcess(double delta)
	{
		SpawnTick(delta);
	}

	public void SpawnTick(double delta)
	{
		if (_available == null || _available.Count == 0)
			return;

		if (_active.Count >= MaxActive)
			return;

		// Wait while a region bakes: its current mesh may not match the props.
		if (!IsNavigationReady())
		{
			return;
		}

		_spawnTimer -= (float)delta;
		if (_spawnTimer > 0f)
			return;

		_spawnTimer = _rng.RandfRange(MinSpawnInterval, MaxSpawnInterval);

		// The navigation map may not have synced yet on the first few frames;
		// skip this tick and try again later if we can't find a valid point.
		if (!TryGetRandomNavPoint(out Vector3 spawnPoint))
			return;

		if (!TryGetRandomNavPoint(out Vector3 destination))
			destination = spawnPoint;

		var npc = _available.Pop();
		_active.Add(npc);

		float speed = _rng.RandfRange(MinSpeed, MaxSpeed);
		npc.Activate(spawnPoint, speed);
		npc.SetDestination(destination);
	}

	/// <summary>Shows the pedestrians at the crosswalks the cars on the street.</summary>
	public void InitializeTraffic(TrafficSimulator traffic)
	{
		foreach (Crosswalk crosswalk in Crosswalks)
		{
			crosswalk.Traffic = traffic;
		}
	}

	private void HandleNpcReachedTarget(object sender, EventArgs e)
	{
		if (sender is not MobileNpc npc)
			return;

		if (_active == null || !_active.Contains(npc))
			return;

		// Keep the pedestrian wandering: pick a fresh random destination.
		if (TryGetRandomNavPoint(out Vector3 destination))
			npc.SetDestination(destination);
	}

	/// <summary>
	/// Rebakes every <see cref="PedestrianNavigationRegion"/> roamed by this
	/// spawner. Call it after moving, adding or removing obstacle props.
	/// Spawning pauses until the bakes finish; walking NPCs re-plan their
	/// paths once the new meshes are in use.
	/// </summary>
	public void RebakeNavigation()
	{
		foreach (var region in _regions)
		{
			if (region is PedestrianNavigationRegion pedestrianRegion)
			{
				pedestrianRegion.Rebake();
			}
		}
	}

	/// <summary>
	/// True when no roamed region is baking, so random points come from
	/// meshes that match the current props.
	/// </summary>
	public bool IsNavigationReady()
	{
		foreach (var region in _regions)
		{
			if (region is PedestrianNavigationRegion pedestrianRegion && !pedestrianRegion.IsNavigationReady)
			{
				return false;
			}
		}

		return true;
	}

	/// <summary>Despawns a single roaming NPC back into the pool.</summary>
	public void ReturnNpc(MobileNpc npc)
	{
		if (npc == null || _active == null || !_active.Contains(npc))
			return;

		npc.Disable();
		_active.Remove(npc);
		_available.Push(npc);
	}

	/// <summary>Despawns every roaming NPC. Useful when a chunk is recycled.</summary>
	public void ReturnAll()
	{
		if (_active == null)
			return;

		var toReturn = new List<MobileNpc>(_active);
		foreach (var npc in toReturn)
			ReturnNpc(npc);
	}

	/// <summary>Draws a random point of the navigation meshes that is not on the road.</summary>
	private bool TryGetRandomNavPoint(out Vector3 point)
	{
		for (int draw = 0; draw < MaxPointDraws; draw++)
		{
			if (!TryDrawNavPoint(out point))
			{
				return false;
			}

			if (!IsOnCrosswalk(point))
			{
				return true;
			}
		}

		point = Vector3.Zero;
		return false;
	}

	private bool IsOnCrosswalk(Vector3 point)
	{
		foreach (Crosswalk crosswalk in Crosswalks)
		{
			if (crosswalk.IsOnRoad(point))
			{
				return true;
			}
		}

		return false;
	}

	private bool TryDrawNavPoint(out Vector3 point)
	{
		point = Vector3.Zero;
		if (_regions.Count == 0)
			return false;

		for (int attempt = 0; attempt < _regions.Count; attempt++)
		{
			var region = _regions[_rng.RandiRange(0, _regions.Count - 1)];
			if (region == null)
				continue;

			Rid rid = region.GetRegionRid();
			if (!rid.IsValid)
				continue;

			Vector3 candidate = NavigationServer3D.RegionGetRandomPoint(rid, 1, false);
			// A zero vector signals the region/map wasn't ready or has no polygons.
			if (candidate != Vector3.Zero)
			{
				point = candidate;
				return true;
			}
		}

		return false;
	}

	private void CollectRegions()
	{
		_regions.Clear();

		if (NavigationRegions != null && NavigationRegions.Length > 0)
		{
			foreach (var region in NavigationRegions)
			{
				if (region != null)
					_regions.Add(region);
			}
			return;
		}

		// Fall back to discovering every region beneath the owning chunk.
		Node searchRoot = GetParent() ?? this;
		CollectRegionsRecursive(searchRoot);

		if (_regions.Count == 0)
			GD.PrintErr("HumanNpcSpawner: no NavigationRegion3D found to roam.");
	}

	private void CollectRegionsRecursive(Node node)
	{
		foreach (var child in node.GetChildren())
		{
			if (child is NavigationRegion3D region)
				_regions.Add(region);

			if (child.GetChildCount() > 0)
				CollectRegionsRecursive(child);
		}
	}
}

using Godot;
using System;
using System.Collections.Generic;
using System.IO.Pipes;
using System.Linq;
using HillBomb3d.Buildings.Generation;
using HillBomb3d.Obstacles;


public enum TravelDirection
{
	Inbound,
	Outbound
}

public static class GDExtensions

{

	public static T GetChildByType<T>(this Node node, bool recursive = true)
	where T : Node
	{
		int childCount = node.GetChildCount();
		for (int i = 0; i < childCount; i++)
		{
			Node child = node.GetChild(i);
			if (child is T childT)
			{
				return childT;
			}
			if (recursive && child.GetChildCount() > 0)
			{
				T recursiveResult = child.GetChildByType<T>(true);
				if (recursiveResult != null)
				{
					return recursiveResult;
				}
			}
		}
		return null;
	}

}
public partial class ChunkCycler : Node3D
{

	public float ChunkLength = 100;
	public float HillAngle = 17;
	/// <summary>
	/// Water below the street. It keeps its distance to the player, because the street descends
	/// without end and would run through water at a fixed height.
	/// </summary>
	[Export]
	public Node3D WaterPlane;
	public List<HillChunk> ChunkPool;
	private List<HillChunk> FrontPool;
	private Queue<HillChunk> PassedPool;
	[Export]
	public Node3D Player;
	[Export]
	public BoardController playerController;
	[Export]
	public TrafficPool TrafficPool;

	/// <summary>Obstacles for the chunks' <see cref="ObstacleSpawnPoint"/>s; without it they stay empty.</summary>
	[Export]
	public ObstaclePool ObstaclePool;

	/// <summary>
	/// Seed of the run's houses, parked cars, lanes and obstacles: every chunk placement draws those
	/// of the chunk from it and the placement's index. 0 draws a seed at startup.
	/// </summary>
	[Export]
	public uint RunSeed;

	private TrafficSimulator _trafficSimulator;
	private uint _placementIndex;
	private Vector3 _waterPlaneOffset;

	/// <summary>The seed in use: <see cref="RunSeed"/>, or the one drawn at startup.</summary>
	public uint ActiveRunSeed { get; private set; }

	// Called when the node enters the scene tree for the first time.
	public override void _Ready()
	{
		ChunkPool = new List<HillChunk>();
		var sceneChunks = GetTree().GetNodesInGroup("Chunks");

		foreach (var c in sceneChunks)
		{
			if (c is HillChunk)
			{
				((HillChunk)c).ChunkPassed += HandleChunkPassed;
				ChunkPool.Add(c as HillChunk);
			}
		}
		FrontPool = new List<HillChunk>();
		PassedPool = new Queue<HillChunk>();
		FrontPool.AddRange(ChunkPool);

		// Printed so that a run's streets can be reproduced by setting RunSeed.
		ActiveRunSeed = (RunSeed != 0) ? RunSeed : GD.Randi();
		GD.Print($"Run seed {ActiveRunSeed}");
		foreach (HillChunk chunk in ChunkPool.OrderBy(c => c.GlobalPosition.Z))
		{
			PlaceContent(chunk);
		}

		if (WaterPlane != null)
		{
			_waterPlaneOffset = WaterPlane.GlobalPosition - Player.GlobalPosition;
		}

		if (playerController != null)
		{
			playerController.PlayerRespawned += ChunkCycler_PlayerRespawned;
		}

		_trafficSimulator = new TrafficSimulator();
		AddChild(_trafficSimulator);

		if (TrafficPool != null)
		{
			TrafficPool.SetSimulator(_trafficSimulator);
			foreach (var chunk in ChunkPool)
			{
				chunk.InitializeTraffic(TrafficPool);
			}
		}
	}

	public override void _ExitTree()
	{
		// .NET wraps engine values, such as names and arrays, and releases the wrappers through the
		// engine when it finalizes them. The level leaves thousands of them behind. If .NET gets to
		// them while the engine shuts down, the game crashes on quitting, so they are finalized here.
		GC.Collect();
		GC.WaitForPendingFinalizers();
	}

	public TrafficWaypoint FindEntryWaypoint(HillChunk chunk, string laneId)
	{
		foreach (var child in chunk.GetChildren())
		{
			if (child is TrafficWaypoint wp && wp.LaneId == laneId && wp.IsSpawnPoint)
				return wp;
		}
		return null;
	}

	private void HandleChunkPassed(object sender, ChunkPassedEventArgs e)
	{
		MoveChunk(e.PassedChunk);
	}

	// Called every frame. 'delta' is the elapsed time since the previous frame.
	public override void _Process(double delta)
	{
		foreach (var chunk in ChunkPool)
		{
			if (chunk.Occupied && chunk.IsPositionResetChunk)
			{
				var pos = chunk.GlobalPosition;
				var distance = pos.DistanceTo(Vector3.Zero);
				foreach (var c in ChunkPool)
				{
					c.GlobalPosition -= pos;
				}
				Player.GlobalPosition -= pos;
				MoveObstacles(chunk, pos);
			}
		}

		if (WaterPlane != null)
		{
			WaterPlane.GlobalPosition = Player.GlobalPosition + _waterPlaneOffset;
		}
	}

	private void ChunkCycler_PlayerRespawned(object sender, PlayerRespawnArgs e)
	{
		TrafficPool?.ReturnAll();
		ResetChunks();
	}

	/// <summary>
	/// Put the chunks back in an order where the respawn chunk is at the top. Before if the respawn chunk was last there would be no transition chunk in front and they would
	/// start to pop up at the player on chunk exit
	/// </summary>
	public void ResetChunks()
	{
		HillChunk respawnChunk = null;
		List<HillChunk> contentChunks = new List<HillChunk>();
		foreach (var chunk in ChunkPool)
		{
			if (chunk.IsRespawnChunk)
			{
				respawnChunk = chunk;

				var pos = chunk.GlobalPosition;
				var distance = pos.DistanceTo(Vector3.Zero);
				chunk.GlobalPosition -= pos;
				// The player has already been put at this chunk's respawn point.
				Player.GlobalPosition -= pos;
				PlaceContent(chunk);
				chunk.CycleObstacles();
				chunk.Occupied = true;
				chunk.Passed = false;
			}
			else
			{
				contentChunks.Add(chunk);
			}
		}
		var chunkEndPos = respawnChunk.ChunkEnd.GlobalPosition;
		foreach (var contentChunk in contentChunks)
		{
			MoveChunkToPosition(contentChunk, chunkEndPos);
			chunkEndPos = contentChunk.ChunkEnd.GlobalPosition;
			contentChunk.Occupied = false;
			contentChunk.Passed = false;
		}
		this.PassedPool.Clear();

	}

	public bool TryGetNeighborChunk(HillChunk currentChunk, TravelDirection direction, out HillChunk neighborChunk)
	{
		var sortedChunks = ChunkPool.OrderBy(c => c.GlobalPosition.Z).ToArray();
		for (var i = 0; i < sortedChunks.Length; i++)
		{
			if (sortedChunks[i].Name == currentChunk.Name)
			{
				if (direction == TravelDirection.Inbound)
				{
					if (i + 1 <= sortedChunks.Length - 1)
					{
						neighborChunk = sortedChunks[i + 1];
						return true;
					}
				}
				else
				{
					if (i - 1 >= 0)
					{
						neighborChunk = sortedChunks[i - 1];
						return true;
					}
				}
			}
		}
		neighborChunk = null;
		return false;
	}

	void MoveChunk(HillChunk chunk)
	{
		PassedPool.Enqueue(chunk);
		if (PassedPool.Count > 1)
		{
			chunk = PassedPool.Dequeue();
		}
		else { return; }
		var minChunkEnd = FindMinChunkEnd();
		var dist = chunk.ChunkStart.GlobalPosition - minChunkEnd;
		chunk.GlobalPosition = (chunk.GlobalPosition - dist);
		GD.Print($"Moving {chunk.Name} from passed pool to {chunk.GlobalPosition}");
		chunk.Passed = false;
		MoveObstacles(chunk, dist);
		PlaceContent(chunk);
		chunk.CycleObstacles();
	}

	void MoveChunkToPosition(HillChunk chunk, Vector3 position)
	{
		var dist = chunk.ChunkStart.GlobalPosition - position;
		chunk.GlobalPosition = (chunk.GlobalPosition - dist);
		chunk.Passed = false;
		MoveObstacles(chunk, dist);
		PlaceContent(chunk);
		chunk.CycleObstacles();
	}

	// Gives a placed chunk new houses, parked cars, lanes and obstacles. Called before the chunk's
	// CycleObstacles, so that the navigation rebake requested there includes the collision shapes of
	// the houses and the obstacles.
	private void PlaceContent(HillChunk chunk)
	{
		_placementIndex++;
		uint chunkSeed = HouseHash.Combine(ActiveRunSeed, _placementIndex);
		chunk.RegenerateBuildings(chunkSeed);
		chunk.RegenerateStreet(chunkSeed);
		if (ObstaclePool != null)
		{
			chunk.PlaceObstacles(ObstaclePool, chunkSeed);
		}
	}

	Vector3 FindMinChunkEnd()
	{
		var min = Vector3.Zero;
		HillChunk minChunk = null;
		foreach (var c in ChunkPool)
		{
			if (c.ChunkEnd.GlobalPosition.Y < min.Y && c.ChunkEnd.GlobalPosition.Z > min.Z)
			{
				min = c.ChunkEnd.GlobalPosition;
				minChunk = c;
			}
		}
		return min;
	}

	private void MoveObstacles(HillChunk chunk, Vector3 dist)
	{
		var pos = chunk.GlobalPosition;
		var moveableObstacles = GetTree().GetNodesInGroup("MovableObstacles");
		foreach (var moveableObstacle in moveableObstacles)
		{
		}
	}

}

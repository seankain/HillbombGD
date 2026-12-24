using System.Collections.Generic;
using System.Linq;
using Godot;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Obstacles
{
	/// <summary>
	/// The obstacles of the level, created once and shared by its chunks: a chunk that is placed again
	/// returns its obstacles and takes others, which creates no nodes. Stored obstacles are children of
	/// the pool; placed ones are children of their chunk. See docs/obstacles.md.
	/// </summary>
	[GlobalClass]
	public partial class ObstaclePool : Node3D
	{
		/// <summary>The obstacles to place. The root node of each scene implements <see cref="IObstacleType"/>.</summary>
		[Export] public PackedScene[] ObstacleScenes = [];

		/// <summary>Instances created of each scene.</summary>
		[Export(PropertyHint.Range, "1,100,1,or_greater")] public int PoolSize = 30;

		private readonly List<Stock> _stocks = [];
		private readonly Dictionary<Node3D, Stock> _stockOf = [];
		private bool _created;
		private bool _shortageReported;

		public override void _Ready()
		{
			CreateObstacles();
		}

		/// <summary>
		/// Puts a stored obstacle at rest at <paramref name="transform"/>, in world space, as a child of
		/// <paramref name="parent"/>. <paramref name="random"/> picks one of the scenes that may stand at
		/// <paramref name="point"/>. Returns null when no obstacle of them is left.
		/// </summary>
		public Node3D Place(ObstacleSpawnPoint point, ref HouseRandom random, Node parent, Transform3D transform)
		{
			// A ChunkCycler that becomes ready before this node places obstacles already.
			CreateObstacles();

			// Draws a scene, not one of the stored obstacles: their order depends on what has been
			// placed before, and a chunk seed has to give the same obstacles each time.
			List<Stock> matching = _stocks.FindAll(stock => stock.Stored.Count > 0 && stock.Type == point.ObstacleType
				&& (point.Scenes.Length == 0 || point.Scenes.Contains(stock.Scene)));
			if (matching.Count == 0)
			{
				if (!_shortageReported)
				{
					_shortageReported = true;
					GD.PushWarning($"{Name}: no {point.ObstacleType} obstacle left for {point.Name}; raise {nameof(PoolSize)}, or check the point's {nameof(point.Scenes)}.");
				}

				return null;
			}

			List<Node3D> stored = matching[random.Index(matching.Count)].Stored;
			Node3D obstacle = stored[^1];
			stored.RemoveAt(stored.Count - 1);
			obstacle.Reparent(parent, false);
			obstacle.GlobalTransform = transform;
			if (obstacle is RigidBody3D body)
			{
				// It may have been returned in motion, or asleep.
				body.LinearVelocity = Vector3.Zero;
				body.AngularVelocity = Vector3.Zero;
				body.Sleeping = false;
			}

			obstacle.Visible = true;
			obstacle.ProcessMode = ProcessModeEnum.Inherit;
			return obstacle;
		}

		/// <summary>Takes back an obstacle given out by <see cref="Place"/>.</summary>
		public void Return(Node3D obstacle)
		{
			// Disabling a body also takes it out of the physics space.
			obstacle.ProcessMode = ProcessModeEnum.Disabled;
			obstacle.Visible = false;
			obstacle.Reparent(this, false);
			_stockOf[obstacle].Stored.Add(obstacle);
		}

		private void CreateObstacles()
		{
			if (_created)
			{
				return;
			}

			_created = true;
			foreach (PackedScene scene in ObstacleScenes)
			{
				var stock = new Stock { Scene = scene };
				_stocks.Add(stock);

				// An element added in the inspector is empty until a scene is assigned.
				for (int i = 0; scene != null && i < PoolSize; i++)
				{
					Node node = scene.Instantiate();
					if (node is not Node3D obstacle || node is not IObstacleType kind)
					{
						GD.PushError($"{Name}: the root of {scene.ResourcePath} is no obstacle ({nameof(IObstacleType)}).");
						node.Free();
						break;
					}

					stock.Type = kind.ObstacleType;
					_stockOf[obstacle] = stock;
					AddChild(obstacle);
					Return(obstacle);
				}
			}
		}

		/// <summary>The stored obstacles of one scene.</summary>
		private sealed class Stock
		{
			public PackedScene Scene;
			public ObstacleType Type;
			public readonly List<Node3D> Stored = [];
		}
	}
}

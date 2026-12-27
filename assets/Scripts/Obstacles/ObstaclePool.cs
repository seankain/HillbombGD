using System.Collections.Generic;
using Godot;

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
		/// <summary>
		/// The obstacles that the chunks can place. The root node of each scene implements
		/// <see cref="IObstacleType"/>. How many a chunk gets is up to its <see cref="ObstacleBudget"/>s.
		/// </summary>
		[Export] public PackedScene[] ObstacleScenes = [];

		/// <summary>Instances created of each scene.</summary>
		[Export(PropertyHint.Range, "1,100,1,or_greater")] public int PoolSize = 30;

		private readonly List<Stock> _stocks = [];
		private readonly Dictionary<Node3D, Stock> _stockOf = [];
		private bool _created;
		private readonly HashSet<PackedScene> _reported = [];

		public override void _Ready()
		{
			CreateObstacles();
		}

		/// <summary>
		/// Gets the type of the obstacles of <paramref name="scene"/>. Returns false, and warns once, if
		/// the pool has none of them.
		/// </summary>
		public bool TryGetType(PackedScene scene, out ObstacleType type)
		{
			// A ChunkCycler that becomes ready before this node places obstacles already.
			CreateObstacles();
			Stock stock = _stocks.Find(candidate => candidate.Scene == scene);
			type = stock?.Type ?? default;
			if (stock == null)
			{
				WarnOnce(scene, $"has no {scene.ResourcePath}; add it to {nameof(ObstacleScenes)}.");
			}

			return stock != null;
		}

		/// <summary>
		/// Puts a stored obstacle of <paramref name="scene"/> at rest at <paramref name="transform"/>, in
		/// world space, as a child of <paramref name="parent"/>. Returns null when none is left.
		/// </summary>
		public Node3D Place(PackedScene scene, Node parent, Transform3D transform)
		{
			CreateObstacles();
			List<Node3D> stored = _stocks.Find(stock => stock.Scene == scene)?.Stored;
			if (stored == null || stored.Count == 0)
			{
				WarnOnce(scene, $"has no {scene.ResourcePath} left; raise {nameof(PoolSize)}.");
				return null;
			}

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

		private void WarnOnce(PackedScene scene, string problem)
		{
			if (_reported.Add(scene))
			{
				GD.PushWarning($"{Name} {problem}");
			}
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

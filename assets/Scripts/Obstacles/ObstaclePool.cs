using System.Collections.Generic;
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

		private readonly List<Node3D> _stored = [];
		private bool _created;
		private bool _shortageReported;

		public override void _Ready()
		{
			CreateObstacles();
		}

		/// <summary>
		/// Puts a stored obstacle of <paramref name="type"/>, picked by <paramref name="random"/>, at rest
		/// at <paramref name="transform"/>, in world space, as a child of <paramref name="parent"/>.
		/// Returns null when none is left.
		/// </summary>
		public Node3D Place(ObstacleType type, ref HouseRandom random, Node parent, Transform3D transform)
		{
			// A ChunkCycler that becomes ready before this node places obstacles already.
			CreateObstacles();
			List<Node3D> matching = _stored.FindAll(stored => ((IObstacleType)stored).ObstacleType == type);
			if (matching.Count == 0)
			{
				if (!_shortageReported)
				{
					_shortageReported = true;
					GD.PushWarning($"{Name}: no {type} obstacle left for a spawn point; raise {nameof(PoolSize)}.");
				}

				return null;
			}

			Node3D obstacle = matching[random.Index(matching.Count)];
			_stored.Remove(obstacle);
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
			_stored.Add(obstacle);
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
				// An element added in the inspector is empty until a scene is assigned.
				for (int i = 0; scene != null && i < PoolSize; i++)
				{
					Node node = scene.Instantiate();
					if (node is not Node3D obstacle || node is not IObstacleType)
					{
						GD.PushError($"{Name}: the root of {scene.ResourcePath} is no obstacle ({nameof(IObstacleType)}).");
						node.Free();
						break;
					}

					AddChild(obstacle);
					Return(obstacle);
				}
			}
		}
	}
}

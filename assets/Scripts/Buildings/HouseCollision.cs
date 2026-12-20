using System;
using System.Collections.Generic;
using Godot;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Buildings
{
	/// <summary>
	/// Collision of one generated house: a <see cref="StaticBody3D"/> with a pool of box shapes,
	/// each with its own <see cref="BoxShape3D"/>. <see cref="Apply"/> moves and sizes the boxes
	/// for a blueprint; boxes the house does not use are parked far below the lot rather than
	/// disabled, because <c>disabled</c> must be changed deferred inside physics callbacks.
	/// </summary>
	public sealed class HouseCollision
	{
		/// <summary>Name of the body below the lot node.</summary>
		public const string BodyName = "Collision";

		// Parked boxes: tiny and far below the lot, outside every pedestrian corridor.
		private const float ParkedSize = 0.01f;
		private const float ParkedDepth = 500f;

		private static readonly Vector3 _parkedSize = new(ParkedSize, ParkedSize, ParkedSize);
		private static readonly Vector3 _parkedPosition = new(0f, -ParkedDepth, 0f);

		private readonly StaticBody3D _body;
		private readonly List<CollisionShape3D> _shapes = [];
		private readonly List<BoxShape3D> _boxes = [];
		private readonly List<bool> _parked = [];

		/// <summary>
		/// Creates the body as an internal child of <paramref name="lot"/>, without owner, in
		/// <paramref name="obstacleGroup"/> when it is not empty.
		/// </summary>
		public HouseCollision(Node3D lot, int poolSize, string obstacleGroup)
		{
			ArgumentNullException.ThrowIfNull(lot);

			_body = new StaticBody3D { Name = BodyName };
			if (!string.IsNullOrEmpty(obstacleGroup))
			{
				_body.AddToGroup(obstacleGroup);
			}

			lot.AddChild(_body, false, Node.InternalMode.Back);
			for (int i = 0; i < poolSize; i++)
			{
				AddBox();
			}
		}

		public StaticBody3D Body => _body;

		/// <summary>Number of boxes in the pool.</summary>
		public int PoolSize => _shapes.Count;

		/// <summary>Number of boxes the current house uses.</summary>
		public int ActiveCount { get; private set; }

		/// <summary>
		/// Places one box per collider of <paramref name="blueprint"/>, in lot space, and parks
		/// the rest. A blueprint with more colliders than the pool grows the pool.
		/// </summary>
		public void Apply(HouseBlueprint blueprint)
		{
			ArgumentNullException.ThrowIfNull(blueprint);

			IReadOnlyList<BoxCollider> colliders = blueprint.Colliders;
			while (_shapes.Count < colliders.Count)
			{
				AddBox();
			}

			for (int i = 0; i < _shapes.Count; i++)
			{
				if (i < colliders.Count)
				{
					BoxCollider collider = colliders[i];

					// Sized through the shape, never through node scale: the CollisionShape3D
					// reference warns that non-uniform scale does not behave as expected.
					_boxes[i].Size = new Vector3((float)collider.SizeX, (float)collider.SizeY, (float)collider.SizeZ);
					_shapes[i].Position = new Vector3((float)collider.CenterX, (float)collider.CenterY, (float)collider.CenterZ);
					_parked[i] = false;
				}
				else
				{
					Park(i);
				}
			}

			ActiveCount = colliders.Count;
		}

		/// <summary>Parks every box.</summary>
		public void Clear()
		{
			for (int i = 0; i < _shapes.Count; i++)
			{
				Park(i);
			}

			ActiveCount = 0;
		}

		private void AddBox()
		{
			BoxShape3D box = new();
			CollisionShape3D shape = new()
			{
				Name = $"Box{_shapes.Count}",
				Shape = box,
			};
			_body.AddChild(shape);
			_shapes.Add(shape);
			_boxes.Add(box);
			_parked.Add(false);
			Park(_shapes.Count - 1);
		}

		private void Park(int index)
		{
			if (_parked[index])
			{
				return;
			}

			_boxes[index].Size = _parkedSize;
			_shapes[index].Position = _parkedPosition;
			_parked[index] = true;
		}
	}
}

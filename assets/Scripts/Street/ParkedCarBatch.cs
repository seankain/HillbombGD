using System;
using System.Collections.Generic;
using System.Linq;
using Godot;

namespace HillBomb3d.Street
{
	/// <summary>
	/// The parked cars of a <see cref="StreetLayout"/>. Draws them with one
	/// <see cref="MultiMeshInstance3D"/> per mesh of the car's scene, and builds their collision from
	/// its boxes. Once there have been as many cars as the street holds, it creates no nodes any more.
	/// </summary>
	internal sealed class ParkedCarBatch
	{
		// Collision shapes without a car are far below the street rather than disabled, because
		// "disabled" must be changed deferred inside physics callbacks.
		private static readonly Vector3 _unusedPosition = new(0f, -500f, 0f);

		private readonly Node3D _street;
		private readonly StaticBody3D _body;
		private readonly List<Part> _parts = [];
		private readonly List<Aabb> _boxes = [];
		private readonly List<CollisionShape3D> _shapes = [];
		private Transform3D[] _cars = [];

		/// <summary>
		/// Reads the scene of a parked car: its origin lies on the ground below the middle of the car,
		/// the front points to +Z. The nodes are created as children of <paramref name="street"/>.
		/// </summary>
		public ParkedCarBatch(Node3D street, PackedScene scene)
		{
			_street = street;
			Node car = scene.Instantiate();
			foreach (MeshInstance3D mesh in car.FindChildren("*", nameof(MeshInstance3D), true, false).Cast<MeshInstance3D>())
			{
				// The paint of a car is its instance colour.
				var batch = new MultiMesh
				{
					TransformFormat = MultiMesh.TransformFormatEnum.Transform3D,
					UseColors = true,
					Mesh = mesh.Mesh,
				};
				var node = new MultiMeshInstance3D { Name = mesh.Name, Multimesh = batch, MaterialOverride = mesh.GetActiveMaterial(0) };
				street.AddChild(node);
				_parts.Add(new Part(node, TransformBelow(car, mesh)));
			}

			foreach (CollisionShape3D shape in car.FindChildren("*", nameof(CollisionShape3D), true, false).Cast<CollisionShape3D>())
			{
				Vector3 size = (shape.Shape as BoxShape3D)?.Size ??
					throw new InvalidOperationException($"{scene.ResourcePath}: {shape.Name} is no {nameof(BoxShape3D)}.");
				_boxes.Add(TransformBelow(car, shape) * new Aabb(-0.5f * size, size));
			}

			car.Free();
			Width = 2f * _boxes.Max(box => Mathf.Max(box.End.X, -box.Position.X));
			Length = 2f * _boxes.Max(box => Mathf.Max(box.End.Z, -box.Position.Z));
			_body = new StaticBody3D { Name = "ParkedCars" };
			street.AddChild(_body);
		}

		/// <summary>Width of a car, m.</summary>
		public float Width { get; }

		/// <summary>Length of a car, m.</summary>
		public float Length { get; }

		/// <summary>Number of cars on the street.</summary>
		public int Count => _cars.Length;

		/// <summary>Puts cars on the street in place of the present ones.</summary>
		public void Place(IReadOnlyList<ParkedCar> cars, Color[] paints)
		{
			_cars = cars.Select(car => new Transform3D(
				new Basis(Vector3.Up, Mathf.DegToRad(car.TurnDeg)), new Vector3(car.X, 0f, car.Position))).ToArray();
			foreach (Part part in _parts)
			{
				MultiMesh batch = part.Node.Multimesh;
				batch.InstanceCount = Mathf.Max(batch.InstanceCount, _cars.Length);
				batch.VisibleInstanceCount = _cars.Length;
				part.Node.Visible = _cars.Length > 0;
				for (int i = 0; i < _cars.Length; i++)
				{
					batch.SetInstanceTransform(i, _cars[i] * part.Transform);
					batch.SetInstanceColor(i, paints[cars[i].Paint]);
				}
			}

			PlaceShapes();
		}

		/// <summary>
		/// Whether a car stands at a place, given in the space of the street, or closer to it than
		/// <paramref name="margin"/>.
		/// </summary>
		public bool IsTaken(Vector3 position, float margin)
		{
			return _cars.Any(car =>
			{
				Vector3 fromCar = car.AffineInverse() * position;
				return Mathf.Abs(fromCar.X) < (0.5f * Width) + margin && Mathf.Abs(fromCar.Z) < (0.5f * Length) + margin;
			});
		}

		private void PlaceShapes()
		{
			while (_shapes.Count < _cars.Length * _boxes.Count)
			{
				var shape = new CollisionShape3D { Name = $"Shape{_shapes.Count}", Shape = new ConvexPolygonShape3D() };
				_shapes.Add(shape);
				_body.AddChild(shape);
			}

			for (int i = 0; i < _shapes.Count; i++)
			{
				int car = i / _boxes.Count;
				if (car < _cars.Length)
				{
					((ConvexPolygonShape3D)_shapes[i].Shape).Points = GetHull(_cars[car], _boxes[i % _boxes.Count]);
				}

				_shapes[i].Position = car < _cars.Length ? Vector3.Zero : _unusedPosition;
			}
		}

		/// <summary>
		/// The corners of a box of a car. The box leans up the hill, so that its sides are upright: the
		/// board takes surfaces up to 75° for floor, and the upper side of a box at a right angle to the
		/// slope of 17° would be one that it rolls up.
		/// </summary>
		private Vector3[] GetHull(Transform3D car, Aabb box)
		{
			Vector3 up = _street.GlobalBasis.Orthonormalized().Transposed() * Vector3.Up;
			var lean = new Vector3(up.X / up.Y, 0f, up.Z / up.Y);
			float middle = box.GetCenter().Y;
			var corners = new Vector3[8];
			for (int i = 0; i < corners.Length; i++)
			{
				Vector3 corner = box.GetEndpoint(i);
				corners[i] = (car * corner) + ((corner.Y - middle) * lean);
			}

			return corners;
		}

		private static Transform3D TransformBelow(Node ancestor, Node3D node)
		{
			Transform3D transform = node.Transform;
			for (Node parent = node.GetParent(); parent != ancestor; parent = parent.GetParent())
			{
				transform = ((parent as Node3D)?.Transform ?? Transform3D.Identity) * transform;
			}

			return transform;
		}

		/// <summary>A mesh of the car's scene, with the node that draws it for all cars.</summary>
		private readonly record struct Part(MultiMeshInstance3D Node, Transform3D Transform);
	}
}

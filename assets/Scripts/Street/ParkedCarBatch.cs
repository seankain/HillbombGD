using System;
using System.Collections.Generic;
using System.Linq;
using Godot;

namespace HillBomb3d.Street
{
	/// <summary>
	/// The parked cars of a <see cref="StreetLayout"/>. Draws the cars of each scene with one
	/// <see cref="MultiMeshInstance3D"/> per mesh, and builds their collision from the boxes of the
	/// scene. Once there have been as many cars as the street holds, it creates no nodes any more.
	/// </summary>
	internal sealed class ParkedCarBatch
	{
		// Collision shapes without a car are far below the street rather than disabled, because
		// "disabled" must be changed deferred inside physics callbacks.
		private static readonly Vector3 _unusedPosition = new(0f, -500f, 0f);

		private readonly StaticBody3D _body;
		private readonly Model[] _models;
		private readonly List<CollisionShape3D> _shapes = [];
		private Car[] _cars = [];

		/// <summary>
		/// Reads the scenes of the parked cars: the origin lies on the ground below the middle of the car,
		/// the front points to +Z. The nodes are created as children of <paramref name="street"/>.
		/// </summary>
		public ParkedCarBatch(Node3D street, IEnumerable<PackedScene> scenes)
		{
			_models = scenes.Select(scene => ReadModel(street, scene)).ToArray();
			if (_models.Length == 0)
			{
				throw new InvalidOperationException($"{street.GetPath()}: {nameof(StreetLayout.ParkedCars)} is empty.");
			}

			Sizes = _models.Select(model => model.Size).ToArray();
			_body = new StaticBody3D { Name = "ParkedCars" };
			street.AddChild(_body);
		}

		/// <summary>The size of the car of each scene.</summary>
		public IReadOnlyList<VehicleSize> Sizes { get; }

		/// <summary>Number of cars on the street.</summary>
		public int Count => _cars.Length;

		/// <summary>Puts cars on the street in place of the present ones.</summary>
		public void Place(IReadOnlyList<ParkedCar> cars, Color[] paints)
		{
			_cars = cars.Select(car => new Car(_models[car.Vehicle], paints[car.Paint], new Transform3D(
				new Basis(Vector3.Up, Mathf.DegToRad(car.TurnDeg)), new Vector3(car.X, 0f, car.Position)))).ToArray();
			foreach (Model model in _models)
			{
				Draw(model, Array.FindAll(_cars, car => car.Model == model));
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
				Vector3 fromCar = car.Transform.AffineInverse() * position;
				VehicleSize size = car.Model.Size;
				return Mathf.Abs(fromCar.X) < (0.5f * size.Width) + margin && Mathf.Abs(fromCar.Z) < (0.5f * size.Length) + margin;
			});
		}

		private static Model ReadModel(Node3D street, PackedScene scene)
		{
			Node car = scene.Instantiate();
			var parts = new List<Part>();

			// The wheels of a car can share a mesh, which then takes one batch for all of them.
			foreach (IGrouping<(Mesh Mesh, Material Material), MeshInstance3D> meshes in car
				.FindChildren("*", nameof(MeshInstance3D), true, false).Cast<MeshInstance3D>()
				.GroupBy(mesh => (mesh.Mesh, mesh.GetActiveMaterial(0))))
			{
				// The paint of a car is its instance colour.
				var batch = new MultiMesh
				{
					TransformFormat = MultiMesh.TransformFormatEnum.Transform3D,
					UseColors = true,
					Mesh = meshes.Key.Mesh,
				};
				var node = new MultiMeshInstance3D
				{
					Name = $"{car.Name}{meshes.First().Name}",
					Multimesh = batch,
					MaterialOverride = meshes.Key.Material,
				};
				street.AddChild(node);
				parts.Add(new Part(node, meshes.Select(mesh => TransformBelow(car, mesh)).ToArray()));
			}

			var boxes = new List<Aabb>();
			foreach (CollisionShape3D shape in car.FindChildren("*", nameof(CollisionShape3D), true, false).Cast<CollisionShape3D>())
			{
				Vector3 size = (shape.Shape as BoxShape3D)?.Size ??
					throw new InvalidOperationException($"{scene.ResourcePath}: {shape.Name} is no {nameof(BoxShape3D)}.");
				boxes.Add(TransformBelow(car, shape) * new Aabb(-0.5f * size, size));
			}

			car.Free();
			return new Model(parts, boxes, new VehicleSize(
				2f * boxes.Max(box => Mathf.Max(box.End.Z, -box.Position.Z)),
				2f * boxes.Max(box => Mathf.Max(box.End.X, -box.Position.X))));
		}

		private static void Draw(Model model, Car[] cars)
		{
			foreach (Part part in model.Parts)
			{
				MultiMesh batch = part.Node.Multimesh;
				int count = cars.Length * part.Transforms.Length;
				batch.InstanceCount = Mathf.Max(batch.InstanceCount, count);
				batch.VisibleInstanceCount = count;
				part.Node.Visible = count > 0;
				for (int i = 0; i < count; i++)
				{
					Car car = cars[i / part.Transforms.Length];
					batch.SetInstanceTransform(i, car.Transform * part.Transforms[i % part.Transforms.Length]);
					batch.SetInstanceColor(i, car.Paint);
				}
			}
		}

		private void PlaceShapes()
		{
			int count = 0;
			foreach (Car car in _cars)
			{
				foreach (Aabb box in car.Model.Boxes)
				{
					if (count == _shapes.Count)
					{
						_shapes.Add(new CollisionShape3D { Name = $"Shape{count}", Shape = new ConvexPolygonShape3D() });
						_body.AddChild(_shapes[count]);
					}

					((ConvexPolygonShape3D)_shapes[count].Shape).Points = GetHull(car.Transform, box);
					_shapes[count].Position = Vector3.Zero;
					count++;
				}
			}

			foreach (CollisionShape3D unused in _shapes.Skip(count))
			{
				unused.Position = _unusedPosition;
			}
		}

		/// <summary>The corners of a box of a car.</summary>
		private static Vector3[] GetHull(Transform3D car, Aabb box)
		{
			return Enumerable.Range(0, 8).Select(corner => car * box.GetEndpoint(corner)).ToArray();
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

		/// <summary>What the scene of a car holds.</summary>
		private sealed record Model(IReadOnlyList<Part> Parts, IReadOnlyList<Aabb> Boxes, VehicleSize Size);

		/// <summary>A mesh of a scene: the node that draws it for all cars, and where it is in a car, once or more.</summary>
		private readonly record struct Part(MultiMeshInstance3D Node, Transform3D[] Transforms);

		/// <summary>A car on the street.</summary>
		private readonly record struct Car(Model Model, Color Paint, Transform3D Transform);
	}
}

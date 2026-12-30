using System;
using System.Linq;
using Godot;

namespace HillBomb3d.Street
{
	/// <summary>
	/// A grindable on the kerb of a <see cref="StreetLayout"/>, such as a rail. Wherever it is put, it keeps
	/// the height above the road and the slope that it has in the scene.
	/// </summary>
	internal sealed class StreetGrindable
	{
		private readonly StreetLayout _street;
		private readonly Node3D _node;

		// In the scene, in the space of the street.
		private readonly Transform3D _transform;
		private readonly Vector3 _middle;

		/// <param name="street">The street.</param>
		/// <param name="node">The grindable, in its place in the scene.</param>
		public StreetGrindable(StreetLayout street, Node3D node)
		{
			_street = street;
			_node = node;
			_transform = street.GlobalTransform.AffineInverse() * node.GlobalTransform;

			Path3D path = BoardController.FindGrindPath(node) ??
				throw new InvalidOperationException($"{node.GetPath()} has no {nameof(Path3D)} to grind along.");
			Vector3[] line = path.Curve.GetBakedPoints().Select(point => street.ToLocal(path.ToGlobal(point))).ToArray();
			float from = line.Min(point => point.Z);
			float to = line.Max(point => point.Z);
			Length = to - from;
			_middle = new Vector3(line.Average(point => point.X), 0f, 0.5f * (from + to));
		}

		/// <summary>Length of the line that is ridden, along the street.</summary>
		public float Length { get; }

		/// <summary>Puts the middle of the grindable at a place on the street.</summary>
		/// <param name="x">Distance from the middle of the street toward the oncoming side, m.</param>
		/// <param name="position">Distance down the street, m.</param>
		public void Place(float x, float position)
		{
			_node.GlobalTransform = _street.GlobalTransform * _transform.Translated(new Vector3(x, 0f, position) - _middle);
		}
	}
}

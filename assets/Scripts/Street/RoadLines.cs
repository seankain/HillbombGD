using System.Collections.Generic;
using Godot;

namespace HillBomb3d.Street
{
	/// <summary>
	/// Straight lines of one colour, painted on the road of a <see cref="StreetLayout"/>. Queue them
	/// with <see cref="Add"/>, then paint them with <see cref="Commit"/>.
	/// </summary>
	internal sealed class RoadLines
	{
		// Above the road, so that the two do not flicker.
		private const float Height = 0.02f;

		private readonly MultiMesh _lines;
		private readonly MultiMeshInstance3D _node;
		private readonly List<Transform3D> _queue = [];

		/// <summary>Creates the node that draws the lines as a child of <paramref name="street"/>.</summary>
		public RoadLines(Node3D street, string name, Material material)
		{
			_lines = new MultiMesh
			{
				TransformFormat = MultiMesh.TransformFormatEnum.Transform3D,
				Mesh = new PlaneMesh { Size = Vector2.One, Material = material },
			};
			_node = new MultiMeshInstance3D
			{
				Name = name,
				Multimesh = _lines,
				CastShadow = GeometryInstance3D.ShadowCastingSetting.Off,
			};
			street.AddChild(_node);
		}

		/// <summary>
		/// Queues a line from one point of the road to another. X of the points runs across the
		/// street, Y down it.
		/// </summary>
		public void Add(Vector2 from, Vector2 to, float width)
		{
			Vector2 middle = 0.5f * (from + to);
			Vector2 along = to - from;
			Vector2 across = along.Orthogonal().Normalized() * width;
			var basis = new Basis(new Vector3(across.X, 0f, across.Y), Vector3.Up, new Vector3(along.X, 0f, along.Y));
			_queue.Add(new Transform3D(basis, new Vector3(middle.X, Height, middle.Y)));
		}

		/// <summary>Paints the queued lines in place of the present ones.</summary>
		public void Commit()
		{
			_lines.InstanceCount = Mathf.Max(_lines.InstanceCount, _queue.Count);
			_lines.VisibleInstanceCount = _queue.Count;
			_node.Visible = _queue.Count > 0;
			for (int i = 0; i < _queue.Count; i++)
			{
				_lines.SetInstanceTransform(i, _queue[i]);
			}

			_queue.Clear();
		}
	}
}

using System;
using System.Collections.Generic;
using Godot;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Buildings
{
	/// <summary>
	/// Draws houses with one <see cref="MultiMeshInstance3D"/> per catalog part. Queue houses
	/// with <see cref="AddHouse"/>, then upload them with <see cref="Commit"/>.
	/// </summary>
	public sealed class HousePartBatches
	{
		// When a part needs more instances than its MultiMesh holds, the MultiMesh grows to this
		// multiple of the need, so that later commits rarely reallocate it.
		private const float GrowthFactor = 1.25f;

		// Smallest queue of a part that holds an instance.
		private const int MinimumQueue = 16;

		// Floats per instance in MultiMesh.Buffer: the transform as a row-major 3 x 4 matrix
		// (X.x, Y.x, Z.x, origin.x, X.y, ..., origin.z), then the custom data if the MultiMesh
		// uses it. Checked in the engine by reading the buffer back after SetInstanceTransform
		// and SetInstanceCustomData.
		private const int TransformFloats = 12;
		private const int CustomDataFloats = 4;

		private readonly MultiMeshInstance3D[] _nodes;
		private readonly int[] _strides;
		private readonly Affine[] _partTransforms;

		// Per part, the queued instances in the layout of MultiMesh.Buffer. After a commit the
		// array holds as many instances as the MultiMesh, the size MultiMesh.Buffer requires.
		private readonly float[][] _queues;
		private readonly int[] _counts;

		/// <summary>Creates the MultiMesh nodes as children of <paramref name="parent"/>, without owner.</summary>
		public HousePartBatches(HousePartSet parts, Node parent, Node.InternalMode internalMode = Node.InternalMode.Disabled)
		{
			ArgumentNullException.ThrowIfNull(parts);
			ArgumentNullException.ThrowIfNull(parent);

			Parts = parts;
			int count = parts.Parts.Count;
			_nodes = new MultiMeshInstance3D[count];
			_strides = new int[count];
			_partTransforms = new Affine[count];
			_queues = new float[count][];
			_counts = new int[count];
			for (int i = 0; i < count; i++)
			{
				HousePart part = parts.Parts[i];

				// The class reference requires use_custom_data to be set while instance_count is 0.
				MultiMesh multiMesh = new()
				{
					TransformFormat = MultiMesh.TransformFormatEnum.Transform3D,
					UseCustomData = part.UsesPaint,
					Mesh = part.Mesh,
				};
				MultiMeshInstance3D node = new()
				{
					Name = part.Name,
					Multimesh = multiMesh,
					MaterialOverride = part.Material,
				};
				parent.AddChild(node, false, internalMode);
				_nodes[i] = node;
				_strides[i] = part.UsesPaint ? TransformFloats + CustomDataFloats : TransformFloats;
				_partTransforms[i] = Affine.FromTransform(part.Transform);
				_queues[i] = [];
			}
		}

		public HousePartSet Parts { get; }

		/// <summary>One node per part, in the order of <see cref="HousePartSet.Parts"/>.</summary>
		public IReadOnlyList<MultiMeshInstance3D> Nodes => _nodes;

		/// <summary>Number of queued instances of a part.</summary>
		public int CountOf(HousePart part) => _counts[part.Index];

		/// <summary>Number of instances the part's MultiMesh holds.</summary>
		public int CapacityOf(HousePart part) => _nodes[part.Index].Multimesh.InstanceCount;

		/// <summary>Removes all queued houses. The drawn houses stay until <see cref="Commit"/>.</summary>
		public void Clear()
		{
			Array.Clear(_counts);
		}

		/// <summary>
		/// Queues the pieces of a house. <paramref name="lotTransform"/> maps lot space to the
		/// space of the parent node.
		/// </summary>
		public void AddHouse(HouseBlueprint blueprint, in Transform3D lotTransform)
		{
			ArgumentNullException.ThrowIfNull(blueprint);

			// INSTANCE_CUSTOM of the paint shader: the body and trim cells.
			float body = HousePaint.EncodeCell(blueprint.Paint.Body);
			float trim = HousePaint.EncodeCell(blueprint.Paint.Trim);
			Affine lot = Affine.FromTransform(lotTransform);
			IReadOnlyList<PiecePlacement> pieces = blueprint.Pieces;
			for (int i = 0; i < pieces.Count; i++)
			{
				PiecePlacement piece = pieces[i];
				Affine pieceTransform = Affine.Multiply(lot, Affine.FromPlacement(piece));
				foreach (HousePart part in Parts.PartsOf(piece.Piece))
				{
					int index = part.Index;
					int stride = _strides[index];
					int count = _counts[index];
					float[] queue = Reserve(index, count + 1);
					int offset = count * stride;
					Affine.Multiply(pieceTransform, _partTransforms[index]).Write(queue, offset);
					if (stride > TransformFloats)
					{
						queue[offset + TransformFloats] = body;
						queue[offset + TransformFloats + 1] = trim;
						queue[offset + TransformFloats + 2] = 0f;
						queue[offset + TransformFloats + 3] = 0f;
					}

					_counts[index] = count + 1;
				}
			}
		}

		/// <summary>
		/// Sets the culling box of every part, in the space of the parent node. The engine then
		/// skips computing it from the instances. An empty box restores the computed one.
		/// </summary>
		public void SetCustomAabb(Aabb aabb)
		{
			foreach (MultiMeshInstance3D node in _nodes)
			{
				node.Multimesh.CustomAabb = aabb;
			}
		}

		/// <summary>
		/// Uploads the queued instances, one buffer per part, and hides the rest and the parts
		/// without instances. A part whose MultiMesh is too small grows to
		/// <see cref="GrowthFactor"/> times the need, which reallocates it.
		/// </summary>
		public void Commit()
		{
			for (int i = 0; i < _nodes.Length; i++)
			{
				MultiMesh multiMesh = _nodes[i].Multimesh;
				int count = _counts[i];
				int capacity = multiMesh.InstanceCount;
				if (count > capacity)
				{
					capacity = (int)MathF.Ceiling(count * GrowthFactor);
					multiMesh.InstanceCount = capacity;
				}

				float[] queue = _queues[i];
				if (queue.Length != capacity * _strides[i])
				{
					// Keeps the queued instances.
					Array.Resize(ref queue, capacity * _strides[i]);
					_queues[i] = queue;
				}

				// Instances past count keep older data; visible_instance_count hides them.
				if (capacity > 0)
				{
					multiMesh.Buffer = queue;
				}

				multiMesh.VisibleInstanceCount = count;

				// Hidden while empty: a MultiMesh without visible instances still passes culling
				// and counts as a rendered object.
				_nodes[i].Visible = count > 0;
			}
		}

		/// <summary>Removes the nodes from the tree and frees them.</summary>
		public void FreeNodes()
		{
			foreach (MultiMeshInstance3D node in _nodes)
			{
				node.GetParent()?.RemoveChild(node);
				node.QueueFree();
			}
		}

		// The part's queue with room for the given number of instances. It doubles while houses
		// are queued; Commit then sizes it to the MultiMesh.
		private float[] Reserve(int index, int instances)
		{
			float[] queue = _queues[index];
			int stride = _strides[index];
			if (queue.Length < instances * stride)
			{
				int length = Math.Max(Math.Max(instances, 2 * (queue.Length / stride)), MinimumQueue);
				Array.Resize(ref queue, length * stride);
				_queues[index] = queue;
			}

			return queue;
		}

		// An affine transform as the rows of its 3 x 4 matrix: basis row, then origin component.
		// Instances are composed with it rather than with Transform3D because Godot's C# math
		// types run unoptimized in games started from the editor, where they took most of the
		// time of a chunk regeneration. The products use the operation order of Transform3D and
		// Basis, so both give the same floats.
		private readonly struct Affine
		{
			private readonly float _m00, _m01, _m02, _m03;
			private readonly float _m10, _m11, _m12, _m13;
			private readonly float _m20, _m21, _m22, _m23;

			private Affine(
				float m00, float m01, float m02, float m03,
				float m10, float m11, float m12, float m13,
				float m20, float m21, float m22, float m23)
			{
				_m00 = m00;
				_m01 = m01;
				_m02 = m02;
				_m03 = m03;
				_m10 = m10;
				_m11 = m11;
				_m12 = m12;
				_m13 = m13;
				_m20 = m20;
				_m21 = m21;
				_m22 = m22;
				_m23 = m23;
			}

			public static Affine FromTransform(in Transform3D transform)
			{
				Basis basis = transform.Basis;
				Vector3 origin = transform.Origin;
				return new Affine(
					basis.Row0.X, basis.Row0.Y, basis.Row0.Z, origin.X,
					basis.Row1.X, basis.Row1.Y, basis.Row1.Z, origin.Y,
					basis.Row2.X, basis.Row2.Y, basis.Row2.Z, origin.Z);
			}

			// T(position) · R_y(yaw) · S(scale) of a placement, in lot space: the product of
			// Basis(Vector3.Up, yaw) and Basis.FromScale(scale) without its zero terms.
			public static Affine FromPlacement(in PiecePlacement piece)
			{
				(float sin, float cos) = Mathf.SinCos((float)piece.Yaw);
				float scaleX = (float)piece.ScaleX;
				float scaleY = (float)piece.ScaleY;
				float scaleZ = (float)piece.ScaleZ;
				return new Affine(
					cos * scaleX, 0f, sin * scaleZ, (float)piece.X,
					0f, scaleY, 0f, (float)piece.Y,
					-sin * scaleX, 0f, cos * scaleZ, (float)piece.Z);
			}

			// a · b: the basis product, and a applied to the origin of b.
			public static Affine Multiply(in Affine a, in Affine b)
			{
				return new Affine(
					(a._m00 * b._m00) + (a._m01 * b._m10) + (a._m02 * b._m20),
					(a._m00 * b._m01) + (a._m01 * b._m11) + (a._m02 * b._m21),
					(a._m00 * b._m02) + (a._m01 * b._m12) + (a._m02 * b._m22),
					(a._m00 * b._m03) + (a._m01 * b._m13) + (a._m02 * b._m23) + a._m03,
					(a._m10 * b._m00) + (a._m11 * b._m10) + (a._m12 * b._m20),
					(a._m10 * b._m01) + (a._m11 * b._m11) + (a._m12 * b._m21),
					(a._m10 * b._m02) + (a._m11 * b._m12) + (a._m12 * b._m22),
					(a._m10 * b._m03) + (a._m11 * b._m13) + (a._m12 * b._m23) + a._m13,
					(a._m20 * b._m00) + (a._m21 * b._m10) + (a._m22 * b._m20),
					(a._m20 * b._m01) + (a._m21 * b._m11) + (a._m22 * b._m21),
					(a._m20 * b._m02) + (a._m21 * b._m12) + (a._m22 * b._m22),
					(a._m20 * b._m03) + (a._m21 * b._m13) + (a._m22 * b._m23) + a._m23);
			}

			public void Write(float[] buffer, int offset)
			{
				buffer[offset] = _m00;
				buffer[offset + 1] = _m01;
				buffer[offset + 2] = _m02;
				buffer[offset + 3] = _m03;
				buffer[offset + 4] = _m10;
				buffer[offset + 5] = _m11;
				buffer[offset + 6] = _m12;
				buffer[offset + 7] = _m13;
				buffer[offset + 8] = _m20;
				buffer[offset + 9] = _m21;
				buffer[offset + 10] = _m22;
				buffer[offset + 11] = _m23;
			}
		}
	}
}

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
		private readonly MultiMeshInstance3D[] _nodes;
		private readonly List<Transform3D>[] _transforms;
		private readonly List<Color>[] _paint;

		/// <summary>Creates the MultiMesh nodes as children of <paramref name="parent"/>, without owner.</summary>
		public HousePartBatches(HousePartSet parts, Node parent, Node.InternalMode internalMode = Node.InternalMode.Disabled)
		{
			ArgumentNullException.ThrowIfNull(parts);
			ArgumentNullException.ThrowIfNull(parent);

			Parts = parts;
			int count = parts.Parts.Count;
			_nodes = new MultiMeshInstance3D[count];
			_transforms = new List<Transform3D>[count];
			_paint = new List<Color>[count];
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
				_transforms[i] = [];

				// Null for parts without paint.
				_paint[i] = part.UsesPaint ? [] : null;
			}
		}

		public HousePartSet Parts { get; }

		/// <summary>One node per part, in the order of <see cref="HousePartSet.Parts"/>.</summary>
		public IReadOnlyList<MultiMeshInstance3D> Nodes => _nodes;

		/// <summary>Number of queued instances of a part.</summary>
		public int CountOf(HousePart part) => _transforms[part.Index].Count;

		/// <summary>Removes all queued houses. The drawn houses stay until <see cref="Commit"/>.</summary>
		public void Clear()
		{
			for (int i = 0; i < _transforms.Length; i++)
			{
				_transforms[i].Clear();
				_paint[i]?.Clear();
			}
		}

		/// <summary>
		/// Queues the pieces of a house. <paramref name="lotTransform"/> maps lot space to the
		/// space of the parent node.
		/// </summary>
		public void AddHouse(HouseBlueprint blueprint, in Transform3D lotTransform)
		{
			ArgumentNullException.ThrowIfNull(blueprint);

			Color paint = new(HousePaint.EncodeCell(blueprint.Paint.Body), HousePaint.EncodeCell(blueprint.Paint.Trim), 0f, 0f);
			IReadOnlyList<PiecePlacement> pieces = blueprint.Pieces;
			for (int i = 0; i < pieces.Count; i++)
			{
				PiecePlacement piece = pieces[i];
				Transform3D pieceTransform = lotTransform * PlacementTransform(piece);
				foreach (HousePart part in Parts.PartsOf(piece.Piece))
				{
					_transforms[part.Index].Add(pieceTransform * part.Transform);
					_paint[part.Index]?.Add(paint);
				}
			}
		}

		/// <summary>
		/// Writes the queued instances and hides the rest. A part's buffer grows when it is too
		/// small, which reallocates it.
		/// </summary>
		public void Commit()
		{
			for (int i = 0; i < _nodes.Length; i++)
			{
				MultiMesh multiMesh = _nodes[i].Multimesh;
				List<Transform3D> transforms = _transforms[i];
				List<Color> paint = _paint[i];
				int count = transforms.Count;
				if (multiMesh.InstanceCount < count)
				{
					multiMesh.InstanceCount = count;
				}

				for (int k = 0; k < count; k++)
				{
					multiMesh.SetInstanceTransform(k, transforms[k]);
					if (paint != null)
					{
						multiMesh.SetInstanceCustomData(k, paint[k]);
					}
				}

				multiMesh.VisibleInstanceCount = count;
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

		/// <summary>T(pos) · R_y(yaw) · S(scale) of a placement, in lot space.</summary>
		public static Transform3D PlacementTransform(in PiecePlacement piece)
		{
			Basis basis = new Basis(Vector3.Up, (float)piece.Yaw)
				* Basis.FromScale(new Vector3((float)piece.ScaleX, (float)piece.ScaleY, (float)piece.ScaleZ));
			return new Transform3D(basis, new Vector3((float)piece.X, (float)piece.Y, (float)piece.Z));
		}
	}
}

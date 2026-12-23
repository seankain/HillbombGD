using System;
using System.Collections.Generic;
using Godot;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Buildings
{
	/// <summary>A mesh of a catalog piece, ready to be instanced.</summary>
	public sealed class HousePart
	{
		internal HousePart(int index, PieceId piece, string name, Mesh mesh, Transform3D transform, Material material, bool usesPaint)
		{
			Index = index;
			Piece = piece;
			Name = name;
			Mesh = mesh;
			Transform = transform;
			Material = material;
			UsesPaint = usesPaint;
		}

		/// <summary>Position in <see cref="HousePartSet.Parts"/>.</summary>
		public int Index { get; }

		public PieceId Piece { get; }

		/// <summary>Piece name and part label, for example "WindowSash".</summary>
		public string Name { get; }

		public Mesh Mesh { get; }

		/// <summary>Adapter · node transform: from mesh space to piece space.</summary>
		public Transform3D Transform { get; }

		/// <summary>Material of every surface; null keeps the materials imported with the mesh.</summary>
		public Material Material { get; }

		/// <summary>
		/// Whether instances carry paint in INSTANCE_CUSTOM: true when <see cref="Material"/> has the
		/// shader of the catalog's paint material.
		/// </summary>
		public bool UsesPaint { get; }
	}

	/// <summary>The parts of a <see cref="HousePieceCatalog"/>, grouped by piece.</summary>
	public sealed class HousePartSet
	{
		private readonly HousePart[] _parts;
		private readonly HousePart[][] _partsByPiece;

		private HousePartSet(HousePart[] parts, HousePart[][] partsByPiece)
		{
			_parts = parts;
			_partsByPiece = partsByPiece;
		}

		public IReadOnlyList<HousePart> Parts => _parts;

		/// <summary>The parts a placement of <paramref name="piece"/> is drawn with.</summary>
		public ReadOnlySpan<HousePart> PartsOf(PieceId piece) => _partsByPiece[(int)piece];

		/// <summary>
		/// Instantiates each source scene once and reads the mesh, transform and material of
		/// every part. Every <see cref="PieceId"/> needs exactly one catalog entry with at least
		/// one part, because the generator can emit any piece.
		/// </summary>
		/// <exception cref="InvalidOperationException">The catalog is incomplete or invalid.</exception>
		public static HousePartSet Compile(HousePieceCatalog catalog)
		{
			ArgumentNullException.ThrowIfNull(catalog);

			var pieceIds = Enum.GetValues<PieceId>();
			var partsByPiece = new List<HousePart>[pieceIds.Length];
			List<HousePart> parts = [];
			HashSet<string> names = [];
			for (int i = 0; i < catalog.Pieces.Count; i++)
			{
				HousePieceDef def = catalog.Pieces[i]
					?? throw new InvalidOperationException($"Catalog entry {i} is empty.");

				int pieceIndex = (int)def.Piece;
				if ((pieceIndex < 0) || (pieceIndex >= pieceIds.Length))
				{
					throw new InvalidOperationException($"Catalog entry {i} names an unknown piece {pieceIndex}.");
				}

				if (partsByPiece[pieceIndex] != null)
				{
					throw new InvalidOperationException($"The catalog lists piece {def.Piece} twice.");
				}

				partsByPiece[pieceIndex] = [];
				AddParts(catalog, def, partsByPiece[pieceIndex], parts, names);
			}

			var partArrays = new HousePart[pieceIds.Length][];
			foreach (PieceId piece in pieceIds)
			{
				List<HousePart> pieceParts = partsByPiece[(int)piece];
				if ((pieceParts == null) || (pieceParts.Count == 0))
				{
					throw new InvalidOperationException($"The catalog has no part for piece {piece}.");
				}

				partArrays[(int)piece] = pieceParts.ToArray();
			}

			return new HousePartSet(parts.ToArray(), partArrays);
		}

		private static void AddParts(HousePieceCatalog catalog, HousePieceDef def, List<HousePart> pieceParts, List<HousePart> parts, HashSet<string> names)
		{
			if (def.Source == null)
			{
				throw new InvalidOperationException($"Piece {def.Piece} has no source scene.");
			}

			Node root = def.Source.Instantiate();
			try
			{
				foreach (HousePartDef partDef in def.Parts)
				{
					if (partDef == null)
					{
						throw new InvalidOperationException($"Piece {def.Piece} has an empty part.");
					}

					MeshInstance3D meshNode = root.GetNodeOrNull<MeshInstance3D>(partDef.MeshNode);
					if (meshNode?.Mesh == null)
					{
						throw new InvalidOperationException(
							$"Piece {def.Piece}: {def.Source.ResourcePath} has no MeshInstance3D with a mesh at \"{partDef.MeshNode}\".");
					}

					string name = def.Piece.ToString() + partDef.Label;
					if (!names.Add(name))
					{
						throw new InvalidOperationException($"Piece {def.Piece}: part name {name} is used twice; give the parts distinct labels.");
					}

					Material material = MaterialOf(catalog, def, partDef);
					HousePart part = new(
						parts.Count,
						def.Piece,
						name,
						meshNode.Mesh,
						def.Adapter * TransformInScene(meshNode, root),
						material,
						IsPaint(catalog, material));
					parts.Add(part);
					pieceParts.Add(part);
				}
			}
			finally
			{
				root.Free();
			}
		}

		private static Material MaterialOf(HousePieceCatalog catalog, HousePieceDef def, HousePartDef partDef)
		{
			return partDef.Shading switch
			{
				HousePartShading.Paint => catalog.PaintMaterial
					?? throw new InvalidOperationException($"Piece {def.Piece}: the catalog has no paint material."),
				HousePartShading.Override => partDef.MaterialOverride
					?? throw new InvalidOperationException($"Piece {def.Piece}: part \"{partDef.MeshNode}\" has no material override."),
				_ => null,
			};
		}

		// Parts may override the paint material with another one of the same shader.
		private static bool IsPaint(HousePieceCatalog catalog, Material material)
		{
			return material is ShaderMaterial shaderMaterial
				&& catalog.PaintMaterial is ShaderMaterial paint
				&& shaderMaterial.Shader == paint.Shader;
		}

		// Transform from the node's space to the space the scene root is placed in.
		private static Transform3D TransformInScene(Node3D node, Node root)
		{
			Transform3D transform = node.Transform;
			for (Node parent = node.GetParent(); parent != null; parent = parent.GetParent())
			{
				if (parent is Node3D parent3D)
				{
					transform = parent3D.Transform * transform;
				}

				if (parent == root)
				{
					break;
				}
			}

			return transform;
		}
	}
}

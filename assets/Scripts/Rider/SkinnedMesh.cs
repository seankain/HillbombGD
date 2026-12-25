using System;
using System.Collections.Generic;
using System.Linq;
using Godot;

namespace HillBomb3d.Rider
{
	/// <summary>A vertex of a skinned mesh, with the binds that move it.</summary>
	internal readonly struct SkinnedVertex
	{
		public SkinnedVertex(Vector3 position, (int Bind, float Weight)[] influences)
		{
			Position = position;
			Influences = influences;
		}

		/// <summary>Place in the mesh.</summary>
		public Vector3 Position { get; }

		/// <summary>The binds that move the vertex, the strongest first.</summary>
		public (int Bind, float Weight)[] Influences { get; }
	}

	/// <summary>The vertices of a character's mesh and how the bones of its skeleton carry them.</summary>
	internal sealed class SkinnedMesh
	{
		private SkinnedMesh(int[] bindBones, Transform3D[] bindPoses, List<SkinnedVertex> vertices)
		{
			BindBones = bindBones;
			BindPoses = bindPoses;
			Vertices = vertices;
		}

		/// <summary>The bone of each bind, or -1 if the skeleton does not have it.</summary>
		public int[] BindBones { get; }

		/// <summary>From the mesh to the frame of the bone, per bind.</summary>
		public Transform3D[] BindPoses { get; }

		public IReadOnlyList<SkinnedVertex> Vertices { get; }

		/// <summary>Reads the first skinned mesh under a skeleton; null if there is none.</summary>
		public static SkinnedMesh Read(Skeleton3D skeleton)
		{
			MeshInstance3D meshInstance = skeleton.FindChildren("*", nameof(MeshInstance3D), true, false)
				.OfType<MeshInstance3D>()
				.FirstOrDefault(m => m.Skin != null && m.Mesh != null);
			if (meshInstance == null)
			{
				return null;
			}

			Skin skin = meshInstance.Skin;
			var bindBones = new int[skin.GetBindCount()];
			var bindPoses = new Transform3D[bindBones.Length];
			for (int i = 0; i < bindBones.Length; i++)
			{
				int bone = skin.GetBindBone(i);
				bindBones[i] = bone >= 0 ? bone : skeleton.FindBone(skin.GetBindName(i));
				bindPoses[i] = skin.GetBindPose(i);
			}

			var vertices = new List<SkinnedVertex>();
			Mesh mesh = meshInstance.Mesh;
			for (int surface = 0; surface < mesh.GetSurfaceCount(); surface++)
			{
				ReadSurface(mesh.SurfaceGetArrays(surface), bindBones.Length, vertices);
			}

			return new SkinnedMesh(bindBones, bindPoses, vertices);
		}

		private static void ReadSurface(Godot.Collections.Array arrays, int bindCount, List<SkinnedVertex> vertices)
		{
			if (arrays == null || arrays.Count <= (int)Mesh.ArrayType.Weights)
			{
				return;
			}

			Vector3[] positions = arrays[(int)Mesh.ArrayType.Vertex].AsVector3Array();
			Variant bonesVariant = arrays[(int)Mesh.ArrayType.Bones];
			int[] binds = bonesVariant.VariantType == Variant.Type.PackedFloat32Array
				? bonesVariant.AsFloat32Array().Select(f => (int)f).ToArray()
				: bonesVariant.AsInt32Array();
			float[] weights = arrays[(int)Mesh.ArrayType.Weights].AsFloat32Array();
			if (positions == null || positions.Length == 0 || binds == null || weights == null
				|| binds.Length != weights.Length || binds.Length % positions.Length != 0)
			{
				return;
			}

			int perVertex = binds.Length / positions.Length;
			var influences = new List<(int Bind, float Weight)>(perVertex);
			for (int v = 0; v < positions.Length; v++)
			{
				influences.Clear();
				for (int i = v * perVertex; i < (v + 1) * perVertex; i++)
				{
					if (weights[i] > 0f && binds[i] >= 0 && binds[i] < bindCount)
					{
						influences.Add((binds[i], weights[i]));
					}
				}

				// A stable order: of two equal weights the first one in the mesh stays first.
				vertices.Add(new SkinnedVertex(positions[v], influences.OrderByDescending(i => i.Weight).ToArray()));
			}
		}
	}
}

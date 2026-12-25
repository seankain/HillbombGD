using System;
using System.Collections.Generic;
using System.Linq;
using Godot;

namespace HillBomb3d.Rider
{
	/// <summary>
	/// The underside of a foot: the points of the character's mesh that can touch the ground, moved by
	/// the skeleton as the mesh is.
	/// </summary>
	internal sealed class FootSole
	{
		private const int Directions = 96;      // spread over a sphere, to pick the corners of the sole with
		private const float MinDownward = 0.5f; // of a direction to be used: 60 degrees off straight down

		private readonly Influence[] _influences; // of all corners, one corner after the other

		private FootSole(Influence[] influences)
		{
			_influences = influences;
		}

		/// <summary>
		/// Picks the corners of the sole while the character stands: of each bone's part of the foot the
		/// vertices that are farthest down or nearly down. Null if the bones carry no part of the mesh.
		/// </summary>
		/// <param name="skeleton">The skeleton, in the standing pose.</param>
		/// <param name="mesh">The mesh it carries.</param>
		/// <param name="bones">The bones of the foot, such as the foot and the toe bone.</param>
		/// <param name="up">Up from the ground, in skeleton space.</param>
		public static FootSole Read(Skeleton3D skeleton, SkinnedMesh mesh, int[] bones, Vector3 up)
		{
			System.Numerics.Vector3[] directions = HullSampler.FibonacciSphere(Directions)
				.Where(direction => direction.ToGodot().Dot(up) < -MinDownward)
				.ToArray();
			var influences = new List<Influence>();
			foreach (int bone in bones)
			{
				SkinnedVertex[] part = mesh.Vertices
					.Where(vertex => vertex.Influences.Length > 0 && mesh.BindBones[vertex.Influences[0].Bind] == bone)
					.ToArray();
				System.Numerics.Vector3[] places = part
					.Select(vertex => Place(skeleton, mesh, vertex).ToNumerics())
					.ToArray();
				foreach (int corner in HullSampler.ExtremePoints(places, directions))
				{
					AddCorner(mesh, part[corner], influences);
				}
			}

			return influences.Count > 0 ? new FootSole(influences.ToArray()) : null;
		}

		/// <summary>Height of the lowest corner of the sole along <paramref name="up"/>, in skeleton space.</summary>
		public float Height(Skeleton3D skeleton, Vector3 up)
		{
			float lowest = float.PositiveInfinity;
			float height = 0f;
			int bone = -1;
			float origin = 0f;
			Vector3 upInBone = up;
			foreach (Influence influence in _influences)
			{
				if (influence.Bone != bone)
				{
					bone = influence.Bone;
					Transform3D pose = skeleton.GetBoneGlobalPose(bone);
					origin = pose.Origin.Dot(up);
					upInBone = pose.Basis.Transposed() * up;
				}

				height += influence.Weight * (origin + influence.Point.Dot(upInBone));
				if (influence.IsLast)
				{
					lowest = Mathf.Min(lowest, height);
					height = 0f;
				}
			}

			return lowest;
		}

		/// <summary>Place of a vertex in the skeleton's pose, in skeleton space.</summary>
		private static Vector3 Place(Skeleton3D skeleton, SkinnedMesh mesh, SkinnedVertex vertex)
		{
			Vector3 place = Vector3.Zero;
			foreach ((int bind, float weight) in vertex.Influences)
			{
				place += weight * (skeleton.GetBoneGlobalPose(mesh.BindBones[bind]) * (mesh.BindPoses[bind] * vertex.Position));
			}

			return place;
		}

		private static void AddCorner(SkinnedMesh mesh, SkinnedVertex vertex, List<Influence> influences)
		{
			for (int i = 0; i < vertex.Influences.Length; i++)
			{
				(int bind, float weight) = vertex.Influences[i];
				influences.Add(new Influence
				{
					Bone = mesh.BindBones[bind],
					Weight = weight,
					Point = mesh.BindPoses[bind] * vertex.Position,
					IsLast = i == vertex.Influences.Length - 1,
				});
			}
		}

		/// <summary>The part of a bone in the place of a corner.</summary>
		private struct Influence
		{
			public int Bone;
			public float Weight;
			public Vector3 Point; // in the bone's frame
			public bool IsLast;   // of its corner
		}
	}
}

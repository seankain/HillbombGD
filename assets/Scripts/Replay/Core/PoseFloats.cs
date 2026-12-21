using System;
using System.Numerics;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// A position and a rotation stored in <see cref="Size"/> floats of a replay frame: x, y, z, then
	/// the rotation quaternion x, y, z, w. Engine-free.
	/// </summary>
	public static class PoseFloats
	{
		public const int Size = 7;

		public static void Write(Span<float> pose, Vector3 position, Quaternion rotation)
		{
			pose[0] = position.X;
			pose[1] = position.Y;
			pose[2] = position.Z;
			pose[3] = rotation.X;
			pose[4] = rotation.Y;
			pose[5] = rotation.Z;
			pose[6] = rotation.W;
		}

		public static Vector3 Position(ReadOnlySpan<float> pose)
		{
			return new Vector3(pose[0], pose[1], pose[2]);
		}

		/// <summary>The stored rotation, normalized; identity when the stored quaternion is zero.</summary>
		public static Quaternion Rotation(ReadOnlySpan<float> pose)
		{
			var q = new Quaternion(pose[3], pose[4], pose[5], pose[6]);
			float lengthSquared = q.LengthSquared();
			return lengthSquared > 1e-12f ? Quaternion.Normalize(q) : Quaternion.Identity;
		}

		/// <summary>
		/// The pose a fraction <paramref name="alpha"/> of the way from <paramref name="a"/> to
		/// <paramref name="b"/>: positions interpolate linearly, rotations along the shorter arc. Poses
		/// more than <paramref name="snapDistance"/> apart are a teleport, not motion: the result is
		/// <paramref name="a"/> before halfway and <paramref name="b"/> from halfway on.
		/// </summary>
		public static void Interpolate(ReadOnlySpan<float> a, ReadOnlySpan<float> b, float alpha, float snapDistance,
			out Vector3 position, out Quaternion rotation)
		{
			Vector3 pa = Position(a);
			Vector3 pb = Position(b);
			if (Vector3.DistanceSquared(pa, pb) > snapDistance * snapDistance)
			{
				bool late = alpha >= 0.5f;
				position = late ? pb : pa;
				rotation = Rotation(late ? b : a);
				return;
			}

			float t = Math.Clamp(alpha, 0f, 1f);
			position = Vector3.Lerp(pa, pb, t);
			rotation = Quaternion.Normalize(Quaternion.Slerp(Rotation(a), Rotation(b), t));
		}

		/// <summary>Moves a stored position by <paramref name="offset"/>.</summary>
		public static void Translate(Span<float> pose, Vector3 offset)
		{
			pose[0] += offset.X;
			pose[1] += offset.Y;
			pose[2] += offset.Z;
		}

		public static float Lerp(float a, float b, float alpha)
		{
			return a + ((b - a) * Math.Clamp(alpha, 0f, 1f));
		}
	}
}

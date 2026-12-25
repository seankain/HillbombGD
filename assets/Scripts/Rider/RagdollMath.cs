using System;
using System.Collections.Generic;
using System.Numerics;

namespace HillBomb3d.Rider
{
	/// <summary>Axes of a joint frame: <see cref="X"/> along a segment, <see cref="Y"/> and <see cref="Z"/> across it; right-handed.</summary>
	public readonly struct JointFrame
	{
		public JointFrame(Vector3 x, Vector3 y, Vector3 z)
		{
			X = x;
			Y = y;
			Z = z;
		}

		public Vector3 X { get; }

		public Vector3 Y { get; }

		public Vector3 Z { get; }
	}

	/// <summary>A joint's rotation split into twist about its X axis and swing about its Y and Z axes, radians.</summary>
	public readonly struct JointAngles
	{
		public JointAngles(float twist, float swingY, float swingZ)
		{
			Twist = twist;
			SwingY = swingY;
			SwingZ = swingZ;
		}

		public float Twist { get; }

		public float SwingY { get; }

		public float SwingZ { get; }
	}

	/// <summary>Geometry of the ragdoll's joints and of its launch. Engine-free.</summary>
	public static class RagdollMath
	{
		/// <summary>
		/// The rider's up, right and forward directions from rest-pose bone positions: up from the hips
		/// to the neck, right from the left thigh to the right thigh made square to up, and
		/// forward = up × right.
		/// </summary>
		public static void BodyAxes(Vector3 hips, Vector3 neck, Vector3 leftThigh, Vector3 rightThigh,
			out Vector3 up, out Vector3 right, out Vector3 forward)
		{
			up = Vector3.Normalize(neck - hips);
			Vector3 side = rightThigh - leftThigh;
			right = Vector3.Normalize(side - (Vector3.Dot(side, up) * up));
			forward = Vector3.Cross(up, right);
		}

		/// <summary>
		/// A joint frame with X along <paramref name="along"/>, Z along <paramref name="hinge"/> made
		/// square to X (or along <paramref name="fallbackHinge"/> when the hinge is parallel to X), and
		/// Y = Z × X.
		/// </summary>
		public static JointFrame Frame(Vector3 along, Vector3 hinge, Vector3 fallbackHinge)
		{
			Vector3 x = Vector3.Normalize(along);
			Vector3 z = hinge - (Vector3.Dot(hinge, x) * x);
			if (z.LengthSquared() < 1e-6f)
			{
				z = fallbackHinge - (Vector3.Dot(fallbackHinge, x) * x);
			}

			z = Vector3.Normalize(z);
			return new JointFrame(x, Vector3.Cross(z, x), z);
		}

		/// <summary>
		/// Splits the rotation of a joint's child relative to its parent, expressed in the joint frame,
		/// the way Jolt's six-DOF constraint does before it applies limits: the rotation is
		/// swing × twist with the twist about X, and the swing's Y and Z angles are read as a pyramid.
		/// </summary>
		public static JointAngles Measure(Quaternion relative)
		{
			float x = relative.X;
			float y = relative.Y;
			float z = relative.Z;
			float w = relative.W;
			float s = MathF.Sqrt((w * w) + (x * x));
			if (s < 1e-6f)
			{
				// A half turn about an axis across X: all swing, no twist.
				return new JointAngles(0f, 2f * MathF.Atan2(y, 0f), 2f * MathF.Atan2(z, 0f));
			}

			float twistX = x / s;
			float twistW = w / s;
			if (twistW < 0f)
			{
				twistX = -twistX;
				twistW = -twistW;
			}

			float swingY = ((w * y) - (x * z)) / s;
			float swingZ = ((w * z) + (x * y)) / s;
			return new JointAngles(
				2f * MathF.Atan2(twistX, twistW),
				2f * MathF.Atan2(swingY, s),
				2f * MathF.Atan2(swingZ, s));
		}

		/// <summary>The rotation that <see cref="Measure"/> splits into <paramref name="angles"/>.</summary>
		public static Quaternion Compose(JointAngles angles)
		{
			// The swing's half-angle tangents give its axis and angle; the twist is applied first.
			var swing = Quaternion.Normalize(new Quaternion(0f, MathF.Tan(0.5f * angles.SwingY), MathF.Tan(0.5f * angles.SwingZ), 1f));
			return swing * Quaternion.CreateFromAxisAngle(Vector3.UnitX, angles.Twist);
		}

		/// <summary>
		/// For a hinge: the angle, radians, to turn a joint frame about its X axis so that the swing of
		/// <paramref name="relative"/> lies wholly about the turned Z axis, as a bend toward
		/// <paramref name="flexionSign"/> (the sign of the bend angle about Z). Turning both of the
		/// joint's frames by the same angle only re-expresses the rotation; its twist stays the same.
		/// Zero when the swing is under <paramref name="minSwing"/> radians, where its axis is not
		/// defined well.
		/// </summary>
		public static float HingeRoll(Quaternion relative, int flexionSign, float minSwing)
		{
			float x = relative.X;
			float y = relative.Y;
			float z = relative.Z;
			float w = relative.W;
			float s = MathF.Sqrt((w * w) + (x * x));
			float swingY = s < 1e-6f ? y : ((w * y) - (x * z)) / s;
			float swingZ = s < 1e-6f ? z : ((w * z) + (x * y)) / s;
			float swing = 2f * MathF.Atan2(MathF.Sqrt((swingY * swingY) + (swingZ * swingZ)), s);
			if (swing < minSwing)
			{
				return 0f;
			}

			// The swing axis lies at angle beta from Y in the Y-Z plane; turning the frame by
			// beta − ±90° puts it on ±Z.
			float beta = MathF.Atan2(swingZ, swingY);
			float roll = beta - (flexionSign < 0 ? -0.5f : 0.5f) * MathF.PI;
			return MathF.IEEERemainder(roll, 2f * MathF.PI);
		}

		/// <summary>
		/// Lower and upper angular limits, radians, to give Godot's six-DOF or hinge joint so that the
		/// child may turn relative to its parent through <paramref name="allowedDegrees"/>. Under Jolt
		/// both joints allow the child the range from −upper to −lower.
		/// </summary>
		public static void JointLimits(AngleRange allowedDegrees, out float lower, out float upper)
		{
			lower = -DegToRad(allowedDegrees.Max);
			upper = -DegToRad(allowedDegrees.Min);
		}

		/// <summary>
		/// Velocity given to a segment when the rider leaves the board: the board's velocity after the
		/// impact plus a share of what the impact took from it, <paramref name="feetMomentumFraction"/>
		/// at the feet (<paramref name="heightFraction"/> 0) rising to all of it at the head (1), so the
		/// upper body carries on and the rider pitches over the obstacle.
		/// </summary>
		public static Vector3 LaunchVelocity(Vector3 before, Vector3 after, float heightFraction, float feetMomentumFraction)
		{
			float feet = Math.Clamp(feetMomentumFraction, 0f, 1f);
			float keep = feet + ((1f - feet) * Math.Clamp(heightFraction, 0f, 1f));
			return Vector3.Lerp(after, before, keep);
		}

		/// <summary>
		/// The segment each bone moves with: its own when it is a segment bone, else that of its nearest
		/// ancestor that is; −1 for bones above every segment. <paramref name="boneParents"/> holds each
		/// bone's parent index (−1 for a root); <paramref name="segmentBones"/> each segment's bone.
		/// </summary>
		public static int[] SegmentOwners(IReadOnlyList<int> boneParents, IReadOnlyList<int> segmentBones)
		{
			const int Unresolved = -2;
			int count = boneParents.Count;
			var owners = new int[count];
			Array.Fill(owners, Unresolved);
			for (int segment = 0; segment < segmentBones.Count; segment++)
			{
				owners[segmentBones[segment]] = segment;
			}

			var chain = new List<int>();
			for (int bone = 0; bone < count; bone++)
			{
				// Walk up to the first bone whose owner is known, then give the chain that owner.
				int walker = bone;
				chain.Clear();
				while (walker >= 0 && owners[walker] == Unresolved && chain.Count <= count)
				{
					chain.Add(walker);
					walker = boneParents[walker];
				}

				int owner = walker >= 0 && owners[walker] != Unresolved ? owners[walker] : -1;
				foreach (int link in chain)
				{
					owners[link] = owner;
				}
			}

			return owners;
		}

		public static float DegToRad(float degrees)
		{
			return degrees * (MathF.PI / 180f);
		}

		public static float RadToDeg(float radians)
		{
			return radians * (180f / MathF.PI);
		}
	}

	/// <summary>Picks the corner points of a convex hull around a point cloud. Engine-free.</summary>
	public static class HullSampler
	{
		/// <summary><paramref name="count"/> directions spread evenly over the unit sphere.</summary>
		public static Vector3[] FibonacciSphere(int count)
		{
			var directions = new Vector3[Math.Max(count, 0)];
			float golden = MathF.PI * (3f - MathF.Sqrt(5f));
			for (int i = 0; i < directions.Length; i++)
			{
				float y = 1f - (2f * (i + 0.5f) / directions.Length);
				float radius = MathF.Sqrt(Math.Max(1f - (y * y), 0f));
				directions[i] = new Vector3(MathF.Cos(golden * i) * radius, y, MathF.Sin(golden * i) * radius);
			}

			return directions;
		}

		/// <summary>
		/// Indices of the points farthest along each direction, each index once, in the order found.
		/// They are corners of the cloud's convex hull, at most one per direction, so the hull through
		/// them fits inside the cloud's hull and approaches it as directions are added.
		/// </summary>
		public static List<int> ExtremePoints(IReadOnlyList<Vector3> points, IReadOnlyList<Vector3> directions)
		{
			var chosen = new List<int>();
			if (points.Count == 0)
			{
				return chosen;
			}

			var seen = new HashSet<int>();
			foreach (Vector3 direction in directions)
			{
				int best = 0;
				float bestDot = float.NegativeInfinity;
				for (int i = 0; i < points.Count; i++)
				{
					float dot = Vector3.Dot(points[i], direction);
					if (dot > bestDot)
					{
						bestDot = dot;
						best = i;
					}
				}

				if (seen.Add(best))
				{
					chosen.Add(best);
				}
			}

			return chosen;
		}
	}
}

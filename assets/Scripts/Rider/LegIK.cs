using System;
using System.Numerics;

namespace HillBomb3d.Rider
{
	/// <summary>Knee and ankle positions of a solved leg.</summary>
	public readonly struct LegPose
	{
		public LegPose(Vector3 knee, Vector3 ankle)
		{
			Knee = knee;
			Ankle = ankle;
		}

		/// <summary>Position of the knee: the joint between the two bones.</summary>
		public Vector3 Knee { get; }

		/// <summary>Position of the ankle: the end of the chain.</summary>
		public Vector3 Ankle { get; }
	}

	/// <summary>An animated leg re-aimed at a new ankle position, as rotations of its bones.</summary>
	public readonly struct LegSolution
	{
		public LegSolution(Quaternion thighRotation, Quaternion shinRotation, Vector3 knee, Vector3 ankle)
		{
			ThighRotation = thighRotation;
			ShinRotation = shinRotation;
			Knee = knee;
			Ankle = ankle;
		}

		/// <summary>Rotation to apply to the thigh's animated orientation.</summary>
		public Quaternion ThighRotation { get; }

		/// <summary>Rotation to apply to the shin's animated orientation; includes the thigh's rotation.</summary>
		public Quaternion ShinRotation { get; }

		/// <summary>New knee position.</summary>
		public Vector3 Knee { get; }

		/// <summary>New ankle position: the target, or the nearest point the leg reaches.</summary>
		public Vector3 Ankle { get; }
	}

	/// <summary>
	/// Analytic inverse kinematics of a leg: a two-bone chain from the hip through the knee to the
	/// ankle. Engine-free; <c>RiderLegIK</c> applies it to the rider's skeleton.
	/// </summary>
	public static class LegIK
	{
		private const float Epsilon = 1e-6f;

		/// <summary>
		/// Knee and ankle positions that put the ankle on <paramref name="target"/> with the knee bent
		/// toward <paramref name="pole"/>. Out of reach the leg straightens toward the target; closer than
		/// the bone lengths allow, it folds as far as it can.
		/// </summary>
		public static LegPose Solve(Vector3 hip, float thighLength, float shinLength, Vector3 target, Vector3 pole)
		{
			Vector3 toTarget = target - hip;
			float distance = toTarget.Length();
			Vector3 direction = distance > Epsilon ? toTarget / distance : -Vector3.UnitY;
			float reach = Math.Clamp(distance, MathF.Abs(thighLength - shinLength), thighLength + shinLength);

			// The knee bends toward the pole's offset from the hip-target line.
			Vector3 toPole = pole - hip;
			Vector3 bend = toPole - (Vector3.Dot(toPole, direction) * direction);
			bend = bend.LengthSquared() > Epsilon * Epsilon ? Vector3.Normalize(bend) : AnyPerpendicular(direction);

			// Law of cosines: where along the hip-target line the knee sits, and how far off it.
			float along = reach > Epsilon
				? ((thighLength * thighLength) - (shinLength * shinLength) + (reach * reach)) / (2f * reach)
				: 0f;
			float offset = MathF.Sqrt(MathF.Max((thighLength * thighLength) - (along * along), 0f));
			return new LegPose(hip + (direction * along) + (bend * offset), hip + (direction * reach));
		}

		/// <summary>
		/// Re-aims an animated leg (joints at <paramref name="hip"/>, <paramref name="knee"/> and
		/// <paramref name="ankle"/>) after its hip moves to <paramref name="newHip"/>, so that the ankle
		/// reaches <paramref name="target"/>. The bone lengths are kept and the knee keeps bending the way
		/// the animation bends it; <paramref name="bendHint"/> is used only when the animated leg is
		/// straight.
		/// </summary>
		public static LegSolution SolveLeg(Vector3 hip, Vector3 knee, Vector3 ankle, Vector3 newHip, Vector3 target, Vector3 bendHint)
		{
			float thighLength = Vector3.Distance(hip, knee);
			float shinLength = Vector3.Distance(knee, ankle);

			// The animated bend: the knee's offset from the hip-ankle line.
			Vector3 line = ankle - hip;
			float t = line.LengthSquared() > Epsilon * Epsilon
				? Math.Clamp(Vector3.Dot(knee - hip, line) / line.LengthSquared(), 0f, 1f)
				: 0f;
			Vector3 bend = knee - (hip + (line * t));
			if (bend.LengthSquared() < Epsilon * Epsilon)
			{
				bend = bendHint;
			}

			// The animated knee, carried with the hip and pushed out along its bend.
			Vector3 pole = newHip + (knee - hip) + bend;
			LegPose pose = Solve(newHip, thighLength, shinLength, target, pole);

			Quaternion thighRotation = FromTo(knee - hip, pose.Knee - newHip);
			Vector3 turnedShin = Vector3.Transform(ankle - knee, thighRotation);
			Quaternion shinRotation = Quaternion.Normalize(FromTo(turnedShin, pose.Ankle - pose.Knee) * thighRotation);
			return new LegSolution(thighRotation, shinRotation, pose.Knee, pose.Ankle);
		}

		/// <summary>
		/// How far to lower a hip along <paramref name="up"/> so that it is no farther than
		/// <paramref name="reach"/> from <paramref name="ankle"/>; 0 when it already is.
		/// </summary>
		public static float HipDrop(Vector3 hip, Vector3 ankle, Vector3 up, float reach)
		{
			Vector3 offset = hip - ankle;
			float excess = offset.LengthSquared() - (reach * reach);
			if (excess <= 0f)
			{
				return 0f;
			}

			// The smallest h with |offset - h·up| = reach: h² - 2h(offset·up) + excess = 0.
			float height = Vector3.Dot(offset, Vector3.Normalize(up));
			float discriminant = (height * height) - excess;
			return discriminant >= 0f ? height - MathF.Sqrt(discriminant) : MathF.Max(height, 0f);
		}

		/// <summary>The shortest rotation that turns direction <paramref name="from"/> into direction <paramref name="to"/>.</summary>
		public static Quaternion FromTo(Vector3 from, Vector3 to)
		{
			if (from.LengthSquared() < Epsilon * Epsilon || to.LengthSquared() < Epsilon * Epsilon)
			{
				return Quaternion.Identity;
			}

			Vector3 a = Vector3.Normalize(from);
			Vector3 b = Vector3.Normalize(to);
			float dot = Vector3.Dot(a, b);
			if (dot < -0.999999f)
			{
				// Opposite directions: half a turn about any perpendicular axis.
				return Quaternion.CreateFromAxisAngle(AnyPerpendicular(a), MathF.PI);
			}

			Vector3 cross = Vector3.Cross(a, b);
			return Quaternion.Normalize(new Quaternion(cross.X, cross.Y, cross.Z, 1f + dot));
		}

		private static Vector3 AnyPerpendicular(Vector3 direction)
		{
			Vector3 other = MathF.Abs(direction.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY;
			return Vector3.Normalize(Vector3.Cross(direction, other));
		}
	}
}

using System;
using System.Numerics;

namespace HillBomb3d.Rider
{
	/// <summary>
	/// Mirrors a pose left to right, across a plane of constant x in skeleton space. Engine-free;
	/// <c>RiderMirror</c> applies it to the rider's skeleton.
	/// </summary>
	public static class PoseMirror
	{
		private const string Left = "Left";
		private const string Right = "Right";

		// Metres. A foot that is less than the first distance from its place on the deck stands there; one
		// that is farther than the second has stepped off.
		private const float StandingReach = 0.02f;
		private const float SteppedOffReach = 0.12f;

		/// <summary>The bone on the other side of the body, as LeftArm for RightArm; a bone in the middle is its own partner.</summary>
		public static string PartnerOf(string bone)
		{
			if (bone.StartsWith(Left, StringComparison.Ordinal))
			{
				return Right + bone.Substring(Left.Length);
			}

			return bone.StartsWith(Right, StringComparison.Ordinal) ? Left + bone.Substring(Right.Length) : bone;
		}

		/// <summary>A point, mirrored across the plane x = <paramref name="middle"/>.</summary>
		public static Vector3 Reflect(Vector3 point, float middle)
		{
			return new Vector3((2f * middle) - point.X, point.Y, point.Z);
		}

		/// <summary>A rotation, mirrored: the axis is mirrored and the sense of the turn reversed.</summary>
		public static Quaternion Reflect(Quaternion rotation)
		{
			return new Quaternion(rotation.X, -rotation.Y, -rotation.Z, rotation.W);
		}

		/// <summary>
		/// Orientation of a bone that has turned away from <paramref name="reference"/> as its partner has
		/// turned from <paramref name="partnerReference"/> to <paramref name="partner"/>, mirrored. The
		/// references belong to one pose in which the two are alike, such as the rest pose.
		/// </summary>
		public static Quaternion Follow(Quaternion reference, Quaternion partner, Quaternion partnerReference)
		{
			Quaternion turn = partner * Quaternion.Conjugate(partnerReference);
			return Quaternion.Normalize(Reflect(turn) * reference);
		}

		/// <summary>
		/// Offset from its <paramref name="place"/> on the deck of a foot that does what its
		/// <paramref name="partner"/> does, mirrored about <paramref name="middle"/>. While the partner
		/// stands in <paramref name="partnerPlace"/> the foot stands in its own, although the two places
		/// are not alike; once the partner has stepped off, the foot follows its mirrored path exactly and
		/// so keeps the same distance from the board and the ground.
		/// </summary>
		public static Vector3 FootOffset(Vector3 place, Vector3 partnerPlace, Vector3 partner, float middle)
		{
			float away = Vector3.Distance(partner, partnerPlace);
			float t = Math.Clamp((away - StandingReach) / (SteppedOffReach - StandingReach), 0f, 1f);
			float steppedOff = t * t * (3f - (2f * t));
			Vector3 fromPlace = partner - partnerPlace;
			Vector3 unlike = Reflect(partnerPlace, middle) - place;
			return new Vector3(-fromPlace.X, fromPlace.Y, fromPlace.Z) + (steppedOff * unlike);
		}

		/// <summary>
		/// A foot's offset from its place while the rider turns around: from <paramref name="from"/> at a
		/// <paramref name="share"/> of 0 to <paramref name="to"/> at 1. It passes through what the two have
		/// in common, so a foot that stands in its place in either of them stands there halfway, and the
		/// feet of a rider who turns around in a push do not both hang in the air.
		/// </summary>
		public static Vector3 TurnOffset(Vector3 from, Vector3 to, float share)
		{
			var common = new Vector3(Common(from.X, to.X), Common(from.Y, to.Y), Common(from.Z, to.Z));
			return share < 0.5f
				? Vector3.Lerp(from, common, 2f * share)
				: Vector3.Lerp(common, to, (2f * share) - 1f);
		}

		/// <summary>The smaller of two values of the same sign; 0 for opposite ones.</summary>
		private static float Common(float a, float b)
		{
			return a * b <= 0f ? 0f : MathF.Abs(a) < MathF.Abs(b) ? a : b;
		}
	}
}

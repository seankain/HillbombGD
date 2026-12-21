using System;
using System.Collections.Generic;

namespace HillBomb3d.Rider
{
	/// <summary>Allowed rotation about one joint axis, degrees, from <see cref="Min"/> to <see cref="Max"/>.</summary>
	public readonly struct AngleRange
	{
		public AngleRange(float min, float max)
		{
			if (max < min)
			{
				throw new ArgumentException("The maximum is below the minimum.", nameof(max));
			}

			Min = min;
			Max = max;
		}

		public float Min { get; }

		public float Max { get; }

		/// <summary>The same range on both sides of zero.</summary>
		public static AngleRange Symmetric(float limit)
		{
			return new AngleRange(-limit, limit);
		}

		public bool Contains(float value)
		{
			return value >= Min && value <= Max;
		}

		/// <summary>
		/// The range widened, where needed, to include <paramref name="value"/> with
		/// <paramref name="margin"/> to spare; never past ±<paramref name="bound"/>.
		/// </summary>
		public AngleRange Including(float value, float margin, float bound = 175f)
		{
			float min = Math.Max(Math.Min(Min, value - margin), -bound);
			float max = Math.Min(Math.Max(Max, value + margin), bound);
			return new AngleRange(Math.Min(min, max), Math.Max(min, max));
		}

		public override string ToString()
		{
			return $"[{Min:0.#}, {Max:0.#}]";
		}
	}

	/// <summary>The body direction a joint's Z axis follows: the axis of its main bend.</summary>
	public enum JointHinge
	{
		/// <summary>The rider's right: the spine, neck, hips, knees and ankles bend forward and back about it.</summary>
		RiderRight,

		/// <summary>The rider's up in the rest pose, where the arms point to the sides: the arms swing forward and back about it.</summary>
		RiderUp,
	}

	/// <summary>How a joint bends.</summary>
	public enum JointKind
	{
		/// <summary>Swings about Y and Z through the given ranges, with a twist about X.</summary>
		Ball,

		/// <summary>
		/// Bends about Z only, as an elbow or a knee: a hinge joint holds the twist and the swing about
		/// Y, so their ranges are zero. When the ragdoll starts, the joint frame turns about X so that
		/// the bend of the starting pose lies about Z.
		/// </summary>
		Hinge,
	}

	/// <summary>
	/// One rigid segment of a ragdoll: the bone its body follows, its share of the mass and the joint
	/// to its parent segment. Joint axes: X points along the segment, from <see cref="Bone"/> to
	/// <see cref="EndBone"/>, in the rest pose; Z is the <see cref="Hinge"/> direction made square to X;
	/// Y = Z × X. The ranges give the segment's rotation relative to its parent about each axis,
	/// right-handed, in degrees from the rest pose: <see cref="Twist"/> about X, <see cref="SwingY"/>
	/// and <see cref="SwingZ"/> about Y and Z.
	/// </summary>
	public sealed class RagdollSegmentSpec
	{
		public RagdollSegmentSpec(string bone, string endBone, int parent, float massFraction, JointHinge hinge,
			AngleRange twist, AngleRange swingY, AngleRange swingZ, JointKind kind = JointKind.Ball)
		{
			Bone = bone;
			EndBone = endBone;
			Parent = parent;
			MassFraction = massFraction;
			Hinge = hinge;
			Twist = twist;
			SwingY = swingY;
			SwingZ = swingZ;
			Kind = kind;
		}

		public string Bone { get; }

		/// <summary>Bone at the far end of the segment, toward which the joint's X axis points.</summary>
		public string EndBone { get; }

		/// <summary>Index of the parent segment in the rig; −1 for the root, which has no joint.</summary>
		public int Parent { get; }

		/// <summary>Share of the ragdoll's total mass.</summary>
		public float MassFraction { get; }

		public JointHinge Hinge { get; }

		public AngleRange Twist { get; }

		public AngleRange SwingY { get; }

		public AngleRange SwingZ { get; }

		public JointKind Kind { get; }

		/// <summary>Sign of a bend about Z: the side of zero where <see cref="SwingZ"/> reaches farther; +1 on a tie.</summary>
		public int FlexionSign => SwingZ.Max + SwingZ.Min >= 0f ? 1 : -1;
	}

	/// <summary>The segments of the rider ragdoll, built for the hilldude skeleton. Engine-free.</summary>
	public static class RiderRagdollRig
	{
		/// <summary>
		/// Segments, root first, each after its parent. Bones without a segment move with the nearest
		/// ancestor segment: Spine01 with the abdomen; neck and shoulders with the chest; the head ends
		/// with the head; hands with the forearms; toes with the feet.
		/// </summary>
		/// <remarks>
		/// Ranges are relative to the rest pose, which stands with the arms out to the sides, elbows and
		/// knees slightly bent. In the rider's frame (forward F, up U, right R): spine, neck and hip
		/// flexion bend toward F, which is a negative rotation about R for the spine and neck and a
		/// positive one for the hips; knee flexion is negative and ankle dorsiflexion positive. Positive
		/// shoulder swing about Y lowers either arm; about Z it moves the left arm back and the right
		/// arm forward, and the elbows bend forward the same way. The elbows and knees are hinges
		/// (<see cref="JointKind.Hinge"/>): the rider's animations bend the elbows about axes anywhere
		/// between F and U, so each hinge takes the plane of the bend it starts in. The head turns
		/// through ±80°, the neck's range; riding, the rider looks down the hill over a shoulder.
		/// Mass shares follow adult segment masses (Dempster), arms including hands and feet including toes.
		/// </remarks>
		public static IReadOnlyList<RagdollSegmentSpec> Segments { get; } = new[]
		{
			// 0
			new RagdollSegmentSpec("Hips", "Spine02", -1, 0.142f, JointHinge.RiderRight,
				AngleRange.Symmetric(0f), AngleRange.Symmetric(0f), AngleRange.Symmetric(0f)),
			// 1: abdomen
			new RagdollSegmentSpec("Spine02", "Spine", 0, 0.139f, JointHinge.RiderRight,
				AngleRange.Symmetric(20f), AngleRange.Symmetric(20f), new AngleRange(-35f, 20f)),
			// 2: chest
			new RagdollSegmentSpec("Spine", "Head", 1, 0.216f, JointHinge.RiderRight,
				AngleRange.Symmetric(25f), AngleRange.Symmetric(15f), new AngleRange(-25f, 15f)),
			// 3
			new RagdollSegmentSpec("Head", "head_end", 2, 0.081f, JointHinge.RiderRight,
				AngleRange.Symmetric(80f), AngleRange.Symmetric(30f), new AngleRange(-45f, 40f)),
			// 4
			new RagdollSegmentSpec("LeftArm", "LeftForeArm", 2, 0.028f, JointHinge.RiderUp,
				AngleRange.Symmetric(45f), new AngleRange(-90f, 85f), new AngleRange(-100f, 40f)),
			// 5
			new RagdollSegmentSpec("LeftForeArm", "LeftHand", 4, 0.022f, JointHinge.RiderUp,
				AngleRange.Symmetric(0f), AngleRange.Symmetric(0f), new AngleRange(-135f, 5f), JointKind.Hinge),
			// 6
			new RagdollSegmentSpec("RightArm", "RightForeArm", 2, 0.028f, JointHinge.RiderUp,
				AngleRange.Symmetric(45f), new AngleRange(-90f, 85f), new AngleRange(-40f, 100f)),
			// 7
			new RagdollSegmentSpec("RightForeArm", "RightHand", 6, 0.022f, JointHinge.RiderUp,
				AngleRange.Symmetric(0f), AngleRange.Symmetric(0f), new AngleRange(-5f, 135f), JointKind.Hinge),
			// 8
			new RagdollSegmentSpec("LeftUpLeg", "LeftLeg", 0, 0.100f, JointHinge.RiderRight,
				AngleRange.Symmetric(30f), new AngleRange(-15f, 45f), new AngleRange(-25f, 100f)),
			// 9
			new RagdollSegmentSpec("LeftLeg", "LeftFoot", 8, 0.0465f, JointHinge.RiderRight,
				AngleRange.Symmetric(0f), AngleRange.Symmetric(0f), new AngleRange(-125f, 20f), JointKind.Hinge),
			// 10
			new RagdollSegmentSpec("LeftFoot", "LeftToeBase", 9, 0.0145f, JointHinge.RiderRight,
				AngleRange.Symmetric(15f), AngleRange.Symmetric(15f), new AngleRange(-45f, 25f)),
			// 11
			new RagdollSegmentSpec("RightUpLeg", "RightLeg", 0, 0.100f, JointHinge.RiderRight,
				AngleRange.Symmetric(30f), new AngleRange(-45f, 15f), new AngleRange(-25f, 100f)),
			// 12
			new RagdollSegmentSpec("RightLeg", "RightFoot", 11, 0.0465f, JointHinge.RiderRight,
				AngleRange.Symmetric(0f), AngleRange.Symmetric(0f), new AngleRange(-125f, 20f), JointKind.Hinge),
			// 13
			new RagdollSegmentSpec("RightFoot", "RightToeBase", 12, 0.0145f, JointHinge.RiderRight,
				AngleRange.Symmetric(15f), AngleRange.Symmetric(15f), new AngleRange(-45f, 25f)),
		};

		/// <summary>Bones that set the rider's axes in the rest pose.</summary>
		public const string HipsBone = "Hips";
		public const string NeckBone = "neck";
		public const string LeftThighBone = "LeftUpLeg";
		public const string RightThighBone = "RightUpLeg";
	}
}

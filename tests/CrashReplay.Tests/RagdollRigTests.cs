using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using HillBomb3d.Rider;
using Xunit;

namespace HillBomb3d.Replay.Tests
{
	public class RagdollRigTests
	{
		[Fact]
		public void Segments_ListEachParentBeforeItsChildren()
		{
			IReadOnlyList<RagdollSegmentSpec> segments = RiderRagdollRig.Segments;

			Assert.Equal(-1, segments[0].Parent);
			for (int i = 1; i < segments.Count; i++)
			{
				Assert.InRange(segments[i].Parent, 0, i - 1);
			}
		}

		[Fact]
		public void Segments_ShareTheWholeMassAndUseEachBoneOnce()
		{
			IReadOnlyList<RagdollSegmentSpec> segments = RiderRagdollRig.Segments;

			Assert.Equal(1f, segments.Sum(s => s.MassFraction), 4);
			Assert.All(segments, s => Assert.True(s.MassFraction > 0f));
			Assert.Equal(segments.Count, segments.Select(s => s.Bone).Distinct().Count());
		}

		[Fact]
		public void Segments_MirrorLeftAndRight()
		{
			Dictionary<string, RagdollSegmentSpec> byBone = RiderRagdollRig.Segments.ToDictionary(s => s.Bone);
			foreach (RagdollSegmentSpec left in RiderRagdollRig.Segments.Where(s => s.Bone.StartsWith("Left", StringComparison.Ordinal)))
			{
				RagdollSegmentSpec right = byBone["Right" + left.Bone.Substring(4)];
				Assert.Equal(left.MassFraction, right.MassFraction);
				Assert.Equal(left.Twist, right.Twist);

				// Legs bend about the rider's right, so their side swing (about Y) mirrors; arms swing
				// forward and back about the rider's up, so their Z swing mirrors.
				bool arm = left.Hinge == JointHinge.RiderUp;
				AngleRange mirrored = arm ? left.SwingZ : left.SwingY;
				AngleRange same = arm ? left.SwingY : left.SwingZ;
				AngleRange rightMirrored = arm ? right.SwingZ : right.SwingY;
				AngleRange rightSame = arm ? right.SwingY : right.SwingZ;
				Assert.Equal(new AngleRange(-mirrored.Max, -mirrored.Min), rightMirrored);
				Assert.Equal(same, rightSame);
				Assert.Equal(left.Kind, right.Kind);
				Assert.Equal(arm ? -left.FlexionSign : left.FlexionSign, right.FlexionSign);
			}
		}

		[Fact]
		public void Segments_MakeHingesOfTheElbowsAndKnees()
		{
			string[] hinges = RiderRagdollRig.Segments.Where(s => s.Kind == JointKind.Hinge).Select(s => s.Bone).ToArray();

			Assert.Equal(new[] { "LeftForeArm", "RightForeArm", "LeftLeg", "RightLeg" }, hinges);
			Dictionary<string, RagdollSegmentSpec> byBone = RiderRagdollRig.Segments.ToDictionary(s => s.Bone);
			Assert.Equal(-1, byBone["LeftForeArm"].FlexionSign);
			Assert.Equal(1, byBone["RightForeArm"].FlexionSign);
			Assert.Equal(-1, byBone["LeftLeg"].FlexionSign);
		}

		[Fact]
		public void BodyAxes_AreSquareAndRightHanded()
		{
			// Rest positions of the hilldude skeleton in the board's frame, metres.
			var hips = new Vector3(0f, 0.922f, -0.024f);
			var neck = new Vector3(0.004f, 1.358f, -0.02f);
			var leftThigh = new Vector3(0f, 0.837f, -0.107f);
			var rightThigh = new Vector3(0f, 0.835f, 0.062f);

			RagdollMath.BodyAxes(hips, neck, leftThigh, rightThigh, out Vector3 up, out Vector3 right, out Vector3 forward);

			AssertOrthonormal(up, right, forward);
			Assert.True(up.Y > 0.99f);
			Assert.True(right.Z > 0.99f);
			Assert.True(forward.X > 0.99f);
			AssertClose(forward, Vector3.Cross(up, right));
		}

		[Fact]
		public void Frame_PointsXAlongTheSegmentAndZAlongTheHinge()
		{
			var along = new Vector3(0.1f, -1f, 0.05f);
			JointFrame frame = RagdollMath.Frame(along, Vector3.UnitZ, Vector3.UnitX);

			AssertClose(Vector3.Normalize(along), frame.X);
			AssertOrthonormal(frame.X, frame.Y, frame.Z);
			AssertClose(frame.Z, Vector3.Cross(frame.X, frame.Y));
			Assert.True(frame.Z.Z > 0.99f);
		}

		[Fact]
		public void Frame_UsesTheFallbackWhenTheHingeRunsAlongTheSegment()
		{
			JointFrame frame = RagdollMath.Frame(Vector3.UnitZ, Vector3.UnitZ, Vector3.UnitY);

			AssertOrthonormal(frame.X, frame.Y, frame.Z);
			AssertClose(Vector3.UnitY, frame.Z);
		}

		[Theory]
		[InlineData(1f, 0f, 0f, 30f)]
		[InlineData(0f, 1f, 0f, -20f)]
		[InlineData(0f, 0f, 1f, 75f)]
		[InlineData(0f, 0f, 1f, -110f)]
		public void Measure_ReadsARotationAboutOneAxisAsThatAngle(float x, float y, float z, float degrees)
		{
			var axis = new Vector3(x, y, z);
			Quaternion rotation = Quaternion.CreateFromAxisAngle(axis, RagdollMath.DegToRad(degrees));

			JointAngles angles = RagdollMath.Measure(rotation);

			Assert.Equal(x * degrees, RagdollMath.RadToDeg(angles.Twist), 3);
			Assert.Equal(y * degrees, RagdollMath.RadToDeg(angles.SwingY), 3);
			Assert.Equal(z * degrees, RagdollMath.RadToDeg(angles.SwingZ), 3);
		}

		[Theory]
		[InlineData(30f, 20f, 10f)]
		[InlineData(-45f, -35f, 60f)]
		[InlineData(10f, 80f, -70f)]
		public void Measure_SplitsSwingAndTwistLikeJolt(float twistDeg, float swingYDeg, float swingZDeg)
		{
			// Jolt reads a swing quaternion (0, y, z, w) as a pyramid: half angles atan2(y, w) and
			// atan2(z, w). The rotation is the swing applied after the twist about X.
			float twistHalf = RagdollMath.DegToRad(twistDeg) / 2f;
			Quaternion twist = new Quaternion(MathF.Sin(twistHalf), 0f, 0f, MathF.Cos(twistHalf));
			Quaternion swing = Quaternion.Normalize(new Quaternion(
				0f, MathF.Tan(RagdollMath.DegToRad(swingYDeg) / 2f), MathF.Tan(RagdollMath.DegToRad(swingZDeg) / 2f), 1f));

			// Hamilton product, as in Jolt: swing * twist applies the twist first.
			Quaternion rotation = swing * twist;
			JointAngles angles = RagdollMath.Measure(rotation);
			JointAngles negated = RagdollMath.Measure(Quaternion.Negate(rotation));

			Assert.Equal(twistDeg, RagdollMath.RadToDeg(angles.Twist), 3);
			Assert.Equal(swingYDeg, RagdollMath.RadToDeg(angles.SwingY), 3);
			Assert.Equal(swingZDeg, RagdollMath.RadToDeg(angles.SwingZ), 3);
			Assert.Equal(angles.Twist, negated.Twist, 5);
			Assert.Equal(angles.SwingY, negated.SwingY, 5);
			Assert.Equal(angles.SwingZ, negated.SwingZ, 5);
		}

		[Theory]
		[InlineData(0f, 30f, 40f, -1)]
		[InlineData(15f, -50f, 20f, 1)]
		[InlineData(-20f, 10f, -60f, -1)]
		[InlineData(35f, 170f, 120f, 1)]
		[InlineData(-5f, 95f, 90f, -1)]
		public void HingeRoll_PutsTheBendOnZInTheFlexionDirection(float twistDeg, float axisDeg, float bendDeg, int flexionSign)
		{
			// A bend about an axis in the Y-Z plane, axisDeg from Y, after a twist about X.
			float axisAngle = RagdollMath.DegToRad(axisDeg);
			var axis = new Vector3(0f, MathF.Cos(axisAngle), MathF.Sin(axisAngle));
			Quaternion bend = Quaternion.CreateFromAxisAngle(axis, RagdollMath.DegToRad(bendDeg));
			Quaternion twist = Quaternion.CreateFromAxisAngle(Vector3.UnitX, RagdollMath.DegToRad(twistDeg));
			Quaternion rotation = bend * twist;

			float roll = RagdollMath.HingeRoll(rotation, flexionSign, RagdollMath.DegToRad(5f));
			Quaternion turn = Quaternion.CreateFromAxisAngle(Vector3.UnitX, roll);
			JointAngles angles = RagdollMath.Measure(Quaternion.Inverse(turn) * rotation * turn);

			Assert.InRange(roll, -MathF.PI, MathF.PI);
			Assert.Equal(twistDeg, RagdollMath.RadToDeg(angles.Twist), 2);
			Assert.Equal(0f, RagdollMath.RadToDeg(angles.SwingY), 2);
			Assert.Equal(flexionSign * MathF.Abs(bendDeg), RagdollMath.RadToDeg(angles.SwingZ), 2);
		}

		[Fact]
		public void HingeRoll_IsZeroForABendUnderTheMinimum()
		{
			Quaternion rotation = Quaternion.CreateFromAxisAngle(Vector3.Normalize(new Vector3(0f, 1f, 1f)), RagdollMath.DegToRad(3f));

			Assert.Equal(0f, RagdollMath.HingeRoll(rotation, 1, RagdollMath.DegToRad(5f)));
		}

		[Fact]
		public void JointLimits_NegateAndSwapTheAllowedRange()
		{
			RagdollMath.JointLimits(new AngleRange(-20f, 60f), out float lower, out float upper);

			Assert.Equal(RagdollMath.DegToRad(-60f), lower, 6);
			Assert.Equal(RagdollMath.DegToRad(20f), upper, 6);
		}

		[Fact]
		public void Including_WidensTheRangeOnlyWhereNeeded()
		{
			var range = new AngleRange(-30f, 20f);

			Assert.Equal(range, range.Including(0f, 5f));
			Assert.Equal(new AngleRange(-30f, 45f), range.Including(40f, 5f));
			Assert.Equal(new AngleRange(-55f, 20f), range.Including(-50f, 5f));
			Assert.Equal(new AngleRange(-30f, 175f), range.Including(178f, 5f));
			Assert.True(range.Contains(-30f));
			Assert.False(range.Contains(20.5f));
		}

		[Fact]
		public void LaunchVelocity_KeepsMoreOfTheMomentumHigherUp()
		{
			var before = new Vector3(0f, -1f, 12f);
			var after = new Vector3(0f, -1f, 2f);

			Vector3 feet = RagdollMath.LaunchVelocity(before, after, 0f, 0.6f);
			Vector3 middle = RagdollMath.LaunchVelocity(before, after, 0.5f, 0.6f);
			Vector3 head = RagdollMath.LaunchVelocity(before, after, 1f, 0.6f);

			AssertClose(new Vector3(0f, -1f, 8f), feet);
			AssertClose(new Vector3(0f, -1f, 10f), middle);
			AssertClose(before, head);
			AssertClose(before, RagdollMath.LaunchVelocity(before, after, 3f, 0.6f));
		}

		[Fact]
		public void SegmentOwners_GiveCarriedBonesTheirNearestSegmentAncestor()
		{
			// 0 root ─ 1 ─ 2 ─ 3      bones 0 and 2 have segments
			//          └ 4 ─ 5        bone 4 has a segment; bone 6 is a second root
			int[] parents = { -1, 0, 1, 2, 1, 4, -1 };
			int[] segmentBones = { 0, 2, 4 };

			int[] owners = RagdollMath.SegmentOwners(parents, segmentBones);

			Assert.Equal(new[] { 0, 0, 1, 1, 2, 2, -1 }, owners);
		}

		[Fact]
		public void FibonacciSphere_SpreadsUnitDirectionsEvenly()
		{
			Vector3[] directions = HullSampler.FibonacciSphere(96);

			Assert.Equal(96, directions.Length);
			Assert.All(directions, d => Assert.Equal(1f, d.Length(), 4));
			Vector3 mean = directions.Aggregate(Vector3.Zero, (sum, d) => sum + d) / directions.Length;
			Assert.True(mean.Length() < 0.02f, $"mean {mean}");
		}

		[Fact]
		public void ExtremePoints_PickOnlyHullCorners()
		{
			var points = new List<Vector3>();
			for (int i = 0; i < 8; i++)
			{
				points.Add(new Vector3((i & 1) == 0 ? -1f : 1f, (i & 2) == 0 ? -0.5f : 0.5f, (i & 4) == 0 ? -0.2f : 0.2f));
			}

			var random = new Random(3);
			for (int i = 0; i < 200; i++)
			{
				points.Add(new Vector3(
					(float)(random.NextDouble() * 1.8 - 0.9),
					(float)(random.NextDouble() * 0.9 - 0.45),
					(float)(random.NextDouble() * 0.36 - 0.18)));
			}

			List<int> chosen = HullSampler.ExtremePoints(points, HullSampler.FibonacciSphere(96));

			Assert.Equal(Enumerable.Range(0, 8), chosen.OrderBy(i => i));
		}

		[Fact]
		public void ExtremePoints_OfNoPointsIsEmpty()
		{
			Assert.Empty(HullSampler.ExtremePoints(new List<Vector3>(), HullSampler.FibonacciSphere(8)));
		}

		private static void AssertOrthonormal(Vector3 a, Vector3 b, Vector3 c)
		{
			Assert.Equal(1f, a.Length(), 4);
			Assert.Equal(1f, b.Length(), 4);
			Assert.Equal(1f, c.Length(), 4);
			Assert.Equal(0f, Vector3.Dot(a, b), 4);
			Assert.Equal(0f, Vector3.Dot(b, c), 4);
			Assert.Equal(0f, Vector3.Dot(a, c), 4);
		}

		private static void AssertClose(Vector3 expected, Vector3 actual)
		{
			Assert.True(Vector3.Distance(expected, actual) < 1e-4f, $"expected {expected}, got {actual}");
		}
	}
}

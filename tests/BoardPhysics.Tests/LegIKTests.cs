using System;
using System.Numerics;
using HillBomb3d.Rider;
using Xunit;

namespace HillBomb3d.Board.Physics.Tests
{
	public class LegIKTests
	{
		// The rider's left leg in the riding stance, metres: hip, knee and ankle joints.
		private static readonly Vector3 _hip = new Vector3(-0.024f, 0.885f, -0.108f);
		private static readonly Vector3 _knee = new Vector3(0.097f, 0.559f, -0.145f);
		private static readonly Vector3 _ankle = new Vector3(-0.080f, 0.175f, -0.129f);

		[Theory]
		[InlineData(0.30f, -0.60f, 0.05f)]
		[InlineData(0.10f, -0.40f, -0.20f)]
		[InlineData(-0.25f, -0.70f, 0.00f)]
		public void Solve_PutsTheAnkleOnAReachableTarget_AndKeepsBoneLengths(float x, float y, float z)
		{
			Vector3 hip = Vector3.Zero;
			var target = new Vector3(x, y, z);

			LegPose pose = LegIK.Solve(hip, 0.35f, 0.42f, target, new Vector3(1f, -0.3f, 0f));

			AssertClose(target, pose.Ankle);
			Assert.Equal(0.35f, Vector3.Distance(hip, pose.Knee), 5);
			Assert.Equal(0.42f, Vector3.Distance(pose.Knee, pose.Ankle), 5);
		}

		[Fact]
		public void Solve_BendsTheKneeTowardThePole()
		{
			var target = new Vector3(0f, -0.6f, 0f);

			LegPose forward = LegIK.Solve(Vector3.Zero, 0.35f, 0.42f, target, new Vector3(1f, -0.3f, 0f));
			LegPose backward = LegIK.Solve(Vector3.Zero, 0.35f, 0.42f, target, new Vector3(-1f, -0.3f, 0f));

			Assert.True(forward.Knee.X > 0.05f);
			Assert.True(backward.Knee.X < -0.05f);
		}

		[Fact]
		public void Solve_StraightensTowardATargetOutOfReach()
		{
			var target = new Vector3(0f, -2f, 0f);

			LegPose pose = LegIK.Solve(Vector3.Zero, 0.35f, 0.42f, target, new Vector3(1f, 0f, 0f));

			AssertClose(new Vector3(0f, -0.77f, 0f), pose.Ankle);
			AssertClose(new Vector3(0f, -0.35f, 0f), pose.Knee);
		}

		[Fact]
		public void FromTo_TurnsOneDirectionOntoAnother()
		{
			var pairs = new (Vector3 From, Vector3 To)[]
			{
				(Vector3.UnitX, Vector3.UnitY),
				(new Vector3(1f, 2f, 3f), new Vector3(-2f, 0.5f, 1f)),
				(Vector3.UnitZ, Vector3.UnitZ * 3f),
				(Vector3.UnitY, -Vector3.UnitY),
			};
			foreach ((Vector3 from, Vector3 to) in pairs)
			{
				Quaternion rotation = LegIK.FromTo(from, to);

				AssertClose(Vector3.Normalize(to), Vector3.Normalize(Vector3.Transform(from, rotation)));
				Assert.Equal(1f, rotation.Length(), 5);
			}
		}

		[Fact]
		public void SolveLeg_WithTheAnimatedHipAndAnkle_LeavesTheLegAsAnimated()
		{
			LegSolution solution = LegIK.SolveLeg(_hip, _knee, _ankle, _hip, _ankle, Vector3.UnitX);

			AssertClose(_knee, solution.Knee);
			AssertClose(_ankle, solution.Ankle);
			Assert.True(MathF.Abs(solution.ThighRotation.W) > 0.99999f);
			Assert.True(MathF.Abs(solution.ShinRotation.W) > 0.99999f);
		}

		[Theory]
		[InlineData(0.15f, 0f, 0f)]
		[InlineData(-0.15f, -0.03f, 0f)]
		[InlineData(0f, 0f, 0.05f)]
		public void SolveLeg_RotationsCarryTheAnimatedBonesOntoTheSolution(float shiftX, float shiftY, float targetZ)
		{
			Vector3 newHip = _hip + new Vector3(shiftX, shiftY, 0f);
			Vector3 target = _ankle + new Vector3(0f, 0f, targetZ);

			LegSolution solution = LegIK.SolveLeg(_hip, _knee, _ankle, newHip, target, Vector3.UnitX);

			AssertClose(target, solution.Ankle);
			AssertClose(solution.Knee - newHip, Vector3.Transform(_knee - _hip, solution.ThighRotation));
			AssertClose(solution.Ankle - solution.Knee, Vector3.Transform(_ankle - _knee, solution.ShinRotation));
		}

		[Fact]
		public void SolveLeg_KeepsTheKneeOnTheSideTheAnimationBendsIt()
		{
			// The animated knee is in front of the hip-ankle line (+x).
			Vector3 line = Vector3.Normalize(_ankle - _hip);
			Vector3 animatedBend = (_knee - _hip) - (Vector3.Dot(_knee - _hip, line) * line);
			Vector3 newHip = _hip + new Vector3(-0.15f, -0.02f, 0f);

			LegSolution solution = LegIK.SolveLeg(_hip, _knee, _ankle, newHip, _ankle, Vector3.UnitX);

			Vector3 newLine = Vector3.Normalize(solution.Ankle - newHip);
			Vector3 bend = (solution.Knee - newHip) - (Vector3.Dot(solution.Knee - newHip, newLine) * newLine);
			Assert.True(Vector3.Dot(Vector3.Normalize(bend), Vector3.Normalize(animatedBend)) > 0.9f);
		}

		[Fact]
		public void HipDrop_IsZeroWithinReach_AndRestoresTheReachOtherwise()
		{
			var ankle = Vector3.Zero;
			float reach = 0.7f;

			Assert.Equal(0f, LegIK.HipDrop(new Vector3(0.1f, 0.6f, 0f), ankle, Vector3.UnitY, reach));

			var hip = new Vector3(0.3f, 0.7f, 0f);
			float drop = LegIK.HipDrop(hip, ankle, Vector3.UnitY, reach);

			Assert.True(drop > 0f);
			Assert.Equal(reach, Vector3.Distance(hip - (Vector3.UnitY * drop), ankle), 5);
		}

		private static void AssertClose(Vector3 expected, Vector3 actual)
		{
			Assert.True(Vector3.Distance(expected, actual) < 1e-4f, $"expected {expected}, got {actual}");
		}
	}
}

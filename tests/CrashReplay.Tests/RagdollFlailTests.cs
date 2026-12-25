using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using HillBomb3d.Rider;
using Xunit;

namespace HillBomb3d.Replay.Tests
{
	public class RagdollFlailTests
	{
		private const float Dt = 1f / 60f;

		[Theory]
		[InlineData(0f, 0f, 0f)]
		[InlineData(30f, 20f, 10f)]
		[InlineData(-45f, -35f, 60f)]
		[InlineData(10f, 80f, -110f)]
		public void Compose_IsTheRotationThatMeasureSplits(float twistDeg, float swingYDeg, float swingZDeg)
		{
			JointAngles angles = RagdollMath.Measure(RagdollMath.Compose(Angles(twistDeg, swingYDeg, swingZDeg)));

			Assert.Equal(twistDeg, RagdollMath.RadToDeg(angles.Twist), 2);
			Assert.Equal(swingYDeg, RagdollMath.RadToDeg(angles.SwingY), 2);
			Assert.Equal(swingZDeg, RagdollMath.RadToDeg(angles.SwingZ), 2);
		}

		[Fact]
		public void Joints_FollowTheSegments()
		{
			Assert.Equal(RiderRagdollRig.Segments.Select(s => s.Bone), RagdollFlail.Joints.Select(j => j.Bone));
			Assert.Equal(0f, RagdollFlail.Joints[0].TorquePerKg);
			Assert.All(RagdollFlail.Joints.Skip(1), j => Assert.True(j.TorquePerKg > 0f));
		}

		[Fact]
		public void Targets_StayWithinTheJointLimits()
		{
			for (int k = 1; k < RagdollFlail.Joints.Count; k++)
			{
				RagdollSegmentSpec spec = RiderRagdollRig.Segments[k];
				for (float swings = 0f; swings < 1f; swings += 0.01f)
				{
					JointAngles target = RagdollFlail.Joints[k].Target(swings);
					Assert.True(spec.Twist.Contains(RagdollMath.RadToDeg(target.Twist)), $"{spec.Bone} twist after {swings} swings");
					Assert.True(spec.SwingY.Contains(RagdollMath.RadToDeg(target.SwingY)), $"{spec.Bone} swing Y after {swings} swings");
					Assert.True(spec.SwingZ.Contains(RagdollMath.RadToDeg(target.SwingZ)), $"{spec.Bone} swing Z after {swings} swings");
				}
			}
		}

		[Fact]
		public void Targets_AreFarOpenerThanTheTuck()
		{
			// The tuck folds the hips to 90–120° and the knees to about 95°.
			for (float swings = 0f; swings < 1f; swings += 0.01f)
			{
				Assert.InRange(RagdollMath.RadToDeg(Joint("LeftUpLeg").Target(swings).SwingZ), -10f, 60f);
				Assert.InRange(RagdollMath.RadToDeg(Joint("RightUpLeg").Target(swings).SwingZ), -10f, 60f);
				Assert.InRange(RagdollMath.RadToDeg(Joint("LeftLeg").Target(swings).SwingZ), -70f, 0f);
				Assert.InRange(RagdollMath.RadToDeg(Joint("RightLeg").Target(swings).SwingZ), -70f, 0f);
			}
		}

		[Theory]
		[InlineData("Arm")]
		[InlineData("ForeArm")]
		[InlineData("UpLeg")]
		[InlineData("Leg")]
		[InlineData("Foot")]
		public void LeftAndRight_DoTheSameInTurn(string limb)
		{
			bool isArm = limb.EndsWith("Arm", StringComparison.Ordinal);
			for (float swings = 0f; swings < 1f; swings += 0.05f)
			{
				JointAngles left = Joint("Left" + limb).Target(swings);
				JointAngles right = Joint("Right" + limb).Target(swings + 0.5f);

				Assert.Equal(-left.Twist, right.Twist, 4);
				Assert.Equal(isArm ? left.SwingY : -left.SwingY, right.SwingY, 4);
				Assert.Equal(isArm ? -left.SwingZ : left.SwingZ, right.SwingZ, 4);
			}
		}

		[Theory]
		[InlineData(20f, -60f, 80f)]
		[InlineData(-30f, 45f, -100f)]
		[InlineData(5f, 0f, 118f)]
		public void Rate_TurnsAJointToItsTarget(float twistDeg, float swingYDeg, float swingZDeg)
		{
			JointAngles target = Angles(-10f, 15f, 25f);
			Quaternion goal = RagdollMath.Compose(target);
			Quaternion relative = RagdollMath.Compose(Angles(twistDeg, swingYDeg, swingZDeg));
			float last = AngleBetween(relative, goal);

			for (int step = 0; step < 60; step++)
			{
				Vector3 rate = RagdollFlail.Rate(relative, target);
				if (rate.Length() > 1e-4f)
				{
					// The rate turns the child about its own joint axes.
					relative = Quaternion.Normalize(
						relative * Quaternion.CreateFromAxisAngle(Vector3.Normalize(rate), rate.Length() * Dt));
				}

				float now = AngleBetween(relative, goal);
				Assert.True(now <= last + 0.1f, $"{now} degrees after {last} in step {step}");
				last = now;
			}

			Assert.InRange(last, 0f, 0.5f);
		}

		[Fact]
		public void Rate_IsTheSameForBothSignsOfTheQuaternionAndLimited()
		{
			JointAngles target = Angles(0f, 0f, 20f);
			Quaternion near = RagdollMath.Compose(Angles(0f, 0f, 10f));
			Quaternion far = RagdollMath.Compose(Angles(0f, 0f, -100f));

			AssertClose(RagdollFlail.Rate(near, target), RagdollFlail.Rate(Quaternion.Negate(near), target));
			Assert.True(RagdollFlail.Rate(near, target).Z > 0f);
			Assert.Equal(Vector3.Zero, RagdollFlail.Rate(RagdollMath.Compose(target), target));

			// Far off the rate no longer grows with the distance.
			Quaternion farther = RagdollMath.Compose(Angles(0f, 0f, -130f));
			Assert.Equal(RagdollFlail.Rate(far, target).Length(), RagdollFlail.Rate(farther, target).Length(), 3);
		}

		[Fact]
		public void HingeRate_ClosesTheBendAndIsLimitedAsWell()
		{
			JointAngles target = Angles(0f, 0f, -40f);

			Assert.True(RagdollFlail.HingeRate(RagdollMath.DegToRad(-50f), target) > 0f);
			Assert.True(RagdollFlail.HingeRate(RagdollMath.DegToRad(-30f), target) < 0f);
			Assert.Equal(0f, RagdollFlail.HingeRate(target.SwingZ, target));
			Assert.Equal(
				RagdollFlail.HingeRate(RagdollMath.DegToRad(-110f), target),
				RagdollFlail.HingeRate(RagdollMath.DegToRad(-125f), target));
		}

		[Fact]
		public void Fade_ASlowCrashDoesNotFlail()
		{
			var fade = new FlailFade();
			fade.Start(fade.MinCrashSpeed);
			Assert.True(fade.Over);

			fade.Update(2f, Dt);
			Assert.Equal(0f, fade.Strength);
		}

		[Theory]
		[InlineData(6f, 0.5f)]
		[InlineData(9f, 1f)]
		[InlineData(25f, 1f)]
		public void Fade_SetsInAfterTheImpactAsStrongAsTheCrashWasFast(float crashSpeed, float strength)
		{
			var fade = new FlailFade();
			fade.Start(crashSpeed);
			Assert.Equal(0f, fade.Strength);
			Assert.False(fade.Over);

			Run(fade, 1f, fade.OnsetSeconds / 3f);
			Assert.Equal(strength / 3f, fade.Strength, 4);

			Run(fade, 1f, fade.OnsetSeconds);
			Assert.Equal(strength, fade.Strength, 4);
		}

		[Fact]
		public void Fade_EndsTheFlailOnceTheBodyHasSlowedDown()
		{
			var fade = new FlailFade();
			fade.Start(20f);
			Run(fade, 8f, 1.5f);
			Assert.Equal(1f, fade.Strength);

			Run(fade, 1f, fade.FadeSeconds / 2f);
			Assert.Equal(0.5f, fade.Strength, 2);

			// A body that speeds up again, as down a slope, does not bring the flail back.
			Run(fade, 8f, (fade.FadeSeconds / 2f) + (2f * Dt));
			Assert.Equal(0f, fade.Strength);
			Assert.True(fade.Over);
		}

		[Fact]
		public void Fade_EndsTheFlailOfABodyThatStaysFast()
		{
			var fade = new FlailFade();
			fade.Start(20f);
			Run(fade, 15f, fade.MaxSeconds);
			Assert.Equal(1f, fade.Strength, 1);

			Run(fade, 15f, fade.FadeSeconds + (2f * Dt));
			Assert.True(fade.Over);

			fade.Start(20f);
			Assert.False(fade.Over);
			Run(fade, 15f, fade.HoldSeconds);
			Assert.Equal(1f, fade.Strength);
		}

		private static void Run(FlailFade fade, float speed, float seconds)
		{
			for (int step = 0; step < (int)MathF.Round(seconds / Dt); step++)
			{
				fade.Update(speed, Dt);
			}
		}

		private static FlailJoint Joint(string bone)
		{
			return RagdollFlail.Joints.Single(j => j.Bone == bone);
		}

		private static JointAngles Angles(float twistDeg, float swingYDeg, float swingZDeg)
		{
			return new JointAngles(RagdollMath.DegToRad(twistDeg), RagdollMath.DegToRad(swingYDeg), RagdollMath.DegToRad(swingZDeg));
		}

		private static float AngleBetween(Quaternion a, Quaternion b)
		{
			Quaternion turn = Quaternion.Conjugate(a) * b;
			float sine = new Vector3(turn.X, turn.Y, turn.Z).Length();
			return RagdollMath.RadToDeg(2f * MathF.Atan2(sine, MathF.Abs(turn.W)));
		}

		private static void AssertClose(Vector3 expected, Vector3 actual)
		{
			Assert.True(Vector3.Distance(expected, actual) < 1e-4f, $"expected {expected}, got {actual}");
		}
	}
}

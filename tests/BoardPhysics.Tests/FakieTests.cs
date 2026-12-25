using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;

namespace HillBomb3d.Board.Physics.Tests
{
	/// <summary>The end of the board the rider faces: the nose, or the tail when the board rolls backward.</summary>
	public class FakieTests
	{
		private static readonly float Hill = Simulation.Deg(17f);

		[Fact]
		public void HalfATurnInTheAir_LandsFakie_AndATuckSpeedsItUp()
		{
			SkateboardTuning tuning = SkateboardTuning.Default;
			tuning.WobbleMaxLateralAccel = 0f;
			SkateboardMotion motion = Spin(10f, Simulation.Deg(178f), tuning);
			Assert.True(motion.Fakie);

			List<Sample> tuck = Simulation.Run(motion, SkateboardSetup.Street, tuning, Hill, 2f, _ => Simulation.Forward());

			Assert.All(tuck, s => Assert.True(s.Fakie));
			Assert.All(tuck, s => Assert.Equal(RiderStance.Tucked, s.Stance));
			Assert.Equal(MathF.PI, MathF.Abs(motion.SlipAngle), 3);
			Assert.True(motion.Speed > 15f);
			Assert.InRange(motion.TravelYaw, -Simulation.Deg(2f), Simulation.Deg(2f)); // the wheels turn the course to the board
		}

		[Fact]
		public void AFullTurnInTheAir_FacesTheTailOnlyWhileItLeads()
		{
			SkateboardTuning tuning = SkateboardTuning.Default;
			var motion = new SkateboardMotion();
			motion.SetRolling(10f, 0f);
			var turned = new List<float>();
			float angle = 0f;
			bool last = false;
			while (angle < MathF.Tau)
			{
				motion.StepAirborne(SkateboardSetup.Street, tuning, Simulation.Steer(1f, slide: true), 0.002f);
				angle += tuning.AirSpinRate * 0.002f;
				if (motion.Fakie != last)
				{
					turned.Add(angle);
					last = motion.Fakie;
				}
			}

			// 10° past sideways each time.
			Assert.Equal(2, turned.Count);
			Assert.InRange(turned[0], Simulation.Deg(100f), Simulation.Deg(101f));
			Assert.InRange(turned[1], Simulation.Deg(280f), Simulation.Deg(281f));
		}

		[Theory]
		[InlineData(85f, false)]
		[InlineData(95f, true)]
		public void LandingNearSideways_TheRiderFacesTheEndTheBoardStraightensTo(float spinDeg, bool fakie)
		{
			SkateboardTuning tuning = SkateboardTuning.Default;
			tuning.WobbleMaxLateralAccel = 0f;
			foreach (BoardInput input in new[] { Simulation.Steer(0f), Simulation.Forward() })
			{
				SkateboardMotion motion = Spin(15f, Simulation.Deg(spinDeg), tuning);
				List<Sample> landed = Simulation.Run(motion, SkateboardSetup.Street, tuning, Hill, 1f, _ => input);

				Assert.Equal(fakie, motion.Fakie);
				Assert.Equal(fakie ? MathF.PI : 0f, MathF.Abs(motion.SlipAngle), 1);

				// Turned around at most once, and at once when the rider tucks on landing.
				int turns = landed.Zip(landed.Skip(1)).Count(pair => pair.First.Fakie != pair.Second.Fakie);
				Assert.InRange(turns, 0, input.Forward ? 0 : 1);
			}
		}

		[Fact]
		public void APowerslide_DoesNotTurnTheRider_AndOutOfFakieItEndsNoseFirst()
		{
			SkateboardTuning tuning = SkateboardTuning.Default;
			tuning.WobbleMaxLateralAccel = 0f;
			foreach (float steer in new[] { -1f, 1f })
			{
				var regular = new SkateboardMotion();
				regular.SetRolling(15f, 0f);
				List<Sample> slide = Simulation.Run(regular, SkateboardSetup.Street, tuning, Hill, 1.5f, t => Simulation.Steer(steer, slide: t < 0.8f));
				Assert.Contains(slide, s => MathF.Abs(s.BoardYaw - s.TravelYaw) > Simulation.Deg(70f));
				Assert.All(slide, s => Assert.False(s.Fakie));

				SkateboardMotion fakie = Spin(15f, MathF.PI, tuning);
				List<Sample> revert = Simulation.Run(fakie, SkateboardSetup.Street, tuning, Hill, 1.5f, t => Simulation.Steer(steer, slide: t < 0.8f));
				Assert.True(revert[0].Fakie);
				Assert.False(fakie.Fakie);
				Assert.Single(revert.Zip(revert.Skip(1)), pair => pair.First.Fakie != pair.Second.Fakie);
				Assert.InRange(MathF.Abs(fakie.SlipAngle), 0f, Simulation.Deg(5f));
			}
		}

		[Fact]
		public void RollingBackDown_TheRiderTurnsAroundAtOneMetrePerSecond()
		{
			// Released at rest facing straight uphill.
			var motion = new SkateboardMotion();
			motion.Reset(MathF.PI);

			List<Sample> samples = Simulation.Run(motion, SkateboardSetup.Street, Simulation.Frictionless(), Hill, 2f, _ => Simulation.Steer(0f));

			Assert.All(samples, s => Assert.Equal(s.Speed >= 1f, s.Fakie));
			Assert.Contains(samples, s => s.Fakie);
			Assert.Contains(samples, s => !s.Fakie);
		}

		[Fact]
		public void ATuckWhileRollingBackSlowly_FacesTheTailFromItsFirstStep()
		{
			SkateboardTuning tuning = Simulation.Frictionless();
			var motion = new SkateboardMotion();
			motion.Reset(MathF.PI);
			Simulation.Run(motion, SkateboardSetup.Street, tuning, Hill, 0.1f, _ => Simulation.Steer(0f));
			Assert.InRange(motion.Speed, 0.1f, 0.5f);
			Assert.False(motion.Fakie);

			Sample first = Simulation.Run(motion, SkateboardSetup.Street, tuning, Hill, Simulation.Dt, _ => Simulation.Forward())[0];

			Assert.Equal(RiderStance.Tucked, first.Stance);
			Assert.True(first.Fakie);
		}

		[Fact]
		public void APushSlowerThanOneMetrePerSecond_TurnsTheRiderBackToTheNose()
		{
			SkateboardTuning tuning = Simulation.Frictionless();
			SkateboardMotion motion = Spin(3f, MathF.PI, tuning);
			motion.Speed = 0.5f;
			Simulation.Run(motion, SkateboardSetup.Street, tuning, 0f, 0.5f, _ => Simulation.Steer(0f));
			Assert.True(motion.Fakie); // slow, but not turned around without a reason

			List<Sample> push = Simulation.Run(motion, SkateboardSetup.Street, tuning, 0f, tuning.PushDuration, _ => Simulation.Forward());

			Assert.All(push, s => Assert.False(s.Fakie));
			Assert.Equal(tuning.PushSpeedGain - 0.5f, motion.Speed, 3);
			Assert.Equal(0f, motion.SlipAngle, 3);
		}

		[Fact]
		public void APushThatTheHillOvercomes_IsFinishedFacingTheNose()
		{
			// Uphill at 20°: the board stops and rolls back faster than 1 m/s before the push ends.
			SkateboardTuning tuning = Simulation.Frictionless();
			var motion = new SkateboardMotion();
			motion.SetRolling(0.5f, MathF.PI);

			List<Sample> push = Simulation.Run(motion, SkateboardSetup.Street, tuning, Simulation.Deg(20f), tuning.PushDuration, _ => Simulation.Forward());

			Assert.All(push, s => Assert.Equal(RiderStance.Pushing, s.Stance));
			Assert.All(push, s => Assert.False(s.Fakie));
			float along = tuning.Gravity * MathF.Sin(Simulation.Deg(20f)) * tuning.PushDuration;
			Assert.Equal(along - 0.5f - tuning.PushSpeedGain, motion.Speed, 2);
			Assert.True(motion.Speed > 1f);

			Sample next = Simulation.Run(motion, SkateboardSetup.Street, tuning, Simulation.Deg(20f), 2f * Simulation.Dt, _ => Simulation.Forward())[^1];
			Assert.Equal(RiderStance.Tucked, next.Stance);
			Assert.True(next.Fakie);
		}

		[Fact]
		public void ResetAndSetRolling_FaceTheNose()
		{
			SkateboardMotion motion = Spin(10f, MathF.PI, SkateboardTuning.Default);
			Assert.True(motion.Fakie);
			motion.SetRolling(10f, 0f);
			Assert.False(motion.Fakie);

			motion = Spin(10f, MathF.PI, SkateboardTuning.Default);
			motion.Reset(0f);
			Assert.False(motion.Fakie);
		}

		/// <summary>A board in the air that has spun by <paramref name="angle"/> to the right while travelling along yaw 0.</summary>
		private static SkateboardMotion Spin(float speed, float angle, SkateboardTuning tuning)
		{
			var motion = new SkateboardMotion();
			motion.SetRolling(speed, 0f);
			const int Steps = 30;
			for (int i = 0; i < Steps; i++)
			{
				motion.StepAirborne(SkateboardSetup.Street, tuning, Simulation.Steer(1f, slide: true), angle / tuning.AirSpinRate / Steps);
			}

			return motion;
		}
	}
}

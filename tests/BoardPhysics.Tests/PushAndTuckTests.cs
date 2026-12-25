using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;

namespace HillBomb3d.Board.Physics.Tests
{
	/// <summary>The forward input of <see cref="SkateboardMotion"/>: pushes on the flat, a tuck downhill or at speed.</summary>
	public class PushAndTuckTests
	{
		private static readonly float Hill = Simulation.Deg(17f);

		[Fact]
		public void HeldOnTheFlat_AddsTheSameSpeedPerPush_ThenTucksAtTheSpeedLimit()
		{
			SkateboardTuning tuning = Simulation.Frictionless();
			tuning.PushMaxSpeed = 5f; // passed by the fourth push of 1.5 m/s
			var motion = new SkateboardMotion();
			motion.Reset(0f);

			List<Sample> samples = Simulation.Run(motion, SkateboardSetup.Street, tuning, 0f, 6f, _ => Simulation.Forward());

			for (int push = 1; push <= 4; push++)
			{
				Sample end = samples.Last(s => s.Time <= (push * tuning.PushDuration) + (0.5f * Simulation.Dt));
				Assert.Equal(RiderStance.Pushing, end.Stance);
				Assert.Equal(push * tuning.PushSpeedGain, end.Speed, 3);
			}

			Sample[] tucked = samples.Where(s => s.Stance == RiderStance.Tucked).ToArray();
			Assert.InRange(tucked[0].Time, 4f * tuning.PushDuration, (4f * tuning.PushDuration) + (2.5f * Simulation.Dt));
			Assert.Equal(RiderStance.Tucked, samples[^1].Stance);
			float acceleration = (tucked[^1].Speed - tucked[0].Speed) / (tucked[^1].Time - tucked[0].Time);
			Assert.Equal(tuning.TuckAcceleration, acceleration, 2);
		}

		[Fact]
		public void Push_SpeedsUpOnlyWhileTheFootIsOnTheGround()
		{
			SkateboardTuning tuning = Simulation.Frictionless();
			var motion = new SkateboardMotion();
			motion.SetRolling(2f, 0f);

			List<Sample> samples = Simulation.Run(motion, SkateboardSetup.Street, tuning, 0f, tuning.PushDuration, _ => Simulation.Forward());

			Assert.All(samples.Where(s => s.Time <= 0.3f * tuning.PushDuration), s => Assert.Equal(2f, s.Speed, 4));
			Assert.All(samples.Where(s => s.Time >= 0.67f * tuning.PushDuration), s => Assert.Equal(2f + tuning.PushSpeedGain, s.Speed, 4));
			Assert.All(samples.Zip(samples.Skip(1)), pair => Assert.True(pair.Second.Speed >= pair.First.Speed - 1e-5f));
		}

		[Fact]
		public void Tap_FinishesOnePush_ThenTheRiderRidesOn()
		{
			SkateboardTuning tuning = Simulation.Frictionless();
			var motion = new SkateboardMotion();
			motion.Reset(0f);

			List<Sample> samples = Simulation.Run(motion, SkateboardSetup.Street, tuning, 0f, 3f, t => t < 0.05f ? Simulation.Forward() : Simulation.Steer(0f));

			Assert.All(samples.Where(s => s.Time < tuning.PushDuration - Simulation.Dt), s => Assert.Equal(RiderStance.Pushing, s.Stance));
			Assert.All(samples.Where(s => s.Time > tuning.PushDuration + (2f * Simulation.Dt)), s => Assert.Equal(RiderStance.Riding, s.Stance));
			Assert.Equal(tuning.PushSpeedGain, motion.Speed, 3);
			Assert.Equal(0f, motion.PushProgress);
		}

		[Theory]
		[InlineData(17f, 0f, RiderStance.Tucked)] // downhill, at any speed
		[InlineData(17f, 3f, RiderStance.Tucked)]
		[InlineData(17f, 20f, RiderStance.Tucked)]
		[InlineData(5.1f, 1f, RiderStance.Tucked)] // either side of the 5° that count as downhill
		[InlineData(4.9f, 1f, RiderStance.Pushing)]
		[InlineData(0f, 5.9f, RiderStance.Pushing)] // on the flat the speed decides
		[InlineData(0f, 6.1f, RiderStance.Tucked)]
		[InlineData(-17f, 3f, RiderStance.Pushing)] // uphill too
		[InlineData(-17f, 6.1f, RiderStance.Tucked)]
		public void SlopeAndSpeed_DecideBetweenPushAndTuck(float slopeDeg, float speed, RiderStance expected)
		{
			var motion = new SkateboardMotion();
			motion.SetRolling(speed, 0f);

			motion.StepGrounded(SkateboardSetup.Street, SkateboardTuning.Default, Simulation.Forward(), GroundSample.Slope(Simulation.Deg(slopeDeg), 0f, 9.8f), Simulation.Dt);

			Assert.Equal(expected, motion.Stance);
		}

		[Fact]
		public void PushFromRestOnASlightUphill_DrivesTheNoseForward()
		{
			// The board starts to roll back before the foot is on the ground.
			SkateboardTuning tuning = Simulation.Frictionless();
			var motion = new SkateboardMotion();
			motion.Reset(MathF.PI);

			Simulation.Run(motion, SkateboardSetup.Street, tuning, Simulation.Deg(3f), tuning.PushDuration, _ => Simulation.Forward());

			float lostToGravity = tuning.Gravity * MathF.Sin(Simulation.Deg(3f)) * tuning.PushDuration;
			Assert.Equal(tuning.PushSpeedGain - lostToGravity, motion.Speed, 2);
			Assert.Equal(0f, motion.SlipAngle, 3);
		}

		[Fact]
		public void PushWhileRollingBackward_SpeedsUpTheRoll()
		{
			SkateboardTuning tuning = Simulation.Frictionless();
			var motion = new SkateboardMotion();
			motion.SetRolling(3f, 0f);
			motion.BoardYaw = MathF.PI;

			Simulation.Run(motion, SkateboardSetup.Street, tuning, 0f, tuning.PushDuration, _ => Simulation.Forward());

			Assert.Equal(3f + tuning.PushSpeedGain, motion.Speed, 3);
			Assert.Equal(0f, motion.TravelYaw, 3);
		}

		[Fact]
		public void Tuck_ReachesTheAnalyticTerminalSpeed_AboveTheUprightOne()
		{
			SkateboardTuning tuning = SkateboardTuning.Default;
			tuning.RollingResistance = 0f;
			tuning.WobbleMaxLateralAccel = 0f;
			var motion = new SkateboardMotion();
			motion.Reset(0f);

			Simulation.Run(motion, SkateboardSetup.Street, tuning, Hill, 90f, _ => Simulation.Forward());

			float gravity = tuning.Gravity * MathF.Sin(Hill);
			float terminal = MathF.Sqrt((gravity + tuning.TuckAcceleration) / (tuning.TuckDragFactor * tuning.DragPerMass));
			Assert.Equal(terminal, motion.Speed, 1);
			Assert.True(terminal > 1.4f * MathF.Sqrt(gravity / tuning.DragPerMass));
			Assert.Equal(0f, motion.TravelYaw, 5);
		}

		[Fact]
		public void Tuck_LimitsTheTurn_ToItsShareOfTheUprightTurn()
		{
			// Soft wheels hold the full upright turn, so that the rider alone limits it. The turn is
			// limited by the trucks at the low speed and by the rider's lean at the high one.
			SkateboardSetup setup = Simulation.Setup(wheel: 78f);
			SkateboardTuning tuning = Simulation.Frictionless();
			tuning.PushMaxSpeed = 0f;
			tuning.TuckAcceleration = 0f;
			foreach (float speed in new[] { 1.5f, 15f })
			{
				Sample upright = Turn(speed, Simulation.Steer(1f));
				Sample tucked = Turn(speed, Simulation.Forward(1f));

				Assert.Equal(RiderStance.Tucked, tucked.Stance);
				Assert.False(upright.Skidding);
				float share = Curvature(tucked) / Curvature(upright);
				Assert.InRange(share, tuning.TuckSteerFactor - 0.03f, tuning.TuckSteerFactor + 0.03f);
			}

			Sample Turn(float speed, BoardInput input)
			{
				var motion = new SkateboardMotion();
				motion.SetRolling(speed, 0f);
				return Simulation.Run(motion, setup, tuning, 0f, 1f, _ => input)[^1];
			}

			static float Curvature(Sample sample) => MathF.Abs(sample.LateralAccel) / (sample.Speed * sample.Speed);
		}

		[Fact]
		public void ReleasingForward_EndsTheTuck()
		{
			SkateboardTuning tuning = Simulation.Frictionless();
			var motion = new SkateboardMotion();
			motion.SetRolling(10f, 0f);

			List<Sample> samples = Simulation.Run(motion, SkateboardSetup.Street, tuning, 0f, 2f, t => t < 1f ? Simulation.Forward() : Simulation.Steer(0f));

			Assert.All(samples.Where(s => s.Time <= 1f), s => Assert.Equal(RiderStance.Tucked, s.Stance));
			Assert.All(samples.Where(s => s.Time > 1f + Simulation.Dt), s => Assert.Equal(RiderStance.Riding, s.Stance));
			Assert.Equal(10f + tuning.TuckAcceleration, motion.Speed, 2);
		}

		[Theory]
		[InlineData(4f)] // in a push
		[InlineData(12f)] // in a tuck
		public void Powerslide_EndsPushAndTuck(float speed)
		{
			SkateboardTuning tuning = SkateboardTuning.Default;
			SkateboardMotion withForward = Slide(Simulation.Forward(1f, slide: true));
			SkateboardMotion without = Slide(Simulation.Steer(1f, slide: true));

			Assert.Equal(RiderStance.Riding, withForward.Stance);
			Assert.True(withForward.Powersliding);
			Assert.Equal(without.Speed, withForward.Speed);
			Assert.Equal(without.TravelYaw, withForward.TravelYaw);

			SkateboardMotion Slide(BoardInput input)
			{
				var motion = new SkateboardMotion();
				motion.SetRolling(speed, 0f);
				Simulation.Run(motion, SkateboardSetup.Street, tuning, 0f, 0.1f, _ => Simulation.Forward());
				Assert.NotEqual(RiderStance.Riding, motion.Stance);
				Simulation.Run(motion, SkateboardSetup.Street, tuning, 0f, 0.3f, _ => input);
				return motion;
			}
		}

		[Fact]
		public void InTheAir_ATuckLastsWhileHeld_WithItsDragAndSteering()
		{
			SkateboardSetup setup = SkateboardSetup.Street;
			SkateboardTuning tuning = SkateboardTuning.Default;
			tuning.WobbleMaxLateralAccel = 0f;
			var motion = new SkateboardMotion();
			motion.SetRolling(20f, 0f);
			motion.StepGrounded(setup, tuning, Simulation.Forward(), GroundSample.Flat, Simulation.Dt);
			float speed = motion.Speed;

			motion.StepAirborne(setup, tuning, Simulation.Forward(1f), 0.1f);
			Assert.Equal(RiderStance.Tucked, motion.Stance);
			Assert.Equal(speed - (tuning.TuckDragFactor * tuning.DragPerMass * speed * speed * 0.1f), motion.Speed, 4);
			Assert.Equal(-tuning.TuckSteerFactor * tuning.AirSteerRate * 0.1f, motion.TravelYaw, 5);

			// Released, and not taken up again before the landing.
			motion.StepAirborne(setup, tuning, Simulation.Steer(0f), 0.1f);
			Assert.Equal(RiderStance.Riding, motion.Stance);
			motion.StepAirborne(setup, tuning, Simulation.Forward(), 0.1f);
			Assert.Equal(RiderStance.Riding, motion.Stance);
			motion.StepGrounded(setup, tuning, Simulation.Forward(), GroundSample.Flat, Simulation.Dt);
			Assert.Equal(RiderStance.Tucked, motion.Stance);
		}

		[Fact]
		public void InTheAir_APushAndASpinEndTheStance()
		{
			SkateboardSetup setup = SkateboardSetup.Street;
			SkateboardTuning tuning = SkateboardTuning.Default;
			tuning.WobbleMaxLateralAccel = 0f;
			var pushing = new SkateboardMotion();
			pushing.Reset(0f);
			Simulation.Run(pushing, setup, tuning, 0f, 0.3f, _ => Simulation.Forward());
			Assert.Equal(RiderStance.Pushing, pushing.Stance);

			pushing.StepAirborne(setup, tuning, Simulation.Forward(), Simulation.Dt);
			Assert.Equal(RiderStance.Riding, pushing.Stance);
			Assert.Equal(0f, pushing.PushProgress);

			var spinning = new SkateboardMotion();
			spinning.SetRolling(20f, 0f);
			spinning.StepGrounded(setup, tuning, Simulation.Forward(), GroundSample.Flat, Simulation.Dt);
			spinning.StepAirborne(setup, tuning, Simulation.Forward(1f, slide: true), Simulation.Dt);
			Assert.Equal(RiderStance.Riding, spinning.Stance);
			Assert.Equal(-tuning.AirSpinRate * Simulation.Dt, spinning.BoardYaw, 5);
		}

		[Fact]
		public void Results_DoNotDependOnTheStepRate()
		{
			float Run(float dt)
			{
				var motion = new SkateboardMotion();
				motion.Reset(0f);
				Simulation.Run(motion, SkateboardSetup.Street, SkateboardTuning.Default, 0f, 8f, _ => Simulation.Forward(), dt);
				return motion.Speed;
			}

			float speed60 = Run(1f / 60f);
			Assert.InRange(Run(1f / 240f), speed60 * 0.99f, speed60 * 1.01f);
			Assert.InRange(Run(1f / 25f), speed60 * 0.99f, speed60 * 1.01f);
		}
	}
}

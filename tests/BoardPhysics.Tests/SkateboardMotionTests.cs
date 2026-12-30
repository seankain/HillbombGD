using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;

namespace HillBomb3d.Board.Physics.Tests
{
	public class SkateboardMotionTests
	{
		private static readonly float Hill = Simulation.Deg(17f);

		[Fact]
		public void StraightRun_ReachesTheAnalyticTerminalSpeed_WithoutTurning()
		{
			SkateboardTuning tuning = SkateboardTuning.Default;
			tuning.RollingResistance = 0f;
			tuning.WobbleMaxLateralAccel = 0f;
			var motion = new SkateboardMotion();
			motion.Reset(0f);

			Simulation.Run(motion, SkateboardSetup.Street, tuning, Hill, 90f, _ => Simulation.Steer(0f));

			float terminal = MathF.Sqrt(tuning.Gravity * MathF.Sin(Hill) / tuning.DragPerMass);
			Assert.Equal(terminal, motion.Speed, 1);
			Assert.Equal(0f, motion.TravelYaw, 5);
			Assert.Equal(0f, motion.BoardYaw, 5);
		}

		[Theory]
		[InlineData(0f)]
		[InlineData(0.5f)]
		[InlineData(1f)]
		public void SlowTurn_FollowsTheTruckLimitedMinimumRadius(float tightness)
		{
			SkateboardSetup setup = Simulation.Setup(tightness: tightness);
			var motion = new SkateboardMotion();
			motion.SetRolling(1.5f, 0f);

			List<Sample> samples = Simulation.Run(motion, setup, Simulation.Frictionless(), 0f, 2f, _ => Simulation.Steer(1f));

			Sample last = samples[^1];
			float pathCurvature = MathF.Abs(last.LateralAccel) / (last.Speed * last.Speed);
			Assert.False(last.Skidding);
			Assert.InRange(pathCurvature, 0.99f / setup.MinTurnRadius, 1.01f / setup.MinTurnRadius);
			Assert.True(samples.First(s => s.Time >= 0.3f).TravelYaw < 0f, "right input turns right (yaw decreases)");
		}

		[Fact]
		public void FastTurn_IsLimitedByRiderLean_NotByTruckTightness()
		{
			SkateboardTuning tuning = Simulation.Frictionless();
			float leanAccel = tuning.Gravity * MathF.Tan(tuning.RiderMaxLean);
			var accelerations = new List<float>();
			foreach (float tightness in new[] { 0f, 1f })
			{
				// Soft wheels grip more than the rider's lean asks for.
				SkateboardSetup setup = Simulation.Setup(tightness: tightness, wheel: 78f);
				var motion = new SkateboardMotion();
				motion.SetRolling(15f, 0f);

				List<Sample> samples = Simulation.Run(motion, setup, tuning, 0f, 1.5f, _ => Simulation.Steer(1f));

				Assert.DoesNotContain(samples, s => s.Skidding);
				accelerations.Add(MathF.Abs(samples[^1].LateralAccel));
			}

			// Equal for loose and tight trucks; a little under the lean limit because the deck lags
			// the target tilt, which grows as cornering drag slows the board.
			Assert.Equal(accelerations[0], accelerations[1], 3);
			Assert.InRange(accelerations[0], 0.97f * leanAccel, leanAccel);
		}

		[Fact]
		public void PathAcceleration_NeverExceedsStaticGrip_AndSkidsAtSlidingGrip()
		{
			SkateboardSetup setup = Simulation.Setup(wheel: 101f);
			SkateboardTuning tuning = Simulation.Frictionless();
			var motion = new SkateboardMotion();
			motion.SetRolling(20f, 0f);

			List<Sample> samples = Simulation.Run(motion, setup, tuning, 0f, 2f, _ => Simulation.Steer(1f));

			float staticLimit = setup.StaticGrip * tuning.Gravity;
			float slidingLimit = setup.SlidingGrip * tuning.Gravity;
			Assert.All(samples, s => Assert.True(MathF.Abs(s.LateralAccel) <= staticLimit * 1.01f, $"{s.LateralAccel} at {s.Time}"));
			Assert.Contains(samples, s => s.Skidding);
			Assert.All(samples.Where(s => s.Skidding), s => Assert.Equal(slidingLimit, MathF.Abs(s.Report.TireLateralAccel), 3));
		}

		[Fact]
		public void SoftWheels_HoldAFullTurnAtSpeed_HardWheelsBreakLoose()
		{
			Assert.False(TurnSkids(78f));
			Assert.True(TurnSkids(101f));

			static bool TurnSkids(float wheel)
			{
				var motion = new SkateboardMotion();
				motion.SetRolling(15f, 0f);
				return Simulation.Run(motion, Simulation.Setup(wheel: wheel), Simulation.Frictionless(), 0f, 1.5f, _ => Simulation.Steer(1f))
					.Any(s => s.Skidding);
			}
		}

		[Theory]
		[InlineData(78f)]
		[InlineData(90f)]
		[InlineData(100f)]
		public void Bushings_SetTheTurnInAndReturnTimeConstants(float bushing)
		{
			SkateboardSetup setup = Simulation.Setup(bushing: bushing);
			var motion = new SkateboardMotion();
			motion.SetRolling(1f, 0f);

			// Hold full right until the deck settles, then release.
			List<Sample> samples = Simulation.Run(motion, setup, Simulation.Frictionless(), 0f, 4f, t => Simulation.Steer(t < 2f ? 1f : 0f));

			float turnIn = samples.First(s => s.DeckTilt >= (1f - MathF.Exp(-1f)) * setup.MaxDeckTilt).Time;
			float settled = samples.Last(s => s.Time <= 2f).DeckTilt;
			float returned = samples.First(s => s.Time > 2f && s.DeckTilt <= MathF.Exp(-1f) * settled).Time - 2f;
			Assert.Equal(1f / setup.BushingTurnInRate, turnIn, Simulation.Dt * 1.01f);
			Assert.Equal(1f / setup.BushingReturnRate, returned, Simulation.Dt * 1.01f);
		}

		[Theory]
		[InlineData(78f)]
		[InlineData(101f)]
		public void Powerslide_BrakesAtTheSlidingGrip(float wheel)
		{
			SkateboardSetup setup = Simulation.Setup(wheel: wheel);
			SkateboardTuning tuning = Simulation.Frictionless();
			tuning.SlideAngle = Simulation.Deg(90f);
			var motion = new SkateboardMotion();
			motion.SetRolling(15f, 0f);

			List<Sample> samples = Simulation.Run(motion, setup, tuning, 0f, 1.2f, _ => Simulation.Steer(1f, slide: true));

			// Once the board is across the direction of travel the wheels slide straight against it.
			Sample start = samples.First(s => s.Time >= 0.8f);
			Sample end = samples[^1];
			float deceleration = (start.Speed - end.Speed) / (end.Time - start.Time);
			Assert.True(end.Skidding);
			Assert.Equal(setup.SlidingGrip * tuning.Gravity, deceleration, 0);
			Assert.InRange(deceleration, 0.97f * setup.SlidingGrip * tuning.Gravity, 1.001f * setup.SlidingGrip * tuning.Gravity);
		}

		[Fact]
		public void ReleasedPowerslide_Regrips()
		{
			var motion = new SkateboardMotion();
			motion.SetRolling(12f, 0f);

			List<Sample> samples = Simulation.Run(motion, SkateboardSetup.Street, Simulation.Frictionless(), 0f, 3f, t => Simulation.Steer(t < 0.6f ? 1f : 0f, slide: t < 0.6f));

			Assert.Contains(samples, s => s.Skidding);
			Assert.False(samples[^1].Skidding);
			Assert.True(MathF.Abs(SkateboardMotion.WrapAngle(samples[^1].BoardYaw - samples[^1].TravelYaw)) < Simulation.Deg(1f));
			Assert.True(samples[^1].Speed > 0f);
		}

		[Fact]
		public void Wobble_StartsAtHigherSpeedOnStifferBoards()
		{
			SkateboardSetup loose = Simulation.Setup(tightness: 0f, bushing: 78f);
			SkateboardSetup tight = Simulation.Setup(tightness: 1f, bushing: 100f);
			SkateboardTuning tuning = SkateboardTuning.Default;

			float looseOnset = Onset(loose);
			float tightOnset = Onset(tight);
			Assert.Equal(0.7f * tuning.WobbleOnsetSpeed, looseOnset, 3);
			Assert.Equal(1.3f * tuning.WobbleOnsetSpeed, tightOnset, 3);

			// Between the two onsets only the loose board wobbles.
			float speed = 0.5f * (looseOnset + tightOnset) + 2f;
			Assert.True(PeakWobbleAccel(loose, speed) > 1f);
			Assert.Equal(0f, PeakWobbleAccel(tight, speed), 3);

			float Onset(SkateboardSetup setup)
			{
				var motion = new SkateboardMotion();
				motion.SetRolling(1f, 0f);
				return motion.StepGrounded(setup, tuning, Simulation.Steer(0f), GroundSample.Flat, Simulation.Dt).WobbleOnsetSpeed;
			}

			float PeakWobbleAccel(SkateboardSetup setup, float startSpeed)
			{
				SkateboardTuning noDrag = tuning;
				noDrag.DragPerMass = 0f;
				noDrag.RollingResistance = 0f;
				var motion = new SkateboardMotion();
				motion.SetRolling(startSpeed, 0f);
				return Simulation.Run(motion, setup, noDrag, 0f, 1f, _ => Simulation.Steer(0f)).Max(s => MathF.Abs(s.LateralAccel));
			}
		}

		[Fact]
		public void WobbleLateralAccel_IsTheWobblesPartOfTheSideAcceleration()
		{
			SkateboardTuning tuning = SkateboardTuning.Default;
			tuning.DragPerMass = 0f;
			tuning.RollingResistance = 0f;
			SkateboardSetup setup = Simulation.Setup(wheel: 80f);
			const float speed = 30f;

			// Straight on, and in a turn that the wheels hold, what remains is as steady as without a wobble.
			foreach (float steer in new[] { 0f, 0.4f })
			{
				List<Sample> samples = Settled(steer);
				Assert.DoesNotContain(samples, s => s.Skidding);
				Assert.True(Range(samples, s => s.Report.TireLateralAccel) > 1.5f * tuning.WobbleMaxLateralAccel);
				Assert.True(Range(samples, s => s.Report.TireLateralAccel - s.Report.WobbleLateralAccel) < 0.1f * tuning.WobbleMaxLateralAccel);
			}

			// In a skid the side acceleration is at its limit, with or without the wobble.
			List<Sample> skid = Settled(1f, slide: true);
			Assert.All(skid, s => Assert.True(s.Skidding));
			Assert.All(skid, s => Assert.Equal(0f, s.Report.WobbleLateralAccel));

			List<Sample> Settled(float steer, bool slide = false)
			{
				var motion = new SkateboardMotion();
				motion.SetRolling(speed, 0f);
				return Simulation.Run(motion, setup, tuning, 0f, 1f, _ => Simulation.Steer(steer, slide)).Skip(30).ToList();
			}

			static float Range(List<Sample> samples, Func<Sample, float> value)
			{
				return samples.Max(value) - samples.Min(value);
			}
		}

		[Fact]
		public void Results_DoNotDependOnTheStepRate()
		{
			(float Speed, float Yaw) Run(float dt)
			{
				var motion = new SkateboardMotion();
				motion.Reset(0f);
				Simulation.Run(motion, SkateboardSetup.Street, SkateboardTuning.Default, Hill, 12f, t => Simulation.Steer(t > 6f && t < 7f ? 0.6f : 0f), dt);
				return (motion.Speed, motion.TravelYaw);
			}

			(float speed60, float yaw60) = Run(1f / 60f);
			(float speed240, float yaw240) = Run(1f / 240f);
			Assert.InRange(speed240, speed60 * 0.99f, speed60 * 1.01f);
			Assert.InRange(yaw240 - yaw60, -Simulation.Deg(1f), Simulation.Deg(1f));
		}

		[Fact]
		public void CarvingScrubsSpeed()
		{
			SkateboardTuning tuning = SkateboardTuning.Default;
			tuning.WobbleMaxLateralAccel = 0f;
			SkateboardSetup setup = Simulation.Setup(wheel: 80f);

			var straight = new SkateboardMotion();
			straight.Reset(0f);
			float straightMean = Simulation.Run(straight, setup, tuning, Hill, 40f, _ => Simulation.Steer(0f)).Average(s => s.Speed);

			var carving = new SkateboardMotion();
			carving.Reset(0f);
			List<Sample> carve = Simulation.Run(carving, setup, tuning, Hill, 40f, t => Simulation.Steer(t % 2f < 1f ? 1f : -1f));

			Assert.True(carve.Max(s => s.Report.CorneringDrag) > 0.5f);
			Assert.True(carve.Average(s => s.Speed) < 0.85f * straightMean);
		}

		[Fact]
		public void RollingBackward_StillTurnsTowardTheInput()
		{
			// Released at rest facing straight uphill, the board rolls back down fakie.
			var motion = new SkateboardMotion();
			motion.Reset(MathF.PI);

			List<Sample> samples = Simulation.Run(motion, SkateboardSetup.Street, Simulation.Frictionless(), Hill, 4f, t => Simulation.Steer(t > 2f ? 0.5f : 0f));

			Sample beforeTurn = samples.Last(s => s.Time <= 2f);
			Assert.Equal(MathF.PI, MathF.Abs(SkateboardMotion.WrapAngle(beforeTurn.BoardYaw - beforeTurn.TravelYaw)), 3);
			Assert.True(SkateboardMotion.WrapAngle(samples[^1].TravelYaw - beforeTurn.TravelYaw) < -Simulation.Deg(5f), "right input turns right");
		}

		[Fact]
		public void Airborne_SpinTurnsOnlyTheBoard_SteerTurnsTravelAndBoard()
		{
			var motion = new SkateboardMotion();
			motion.SetRolling(10f, 0f);
			SkateboardTuning tuning = SkateboardTuning.Default;

			motion.StepAirborne(SkateboardSetup.Street, tuning, Simulation.Steer(1f, slide: true), 0.1f);
			Assert.Equal(0f, motion.TravelYaw, 6);
			Assert.Equal(-tuning.AirSpinRate * 0.1f, motion.BoardYaw, 5);

			motion.StepAirborne(SkateboardSetup.Street, tuning, Simulation.Steer(1f), 0.1f);
			Assert.Equal(-tuning.AirSteerRate * 0.1f, motion.TravelYaw, 5);
		}

		[Fact]
		public void LandingSideways_Skids()
		{
			SkateboardSetup setup = SkateboardSetup.Street;
			var motion = new SkateboardMotion();
			motion.SetRolling(10f, 0f);
			motion.BoardYaw = Simulation.Deg(90f);

			motion.StepGrounded(setup, Simulation.Frictionless(), Simulation.Steer(0f), GroundSample.Flat, Simulation.Dt);

			Assert.True(motion.Skidding);
			Assert.Equal(10f - (setup.SlidingGrip * 9.8f * Simulation.Dt), motion.Speed, 2);
		}

		[Theory]
		[InlineData(10f, -3f, 0f)]
		[InlineData(10f, -2f, 1.5f)]
		[InlineData(10f, -2f, -1.5f)]
		[InlineData(2f, -5f, 0.5f)] // thrown back
		[InlineData(0f, 1f, -1f)] // hit at rest
		public void Bump_AddsToTheVelocity_AndLeavesTheBoardHeading(float speed, float along, float left)
		{
			float yaw = Simulation.Deg(150f);
			var motion = new SkateboardMotion();
			motion.SetRolling(speed, yaw);

			motion.Bump(along, left);

			// Forward is (sin yaw, cos yaw) in (x, z) and left is (cos yaw, -sin yaw).
			float expectedX = ((speed + along) * MathF.Sin(yaw)) + (left * MathF.Cos(yaw));
			float expectedZ = ((speed + along) * MathF.Cos(yaw)) - (left * MathF.Sin(yaw));
			Assert.Equal(expectedX, motion.Speed * MathF.Sin(motion.TravelYaw), 4);
			Assert.Equal(expectedZ, motion.Speed * MathF.Cos(motion.TravelYaw), 4);
			Assert.Equal(yaw, motion.BoardYaw, 6);
		}

		[Fact]
		public void BumpToAStandstill_KeepsTheDirectionOfTravel()
		{
			var motion = new SkateboardMotion();
			motion.SetRolling(4f, 1f);

			motion.Bump(-4f, 0f);

			Assert.Equal(0f, motion.Speed);
			Assert.Equal(1f, motion.TravelYaw, 6);
		}

		[Fact]
		public void SidewaysBump_SkidsUntilTheWheelsRegrip()
		{
			var motion = new SkateboardMotion();
			motion.SetRolling(10f, 0f);
			motion.Bump(-1f, 3f);

			List<Sample> samples = Simulation.Run(motion, SkateboardSetup.Street, Simulation.Frictionless(), 0f, 2f, _ => Simulation.Steer(0f));

			Assert.True(samples[0].Skidding);
			Assert.False(samples[^1].Skidding);
			Assert.Equal(0f, SkateboardMotion.WrapAngle(motion.BoardYaw - motion.TravelYaw), 3);
			Assert.True(motion.Speed <= MathF.Sqrt(90f), "the skid gives no speed");
		}
	}
}

using System;
using Xunit;

namespace HillBomb3d.Board.Physics.Tests
{
	public class SkateboardSetupTests
	{
		[Fact]
		public void TruckTightness_SpansTheMaxDeckTiltRange()
		{
			Assert.Equal(Simulation.Deg(SkateboardSetup.LooseMaxDeckTiltDeg), Simulation.Setup(tightness: 0f).MaxDeckTilt, 5);
			Assert.Equal(Simulation.Deg(SkateboardSetup.TightMaxDeckTiltDeg), Simulation.Setup(tightness: 1f).MaxDeckTilt, 5);
		}

		[Fact]
		public void TighterTrucks_HaveSmallerMaxTurningAngle_AndWiderMinimumTurn()
		{
			SkateboardSetup previous = Simulation.Setup(tightness: 0f);
			for (float tightness = 0.1f; tightness <= 1.001f; tightness += 0.1f)
			{
				SkateboardSetup setup = Simulation.Setup(tightness: tightness);

				Assert.True(setup.MaxFrontSteerAngle < previous.MaxFrontSteerAngle);
				Assert.True(setup.MinTurnRadius > previous.MinTurnRadius);
				previous = setup;
			}
		}

		[Fact]
		public void HarderBushings_TurnInSlower_AndReturnFaster()
		{
			SkateboardSetup previous = Simulation.Setup(bushing: 78f);
			for (float durometer = 80f; durometer <= 100f; durometer += 2f)
			{
				SkateboardSetup setup = Simulation.Setup(bushing: durometer);

				Assert.True(setup.BushingTurnInRate < previous.BushingTurnInRate);
				Assert.True(setup.BushingReturnRate > previous.BushingReturnRate);
				previous = setup;
			}
		}

		[Fact]
		public void HarderWheels_GripLess_AndAlwaysSlideBelowTheirStaticGrip()
		{
			SkateboardSetup previous = Simulation.Setup(wheel: 78f);
			Assert.True(previous.SlidingGrip < previous.StaticGrip);
			for (float durometer = 80f; durometer <= 101f; durometer += 3f)
			{
				SkateboardSetup setup = Simulation.Setup(wheel: durometer);

				Assert.True(setup.StaticGrip < previous.StaticGrip);
				Assert.True(setup.SlidingGrip < previous.SlidingGrip);
				Assert.True(setup.SlidingGrip < setup.StaticGrip);
				previous = setup;
			}
		}

		[Fact]
		public void TighterTrucksAndHarderBushings_AreStiffer()
		{
			Assert.True(Simulation.Setup(tightness: 0.9f).Stiffness > Simulation.Setup(tightness: 0.1f).Stiffness);
			Assert.True(Simulation.Setup(bushing: 97f).Stiffness > Simulation.Setup(bushing: 81f).Stiffness);
		}

		[Fact]
		public void OutOfRangeValues_AreClamped()
		{
			var setup = new SkateboardSetup(2f, 40f, 140f, 120f, -5f, 0f);

			Assert.Equal(1f, setup.TruckTightness);
			Assert.Equal(SkateboardSetup.SoftDurometer, setup.BushingHardness);
			Assert.Equal(SkateboardSetup.HardWheelDurometer, setup.WheelHardness);
			Assert.Equal(85f, setup.FrontPivotAngleDeg);
			Assert.Equal(1f, setup.RearPivotAngleDeg);
			Assert.True(setup.Wheelbase > 0f);
		}

		[Fact]
		public void StreetSetup_HasDocumentedValues()
		{
			SkateboardSetup street = SkateboardSetup.Street;

			Assert.Equal(10f, street.MaxDeckTilt * 180f / MathF.PI, 3);
			Assert.Equal(11.7f, street.MaxFrontSteerAngle * 180f / MathF.PI, 1);
			Assert.Equal(0.97f, street.MinTurnRadius, 2);
			Assert.Equal(0.59f, street.StaticGrip, 2);
			Assert.Equal(0.48f, street.SlidingGrip, 2);
		}
	}
}

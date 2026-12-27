using System;
using System.Linq;
using System.Numerics;
using HillBomb3d.Pedestrians;
using Xunit;

namespace HillBomb3d.Pedestrians.Tests
{
	public class StrikeTests
	{
		private const float BodyMass = 7.0f;

		// A pedestrian of 70 kg, upright from the ground to 1.8 m, with the arms a little to the sides.
		private static readonly Vector3[] Positions = Enumerable.Range(0, 10)
			.Select(i => new Vector3(i % 2 == 0 ? 0.15f : -0.15f, 0.2f * i, 0.0f)).ToArray();

		private static readonly float[] Masses = Enumerable.Repeat(BodyMass, 10).ToArray();

		private static readonly Vector3 Middle = new(0.0f, 0.9f, 0.0f);

		private static Vector3[] Launch(Strike strike, Vector3 before, out Vector3 angular)
		{
			var velocities = new Vector3[Positions.Length];
			angular = strike.Launch(Positions, Masses, before, velocities);
			return velocities;
		}

		private static Vector3 Mean(Vector3[] velocities)
		{
			return velocities.Aggregate(Vector3.Add) / velocities.Length;
		}

		[Fact]
		public void HitInTheMiddleOfSomeoneOfEqualMassGivesHalfTheSpeed()
		{
			var strike = new Strike(Middle, Vector3.UnitZ, new Vector3(0.0f, 0.0f, 10.0f), 70.0f);

			Vector3[] velocities = Launch(strike, Vector3.Zero, out Vector3 angular);

			Assert.All(velocities, velocity => Assert.Equal((1.0f + Strike.Bounce) * 5.0f, velocity.Z, 3));
			Assert.Equal(0.0f, angular.Length(), 3);
		}

		[Fact]
		public void PedestrianLeavesACarFasterThanItDrives()
		{
			var strike = new Strike(Middle, Vector3.UnitX, new Vector3(12.0f, 0.0f, 0.0f), float.PositiveInfinity);

			Vector3[] velocities = Launch(strike, Vector3.Zero, out _);

			Assert.All(velocities, velocity => Assert.Equal((1.0f + Strike.Bounce) * 12.0f, velocity.X, 3));
		}

		[Theory]
		[InlineData(0.3f, 30.0f)]
		[InlineData(0.9f, 75.0f)]
		[InlineData(1.6f, 75.0f)]
		[InlineData(0.5f, float.PositiveInfinity)]
		public void PlaceThatIsHitLeavesTheStrikerAtTheBounce(float height, float mass)
		{
			var point = new Vector3(0.0f, height, 0.0f);
			var strike = new Strike(point, Vector3.UnitZ, new Vector3(0.0f, 0.0f, 8.0f), mass);
			var before = new Vector3(1.0f, 0.0f, 2.0f);

			Vector3[] velocities = Launch(strike, before, out Vector3 angular);

			float impulse = 70.0f * (Mean(velocities).Z - before.Z);
			float strikerAfter = 8.0f - (impulse / mass);
			float pointAfter = (Mean(velocities) + Vector3.Cross(angular, point - Middle)).Z;
			Assert.Equal(Strike.Bounce * (8.0f - before.Z), pointAfter - strikerAfter, 2);
			Assert.Equal(before.X, Mean(velocities).X, 3);
		}

		[Fact]
		public void HitAtTheLegsSweepsThemAway()
		{
			var strike = new Strike(new Vector3(0.0f, 0.3f, 0.0f), Vector3.UnitZ, new Vector3(0.0f, 0.0f, 8.0f), float.PositiveInfinity);

			Vector3[] velocities = Launch(strike, Vector3.Zero, out _);

			Assert.True(velocities[0].Z > 8.0f);
			Assert.True(velocities[^1].Z < 0.0f);
			Assert.True(Mean(velocities).Z > 0.0f);
		}

		[Fact]
		public void StrikerWhoMovesAwayChangesNothing()
		{
			var strike = new Strike(Middle, Vector3.UnitZ, new Vector3(0.0f, 0.0f, 1.0f), 75.0f);
			var before = new Vector3(0.0f, 0.0f, 2.0f);

			Vector3[] velocities = Launch(strike, before, out Vector3 angular);

			Assert.All(velocities, velocity => Assert.Equal(before, velocity));
			Assert.Equal(Vector3.Zero, angular);
		}

		[Fact]
		public void ShoveGrowsWithTheMassOfTheStriker()
		{
			var velocity = new Vector3(0.0f, 0.0f, 2.0f);

			Assert.Equal(0.6f, new Strike(Middle, Vector3.UnitZ, velocity, 30.0f).Shove(70.0f), 3);
			Assert.Equal(2.0f, new Strike(Middle, Vector3.UnitZ, velocity, float.PositiveInfinity).Shove(70.0f), 3);
		}

		[Fact]
		public void WalkingIntoSomethingIsNoShove()
		{
			Assert.Equal(0.0f, new Strike(Middle, Vector3.UnitZ, Vector3.Zero, float.PositiveInfinity).Shove(70.0f));
			Assert.Equal(0.0f, new Strike(Middle, Vector3.UnitZ, new Vector3(0.0f, 0.0f, -3.0f), 30.0f).Shove(70.0f));
		}
	}
}

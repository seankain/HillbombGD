using System;
using Xunit;

namespace HillBomb3d.Board.Physics.Tests
{
	public class JumpArcTests
	{
		private const float RiseGravity = 9.8f;
		private const float FallGravity = 24.5f;
		private const float JumpSpeed = 5f;
		private const float PullRate = 2.5f; // 1/s, as in BoardController

		[Theory]
		[InlineData(5f, 0.3f)]
		[InlineData(5f, 0.9f)]
		[InlineData(5f, 1.5f)]
		[InlineData(0f, 0.6f)]
		[InlineData(-6f, 0.6f)]
		public void Rise_IsTheHeightAFlightInSmallStepsReaches(float verticalSpeed, float time)
		{
			const int steps = 100000;
			double dt = (double)time / steps;
			double speed = verticalSpeed;
			double height = 0.0;
			for (int i = 0; i < steps; i++)
			{
				double before = speed;
				speed -= (speed > 0.0 ? RiseGravity : FallGravity) * dt;
				height += 0.5 * (before + speed) * dt;
			}

			Assert.Equal(height, JumpArc.Rise(verticalSpeed, RiseGravity, FallGravity, time), 0.001);
		}

		[Fact]
		public void Rise_IsHighestWhenTheSpeedIsGone()
		{
			const float speed = 5f;
			float apexTime = speed / RiseGravity;

			float apex = JumpArc.Rise(speed, RiseGravity, FallGravity, apexTime);

			Assert.Equal(speed * speed / (2f * RiseGravity), apex, 4);
			Assert.True(JumpArc.Rise(speed, RiseGravity, FallGravity, apexTime - 0.05f) < apex);
			Assert.True(JumpArc.Rise(speed, RiseGravity, FallGravity, apexTime + 0.05f) < apex);
		}

		[Theory]
		[InlineData(0f, 0f)] // level ground
		[InlineData(-4f, 0f)] // rising ground
		[InlineData(6f, 6f)] // off a rail that descends like the street
		[InlineData(6f, 9f)] // off a steeper one
		public void DownhillPull_IsNoneWhereTheGroundDoesNotFallAwayFromTheBoard(float groundFall, float takeoffSink)
		{
			Assert.Equal(0f, JumpArc.DownhillPull(PullRate, groundFall, takeoffSink));
		}

		[Theory]
		[InlineData(6f, 0f, 15f)]
		[InlineData(12f, 0f, 30f)]
		[InlineData(12f, 4f, 20f)]
		[InlineData(12f, -4f, 30f)] // a takeoff upward does not make it stronger
		public void DownhillPull_GrowsWithTheSpeedAtWhichTheGroundFallsAway(float groundFall, float takeoffSink, float pull)
		{
			Assert.Equal(pull, JumpArc.DownhillPull(PullRate, groundFall, takeoffSink), 4);
		}

		[Theory]
		[InlineData(3f)]
		[InlineData(11f)]
		[InlineData(100f)]
		public void DownhillPull_EndsARollOffWithinTheSameTimeAtAnySpeed(float groundFall)
		{
			float flight = FlightTime(0f, groundFall, PullRate);

			Assert.InRange(flight, 0f, 2f / PullRate);
			Assert.True(flight < FlightTime(0f, groundFall, 0f));
		}

		[Theory]
		[InlineData(3f)]
		[InlineData(11f)]
		[InlineData(100f)]
		public void DownhillPull_KeepsAnOllieDownTheStreetAsShortAsOnTheFlat(float groundFall)
		{
			float onTheFlat = FlightTime(JumpSpeed, 0f, PullRate);

			Assert.True(FlightTime(JumpSpeed, groundFall, PullRate) < onTheFlat);
			Assert.True(FlightTime(JumpSpeed, groundFall, 0f) > onTheFlat);
		}

		/// <summary>Time until a flight meets ground that falls away at a steady speed, seconds.</summary>
		private static float FlightTime(float verticalSpeed, float groundFall, float pullRate)
		{
			const float step = 0.001f;
			float pull = JumpArc.DownhillPull(pullRate, groundFall, 0f);
			float time = step;
			while (JumpArc.Rise(verticalSpeed, RiseGravity + pull, FallGravity + pull, time) + (groundFall * time) > 0f)
			{
				time += step;
			}

			return time;
		}
	}
}

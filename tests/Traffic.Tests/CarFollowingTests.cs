using System;
using Xunit;

namespace HillBomb3d.Traffic.Tests
{
	public class CarFollowingTests
	{
		private const float Step = 1.0f / 60.0f;
		private const float Length = 7.6f;

		private readonly CarFollowing _following = new();

		[Fact]
		public void ReachesTheCruiseSpeed_OnAFreeRoad()
		{
			float speed = 0.0f;
			for (int i = 0; i < 30 * 60; i++)
			{
				speed += _following.Accelerate(speed, 12.0f) * Step;
				Assert.InRange(speed, 0.0f, 12.0f);
			}

			Assert.InRange(speed, 11.9f, 12.0f);
		}

		[Theory]
		[InlineData(8.0f)]
		[InlineData(11.0f)]
		[InlineData(15.0f)]
		public void KeepsTheHeadway_BehindASlowerCar(float cruiseSpeed)
		{
			const float SpeedAhead = 7.0f;
			float speed = cruiseSpeed;
			float gap = 80.0f;
			float smallest = gap;
			for (int i = 0; i < 120 * 60; i++)
			{
				speed = MathF.Max(speed + (_following.Accelerate(speed, cruiseSpeed, gap, SpeedAhead) * Step), 0.0f);
				gap += (SpeedAhead - speed) * Step;
				smallest = MathF.Min(smallest, gap);
			}

			float wanted = _following.StandingGap + (SpeedAhead * _following.Headway);
			Assert.InRange(speed, SpeedAhead - 0.05f, SpeedAhead + 0.05f);
			Assert.True(smallest >= wanted - 0.1f, $"gap {smallest} m, wanted {wanted} m");
		}

		[Theory]
		[InlineData(8.0f)]
		[InlineData(15.0f)]
		public void StopsAGapBeforeAStandingCar(float cruiseSpeed)
		{
			float speed = cruiseSpeed;
			float gap = 60.0f;
			float hardest = 0.0f;
			for (int i = 0; i < 60 * 60; i++)
			{
				float acceleration = _following.Accelerate(speed, cruiseSpeed, gap, 0.0f);
				hardest = MathF.Max(hardest, -acceleration);
				speed = MathF.Max(speed + (acceleration * Step), 0.0f);
				gap -= speed * Step;
			}

			Assert.InRange(speed, 0.0f, 0.05f);
			Assert.InRange(gap, _following.StandingGap - 0.5f, _following.StandingGap + 0.5f);
			Assert.InRange(hardest, 0.0f, 5.0f);
		}

		[Fact]
		public void CarsThatLeaveAQueue_SpreadOut()
		{
			float[] speeds = new float[5];
			float[] positions = new float[5];
			for (int i = 0; i < positions.Length; i++)
			{
				positions[i] = -i * (Length + _following.StandingGap);
			}

			for (int step = 0; step < 40 * 60; step++)
			{
				for (int i = 0; i < positions.Length; i++)
				{
					float gap = i == 0 ? float.PositiveInfinity : positions[i - 1] - positions[i] - Length;
					float speedAhead = i == 0 ? 0.0f : speeds[i - 1];
					speeds[i] = MathF.Max(speeds[i] + (_following.Accelerate(speeds[i], 12.0f, gap, speedAhead) * Step), 0.0f);
					Assert.True(gap >= _following.StandingGap - 0.5f, $"car {i}: gap {gap} m after {step * Step} s");
				}

				for (int i = 0; i < positions.Length; i++)
				{
					positions[i] += speeds[i] * Step;
				}
			}

			for (int i = 1; i < positions.Length; i++)
			{
				float gap = positions[i - 1] - positions[i] - Length;
				Assert.True(gap / speeds[i] >= _following.Headway, $"car {i}: {gap / speeds[i]} s behind the one ahead");
			}
		}

		[Theory]
		[InlineData(0.0f)]
		[InlineData(-2.0f)]
		public void BrakesAsHardAsPossible_WithoutAGap(float gap)
		{
			Assert.Equal(-_following.HardestBraking, _following.Accelerate(5.0f, 10.0f, gap, 20.0f));
		}

		[Fact]
		public void StopsForALight_OnlyWithEnoughRoom()
		{
			// 12² / (2 · 4) = 18 m.
			_following.StopLineBraking = 4.0f;

			Assert.True(_following.CanStopWithin(12.0f, 18.5f));
			Assert.False(_following.CanStopWithin(12.0f, 17.5f));
			Assert.True(_following.CanStopWithin(0.0f, 0.0f));
		}

		[Theory]
		[InlineData(1.0f)]
		[InlineData(1.5f)]
		[InlineData(4.0f)]
		public void ACarThatCanStopForALight_StopsAtTheLine(float room)
		{
			for (float speed = 0.1f; speed <= 15.0f; speed += 0.1f)
			{
				float current = speed;
				float distance = room * speed * speed / (2.0f * _following.StopLineBraking);
				for (int i = 0; i < 60 * 60; i++)
				{
					current = MathF.Max(current + (_following.AccelerateToStop(current, 15.0f, distance) * Step), 0.0f);
					distance -= current * Step;
				}

				Assert.True(distance > 0.0f, $"from {speed} m/s the car stopped {-distance} m behind the line");
				Assert.True(distance < 0.5f, $"from {speed} m/s the car stopped {distance} m before the line");
			}
		}
	}
}

using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;

namespace HillBomb3d.Traffic.Tests
{
	public class DriverTests
	{
		private const float Step = 1.0f / 60.0f;
		private const float Wheelbase = 4.35f;
		private const int Drivers = 200;

		[Fact]
		public void DriftsWithinTheLimit_WithBothAxles()
		{
			float widest = 0.0f;
			foreach (Driver driver in CreateDrivers(10.0f))
			{
				for (int i = 0; i < 60 * 60; i++)
				{
					driver.Drive(10.0f * Step);
					float rear = driver.Offset - (MathF.Sin(driver.Yaw) * Wheelbase);
					Assert.InRange(driver.Offset, -Driver.MaxDrift, Driver.MaxDrift);
					Assert.InRange(rear, -Driver.MaxDrift - 0.001f, Driver.MaxDrift + 0.001f);
					widest = MathF.Max(widest, MathF.Abs(driver.Offset));
				}
			}

			Assert.True(widest > 0.95f * Driver.MaxDrift, $"at most {widest} m");
		}

		[Fact]
		public void DriftsLess_WhereTheLaneIsNarrow()
		{
			foreach (Driver driver in CreateDrivers(10.0f))
			{
				driver.Drive(100.0f);
				driver.DriftLimit = 0.4f;
				for (int i = 0; i < 60 * 60; i++)
				{
					driver.Drive(10.0f * Step);
					Assert.InRange(driver.Offset, -0.4f, 0.4f);
				}
			}
		}

		[Fact]
		public void PointsWhereItDrifts()
		{
			float sameWay = 0.0f;
			float otherWay = 0.0f;
			foreach (Driver driver in CreateDrivers(10.0f))
			{
				for (int i = 0; i < 60 * 60; i++)
				{
					float before = driver.Offset;
					driver.Drive(10.0f * Step);
					float product = (driver.Offset - before) * driver.Yaw;
					sameWay += MathF.Max(product, 0.0f);
					otherWay += MathF.Max(-product, 0.0f);
				}
			}

			Assert.True(sameWay > 20.0f * otherWay, $"same way {sameWay}, other way {otherWay}");
		}

		[Theory]
		[InlineData(8.0f)]
		[InlineData(15.0f)]
		public void SwervesNoHarderThanACarCan(float speed)
		{
			float hardest = 0.0f;
			foreach (Driver driver in CreateDrivers(speed))
			{
				float last = driver.Offset;
				float lastSpeed = 0.0f;
				for (int i = 0; i < 60 * 60; i++)
				{
					driver.Drive(speed * Step);
					float sideways = (driver.Offset - last) / Step;
					hardest = MathF.Max(hardest, MathF.Abs(sideways - lastSpeed) / Step);
					last = driver.Offset;
					lastSpeed = sideways;
				}
			}

			Assert.InRange(hardest, 1.0f, 3.0f);
		}

		[Fact]
		public void StandingCar_DoesNotMoveSideways()
		{
			Driver driver = new(1, 10.0f, Wheelbase);
			driver.Drive(25.0f);
			float offset = driver.Offset;
			float yaw = driver.Yaw;

			for (int i = 0; i < 20 * 60; i++)
			{
				driver.Wait(Step);
			}

			Assert.Equal(offset, driver.Offset);
			Assert.Equal(yaw, driver.Yaw);
		}

		[Fact]
		public void ChangesTheSpeed_WithinTheLimit()
		{
			foreach (Driver driver in CreateDrivers(10.0f))
			{
				var speeds = new List<float>();
				for (int i = 0; i < 60 * 60; i++)
				{
					driver.Wait(Step);
					speeds.Add(driver.CruiseSpeed);
				}

				float limit = 10.0f * Driver.MaxSpeedChange;
				Assert.InRange(speeds.Min(), 10.0f - limit, 10.0f);
				Assert.InRange(speeds.Max(), 10.0f, 10.0f + limit);
				Assert.True(speeds.Max() - speeds.Min() > 0.5f * limit, $"{speeds.Min()} to {speeds.Max()} m/s");
			}
		}

		[Fact]
		public void CarsKeepTheirDistance_WithRestlessDrivers()
		{
			const float Length = 7.6f;
			var following = new CarFollowing();
			Driver[] drivers = CreateDrivers(12.0f).Take(8).ToArray();
			float[] speeds = drivers.Select(driver => driver.CruiseSpeed).ToArray();
			float[] positions = drivers.Select((_, i) => -i * 35.0f).ToArray();
			for (int step = 0; step < 300 * 60; step++)
			{
				for (int i = 0; i < drivers.Length; i++)
				{
					drivers[i].Wait(Step);
					float gap = i == 0 ? float.PositiveInfinity : positions[i - 1] - positions[i] - Length;
					float speedAhead = i == 0 ? 0.0f : speeds[i - 1];
					speeds[i] = MathF.Max(speeds[i] + (following.Accelerate(speeds[i], drivers[i].CruiseSpeed, gap, speedAhead) * Step), 0.0f);
					Assert.True(gap / speeds[i] > 1.5f, $"car {i}: {gap} m at {speeds[i]} m/s after {step * Step} s");
				}

				for (int i = 0; i < drivers.Length; i++)
				{
					positions[i] += speeds[i] * Step;
				}
			}
		}

		[Fact]
		public void SameSeed_DrivesTheSameWay()
		{
			Driver first = new(7, 10.0f, Wheelbase);
			Driver second = new(7, 10.0f, Wheelbase);
			Driver other = new(8, 10.0f, Wheelbase);
			for (int i = 0; i < 100; i++)
			{
				foreach (Driver driver in new[] { first, second, other })
				{
					driver.Drive(1.0f);
					driver.Wait(0.1f);
				}

				Assert.Equal(first.Offset, second.Offset);
				Assert.Equal(first.CruiseSpeed, second.CruiseSpeed);
			}

			Assert.NotEqual(first.Offset, other.Offset);
		}

		private static IEnumerable<Driver> CreateDrivers(float speed)
		{
			return Enumerable.Range(0, Drivers).Select(seed => new Driver(seed, speed, Wheelbase));
		}
	}
}

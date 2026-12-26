using Xunit;

namespace HillBomb3d.Pedestrians.Tests
{
	public class CrossingPaceTests
	{
		private const float Street = 14.7f;
		private const float Fastest = 4.5f;

		[Theory]
		[InlineData(0.0f)]
		[InlineData(1.0f)]
		[InlineData(5.0f)]
		public void Waits_WhenTheRedPhaseIsTooShort(float redTimeLeft)
		{
			Assert.False(CrossingPace.CanStart(Street, redTimeLeft));
		}

		[Fact]
		public void Starts_AtTheBeginningOfTheRedPhase()
		{
			Assert.True(CrossingPace.CanStart(Street, 12.0f));
		}

		[Theory]
		[InlineData(1.0f)]
		[InlineData(2.0f)]
		[InlineData(2.5f)]
		public void WhoeverStarts_ReachesTheFarKerbBeforeTheReserve(float ownPace)
		{
			const float Step = 1.0f / 60.0f;
			for (float red = 0.0f; red <= 12.0f; red += 0.1f)
			{
				if (!CrossingPace.CanStart(Street, red))
				{
					continue;
				}

				float distance = Street;
				float left = red;
				while (distance > 0.0f)
				{
					float pace = CrossingPace.Choose(distance, left, ownPace, Fastest);
					Assert.InRange(pace, ownPace, System.MathF.Max(ownPace, CrossingPace.BriskWalk) + 0.01f);
					distance -= pace * Step;
					left -= Step;
				}

				Assert.True(left >= CrossingPace.Reserve - 0.05f, $"started {red} s before green, arrived {left} s before it");
			}
		}

		[Fact]
		public void KeepsTheOwnPace_WhenThereIsTime()
		{
			Assert.Equal(1.5f, CrossingPace.Choose(5.0f, 12.0f, 1.5f, Fastest));
		}

		[Theory]
		[InlineData(0.0f)]
		[InlineData(0.9f)]
		[InlineData(1.5f)]
		public void Runs_WhenCaughtOnTheStreet(float redTimeLeft)
		{
			Assert.Equal(Fastest, CrossingPace.Choose(8.0f, redTimeLeft, 1.5f, Fastest));
		}
	}
}

using Xunit;

namespace HillBomb3d.Replay.Tests
{
	public class RestDetectorTests
	{
		private const double Step = 1.0 / 60.0;

		[Fact]
		public void ReportsRest_AfterThePartsStayStillLongEnough()
		{
			var detector = new RestDetector { MinSeconds = 0.5, StillSeconds = 0.5, MaxSeconds = 10.0 };

			int steps = StepsUntilRest(detector, 0.1f, 0.2f, allAsleep: false);

			Assert.InRange(steps * Step, 0.5 - Step, 0.5 + Step);
			Assert.False(detector.TimedOut);
		}

		[Fact]
		public void Motion_StartsTheStillTimeOver()
		{
			var detector = new RestDetector { MinSeconds = 0.0, StillSeconds = 0.5, MaxSeconds = 10.0 };

			for (int i = 0; i < 20; i++)
			{
				Assert.False(detector.Update(0.1f, 0.1f, false, Step));
			}

			Assert.False(detector.Update(2.0f, 0.1f, false, Step));
			Assert.False(detector.Update(0.1f, 5.0f, false, Step));

			int steps = StepsUntilRest(detector, 0.1f, 0.1f, allAsleep: false);
			Assert.InRange(steps * Step, 0.5 - Step, 0.5 + Step);
		}

		[Fact]
		public void Sleep_CountsAsRestOnceTheMinimumTimeHasPassed()
		{
			var detector = new RestDetector { MinSeconds = 1.0, StillSeconds = 5.0, MaxSeconds = 10.0 };

			int steps = StepsUntilRest(detector, 9f, 9f, allAsleep: true);

			Assert.InRange(steps * Step, 1.0 - Step, 1.0 + Step);
			Assert.False(detector.TimedOut);
		}

		[Fact]
		public void ReportsRest_AtTheMaximumTimeWhileStillMoving()
		{
			var detector = new RestDetector { MinSeconds = 1.0, StillSeconds = 0.5, MaxSeconds = 3.0 };

			int steps = StepsUntilRest(detector, 4f, 4f, allAsleep: false);

			Assert.InRange(steps * Step, 3.0 - Step, 3.0 + Step);
			Assert.True(detector.AtRest);
			Assert.True(detector.TimedOut);
		}

		[Fact]
		public void Reset_ForgetsAnEarlierRest()
		{
			var detector = new RestDetector { MinSeconds = 0.0, StillSeconds = 0.1, MaxSeconds = 1.0 };
			StepsUntilRest(detector, 0f, 0f, allAsleep: false);

			detector.Reset();

			Assert.False(detector.AtRest);
			Assert.Equal(0.0, detector.Elapsed);
			Assert.False(detector.Update(1f, 1f, false, Step));
		}

		private static int StepsUntilRest(RestDetector detector, float linear, float angular, bool allAsleep)
		{
			for (int step = 1; step < 100000; step++)
			{
				if (detector.Update(linear, angular, allAsleep, Step))
				{
					return step;
				}
			}

			return -1;
		}
	}
}

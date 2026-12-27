using System.Numerics;
using HillBomb3d.Traffic;
using Xunit;

namespace HillBomb3d.Traffic.Tests
{
	public class SpawnClearanceTests
	{
		private const float MinDistance = 40.0f;
		private const float MinTime = 2.5f;

		private static bool IsClear(float ahead, float carSpeed, float playerSpeed)
		{
			// The player is "ahead" metres down the street from the place; both speeds count down the street.
			return SpawnClearance.IsClear(
				new Vector3(0.0f, 0.0f, ahead), new Vector3(0.0f, 0.0f, carSpeed), new Vector3(0.0f, 0.0f, playerSpeed), MinDistance, MinTime);
		}

		[Theory]
		[InlineData(0.0f)]
		[InlineData(3.0f)]
		[InlineData(39.0f)]
		[InlineData(-39.0f)]
		public void NoCarAppearsNextToThePlayer(float ahead)
		{
			Assert.False(IsClear(ahead, 10.0f, 0.0f));
			Assert.False(IsClear(ahead, 0.0f, 0.0f));
			Assert.False(IsClear(ahead, 10.0f, 20.0f));
		}

		[Fact]
		public void CarMayAppearBehindAPlayerWhoHasLeft()
		{
			Assert.True(IsClear(41.0f, 15.0f, 20.0f));
			Assert.True(IsClear(41.0f, 15.0f, 0.0f));
		}

		[Theory]
		[InlineData(-86.0f, false)]
		[InlineData(-89.0f, true)]
		public void OncomingCarLeavesTimeToReact(float ahead, bool expected)
		{
			// The gap closes at 35 m/s: 87.5 m in 2.5 s.
			Assert.Equal(expected, IsClear(ahead, -15.0f, 20.0f));
		}

		[Fact]
		public void CrossTrafficGoesOnWhileThePlayerIsAtTheJunction()
		{
			Assert.True(SpawnClearance.IsClear(
				new Vector3(-50.0f, 0.0f, 0.0f), new Vector3(-15.0f, 0.0f, 0.0f), Vector3.Zero, MinDistance, MinTime));
		}

		[Fact]
		public void DistanceOfZeroIsNotClear()
		{
			Assert.False(SpawnClearance.IsClear(Vector3.Zero, Vector3.UnitZ, Vector3.Zero, MinDistance, MinTime));
		}
	}
}

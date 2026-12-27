using System.Linq;
using HillBomb3d.Buildings.Generation;
using Xunit;

namespace HillBomb3d.Obstacles.Tests
{
	public class ObstacleAllocationTests
	{
		private const int Draws = 4000;

		private static double[,] Everywhere(int kinds, int points)
		{
			var weights = new double[kinds, points];
			for (int kind = 0; kind < kinds; kind++)
			{
				for (int point = 0; point < points; point++)
				{
					weights[kind, point] = 1.0;
				}
			}

			return weights;
		}

		private static int[] Allocate(int[] counts, double[,] weights, uint seed)
		{
			var random = new HouseRandom(seed);
			return ObstacleAllocation.Allocate(counts, weights, ref random);
		}

		[Fact]
		public void EachKindGetsItsNumber()
		{
			for (uint seed = 0; seed < 200; seed++)
			{
				int[] kindAt = Allocate([3, 0, 5], Everywhere(3, 10), seed);

				Assert.Equal(3, kindAt.Count(kind => kind == 0));
				Assert.Equal(0, kindAt.Count(kind => kind == 1));
				Assert.Equal(5, kindAt.Count(kind => kind == 2));
				Assert.Equal(2, kindAt.Count(kind => kind == ObstacleAllocation.Empty));
			}
		}

		[Fact]
		public void KindNeverStandsWhereItsWeightIsZero()
		{
			double[,] weights = { { 1.0, 0.0, 1.0, 0.0 }, { 0.0, 1.0, 1.0, 0.0 } };
			for (uint seed = 0; seed < 200; seed++)
			{
				int[] kindAt = Allocate([4, 4], weights, seed);

				Assert.Equal(0, kindAt[0]);
				Assert.Equal(1, kindAt[1]);
				Assert.NotEqual(ObstacleAllocation.Empty, kindAt[2]);
				Assert.Equal(ObstacleAllocation.Empty, kindAt[3]);
			}
		}

		[Fact]
		public void KindsShareThePointsEvenlyWhenTheseDoNotSuffice()
		{
			for (uint seed = 0; seed < 200; seed++)
			{
				int[] kindAt = Allocate([9, 9, 1], Everywhere(3, 7), seed);

				Assert.Equal(3, kindAt.Count(kind => kind == 0));
				Assert.Equal(3, kindAt.Count(kind => kind == 1));
				Assert.Equal(1, kindAt.Count(kind => kind == 2));
			}
		}

		[Fact]
		public void PointWithThreeTimesTheWeightIsTakenThreeTimesAsOften()
		{
			double[,] weights = { { 3.0, 1.0, 0.0 } };
			int atFirst = Enumerable.Range(0, Draws).Count(seed => Allocate([1], weights, (uint)seed)[0] == 0);

			Assert.InRange((double)atFirst / Draws, 0.72, 0.78);
		}

		[Fact]
		public void SameSeedGivesTheSameObstacles()
		{
			double[,] weights = Everywhere(2, 10);

			Assert.Equal(Allocate([3, 4], weights, 5), Allocate([3, 4], weights, 5));
			Assert.True(Enumerable.Range(0, 50).Select(seed => string.Join(",", Allocate([3, 4], weights, (uint)seed))).Distinct().Count() > 45);
		}

		[Fact]
		public void NothingToPlaceLeavesAllPointsEmpty()
		{
			Assert.All(Allocate([], new double[0, 4], 1), kind => Assert.Equal(ObstacleAllocation.Empty, kind));
			Assert.Empty(Allocate([2], new double[1, 0], 1));
		}
	}
}

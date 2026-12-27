using System;
using System.Collections.Generic;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Obstacles
{
	/// <summary>Shares the spawn points of a chunk between the kinds of obstacles. Engine-free.</summary>
	public static class ObstacleAllocation
	{
		/// <summary>Marks a spawn point that stays empty.</summary>
		public const int Empty = -1;

		/// <summary>
		/// Draws a kind of obstacle for each spawn point. The kinds take turns and put one obstacle each
		/// on a free point, until each has reached its number or no point is left for it, so none takes
		/// all points before the others get one.
		/// </summary>
		/// <param name="counts">Number of obstacles of each kind.</param>
		/// <param name="weights">
		/// Prevalence of each kind (first index) at each point (second index): a point with twice the
		/// weight is taken twice as often. A kind never stands where its weight is 0.
		/// </param>
		/// <returns>The kind at each point, or <see cref="Empty"/>.</returns>
		public static int[] Allocate(ReadOnlySpan<int> counts, double[,] weights, ref HouseRandom random)
		{
			if (weights.GetLength(0) != counts.Length)
			{
				throw new ArgumentException("Each kind needs a row of weights.", nameof(weights));
			}

			var kindAt = new int[weights.GetLength(1)];
			Array.Fill(kindAt, Empty);
			int[] left = counts.ToArray();
			var points = new List<int>(kindAt.Length);
			var pointWeights = new List<double>(kindAt.Length);
			bool placed = true;
			while (placed)
			{
				placed = false;
				for (int kind = 0; kind < left.Length; kind++)
				{
					if (left[kind] <= 0)
					{
						continue;
					}

					points.Clear();
					pointWeights.Clear();
					for (int point = 0; point < kindAt.Length; point++)
					{
						if (kindAt[point] == Empty && weights[kind, point] > 0.0)
						{
							points.Add(point);
							pointWeights.Add(weights[kind, point]);
						}
					}

					if (points.Count == 0)
					{
						left[kind] = 0;
						continue;
					}

					kindAt[points[random.WeightedIndex(pointWeights.ToArray())]] = kind;
					left[kind]--;
					placed = true;
				}
			}

			return kindAt;
		}
	}
}

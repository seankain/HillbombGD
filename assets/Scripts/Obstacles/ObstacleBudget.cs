using Godot;

namespace HillBomb3d.Obstacles
{
	/// <summary>
	/// How many obstacles of one scene a <see cref="HillChunk"/> gets, and where they mostly stand.
	/// See docs/obstacles.md.
	/// </summary>
	[GlobalClass]
	public partial class ObstacleBudget : Resource
	{
		/// <summary>The obstacle; it has to be one of <see cref="ObstaclePool.ObstacleScenes"/>.</summary>
		[Export] public PackedScene Scene;

		/// <summary>Least number in a chunk, as far as its spawn points allow.</summary>
		[Export(PropertyHint.Range, "0,20,1,or_greater")] public int MinPerChunk = 1;

		/// <summary>Largest number in a chunk. Each number from the least to the largest is equally likely.</summary>
		[Export(PropertyHint.Range, "0,20,1,or_greater")] public int MaxPerChunk = 3;

		// A spawn point at a location with twice the weight is taken twice as often; 0 keeps the
		// obstacle away from there.
		[ExportGroup("Location Weights")]
		[Export(PropertyHint.Range, "0,10,0.1,or_greater")] public float RoadEdgeWeight = 1f;
		[Export(PropertyHint.Range, "0,10,0.1,or_greater")] public float SidewalkWeight = 1f;
		[Export(PropertyHint.Range, "0,10,0.1,or_greater")] public float KerbWeight = 1f;
		[Export(PropertyHint.Range, "0,10,0.1,or_greater")] public float CornerWeight = 1f;

		/// <summary>Prevalence of the obstacle at the spawn points of <paramref name="location"/>.</summary>
		public float WeightAt(ObstacleLocation location)
		{
			return location switch
			{
				ObstacleLocation.RoadEdge => RoadEdgeWeight,
				ObstacleLocation.Sidewalk => SidewalkWeight,
				ObstacleLocation.Kerb => KerbWeight,
				ObstacleLocation.Corner => CornerWeight,
				_ => 0f,
			};
		}
	}
}

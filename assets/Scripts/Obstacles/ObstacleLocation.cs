namespace HillBomb3d.Obstacles
{
	/// <summary>Part of the street where an <see cref="ObstacleSpawnPoint"/> lies. See docs/obstacles.md.</summary>
	public enum ObstacleLocation
	{
		/// <summary>On the road, beside the kerb.</summary>
		RoadEdge,

		/// <summary>On the sidewalk.</summary>
		Sidewalk,

		/// <summary>On the kerb, between two driveways.</summary>
		Kerb,

		/// <summary>On the kerb, just before the intersection.</summary>
		Corner,
	}
}

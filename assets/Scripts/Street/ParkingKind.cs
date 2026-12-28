namespace HillBomb3d.Street
{
	/// <summary>How cars are parked along one side of the street.</summary>
	public enum ParkingKind
	{
		None,

		/// <summary>One behind the other along the kerb.</summary>
		Parallel,

		/// <summary>Side by side, at a right angle to the kerb.</summary>
		Perpendicular,
	}
}

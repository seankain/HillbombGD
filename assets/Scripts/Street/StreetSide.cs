namespace HillBomb3d.Street
{
	/// <summary>Side of the street, named after the lane that runs along it.</summary>
	public enum StreetSide
	{
		/// <summary>The left as the player sees it, going down the hill: +X in the chunk.</summary>
		Oncoming,

		/// <summary>The right as the player sees it, going down the hill: -X in the chunk.</summary>
		Outgoing,
	}
}

using Godot;

namespace HillBomb3d.Street
{
	/// <summary>
	/// How cars are parked along the street of a chunk. Each placement of the chunk draws one of the
	/// patterns of its <see cref="StreetLayout"/>. See docs/street-layout.md.
	/// </summary>
	[GlobalClass]
	public partial class StreetPattern : Resource
	{
		/// <summary>A pattern with twice the weight is drawn twice as often; 0 turns it off.</summary>
		[Export(PropertyHint.Range, "0,10,0.1,or_greater")] public float Weight = 1f;

		/// <summary>The left side as the player sees it, going down the hill.</summary>
		[ExportGroup("Oncoming Side", "Oncoming")]
		[Export] public ParkingKind OncomingKind = ParkingKind.None;

		/// <summary>Cars are parked from here on, measured down the street from the top of the chunk.</summary>
		[Export(PropertyHint.Range, "0,100,0.5,suffix:m")] public float OncomingFrom = 0f;

		/// <summary>Cars are parked up to here, measured down the street from the top of the chunk.</summary>
		[Export(PropertyHint.Range, "0,100,0.5,suffix:m")] public float OncomingTo = 100f;

		/// <summary>The right side as the player sees it, going down the hill.</summary>
		[ExportGroup("Outgoing Side", "Outgoing")]
		[Export] public ParkingKind OutgoingKind = ParkingKind.None;

		/// <summary>Cars are parked from here on, measured down the street from the top of the chunk.</summary>
		[Export(PropertyHint.Range, "0,100,0.5,suffix:m")] public float OutgoingFrom = 0f;

		/// <summary>Cars are parked up to here, measured down the street from the top of the chunk.</summary>
		[Export(PropertyHint.Range, "0,100,0.5,suffix:m")] public float OutgoingTo = 100f;

		/// <summary>The pattern as the planner reads it.</summary>
		public PatternSpec ToPatternSpec() => new(
			new RowSpec(OncomingKind, OncomingFrom, OncomingTo),
			new RowSpec(OutgoingKind, OutgoingFrom, OutgoingTo));
	}
}

using System.Collections.Generic;

namespace HillBomb3d.Street
{
	/// <summary>A stretch of the kerb where cars can be parked, between two driveways. Engine-free.</summary>
	/// <param name="Side">Side of the street.</param>
	/// <param name="From">Upper end, m down the street.</param>
	/// <param name="To">Lower end, m down the street.</param>
	public readonly record struct BaySpec(StreetSide Side, float From, float To);

	/// <summary>A stretch of the kerb where a grindable can stand, between two driveways. Engine-free.</summary>
	/// <param name="Side">Side of the street.</param>
	/// <param name="From">Upper end, m down the street.</param>
	/// <param name="To">Lower end, m down the street.</param>
	public readonly record struct GrindSpotSpec(StreetSide Side, float From, float To);

	/// <summary>The parked cars along one side of the street. Engine-free.</summary>
	/// <param name="Kind">How they are parked.</param>
	/// <param name="From">Cars are parked from here on, m down the street.</param>
	/// <param name="To">Cars are parked up to here, m down the street.</param>
	public readonly record struct RowSpec(ParkingKind Kind, float From, float To);

	/// <summary>Where cars are parked on both sides of the street. Engine-free.</summary>
	public readonly record struct PatternSpec(RowSpec Oncoming, RowSpec Outgoing);

	/// <summary>The size of a vehicle that can be parked, m. Engine-free.</summary>
	public readonly record struct VehicleSize(float Length, float Width);

	/// <summary>The street of a chunk as <see cref="StreetPlanner"/> reads it; lengths are metres. Engine-free.</summary>
	public sealed class StreetSpec
	{
		/// <summary>From the middle of the street to the kerb.</summary>
		public required float HalfWidth { get; init; }

		/// <summary>
		/// Width of each lane where the street has room. The lanes lie on both sides of the middle of
		/// the street then.
		/// </summary>
		public required float LaneWidth { get; init; }

		/// <summary>
		/// Position down the street from which on the lanes lie on both sides of its middle again, as
		/// they do at its top.
		/// </summary>
		public required float LanesEnd { get; init; }

		/// <summary>The vehicles that can be parked, each equally likely. Every stall has room for the largest.</summary>
		public required IReadOnlyList<VehicleSize> Vehicles { get; init; }

		/// <summary>Least share of a bay's stalls that is taken; each share up to the largest is equally likely.</summary>
		public required float MinOccupancy { get; init; }

		/// <summary>Largest share of a bay's stalls that is taken.</summary>
		public required float MaxOccupancy { get; init; }

		/// <summary>Number of paints that the parked cars can have.</summary>
		public required int PaintCount { get; init; }

		/// <summary>The bays. A plan draws their cars in this order.</summary>
		public required IReadOnlyList<BaySpec> Bays { get; init; }

		/// <summary>The places for the grindables, each of which has room for one.</summary>
		public required IReadOnlyList<GrindSpotSpec> GrindSpots { get; init; }

		/// <summary>The length of each grindable along the street. There should not be more of them than places.</summary>
		public required IReadOnlyList<float> GrindableLengths { get; init; }
	}
}

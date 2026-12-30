using System;
using System.Collections.Generic;

namespace HillBomb3d.Street
{
	/// <summary>The lanes at one place of the street. Engine-free.</summary>
	/// <param name="Position">Distance down the street, m.</param>
	/// <param name="Middle">The line between the two lanes: distance from the middle of the street toward the oncoming side, m.</param>
	/// <param name="LaneWidth">Width of each lane, m.</param>
	public readonly record struct LanePoint(float Position, float Middle, float LaneWidth)
	{
		/// <summary>The middle of a lane: distance from the middle of the street toward the oncoming side, m.</summary>
		public float MiddleOf(StreetSide lane) => Middle + ((lane == StreetSide.Oncoming ? 0.5f : -0.5f) * LaneWidth);
	}

	/// <summary>A parked car. Engine-free.</summary>
	/// <param name="X">Its middle: distance from the middle of the street toward the oncoming side, m.</param>
	/// <param name="Position">Its middle: distance down the street, m.</param>
	/// <param name="TurnDeg">
	/// Turn about the upward axis, degrees: at 0 the front points down the street, at 90 toward the
	/// oncoming side.
	/// </param>
	/// <param name="Vehicle">Index of its vehicle in <see cref="StreetSpec.Vehicles"/>.</param>
	/// <param name="Paint">Index of its paint.</param>
	public readonly record struct ParkedCar(float X, float Position, float TurnDeg, int Vehicle, int Paint);

	/// <summary>The marked places for parked cars in one bay, taken or not. Engine-free.</summary>
	/// <param name="Side">Side of the street.</param>
	/// <param name="Kind">How cars are parked in them.</param>
	/// <param name="From">Upper end of the first stall, m down the street.</param>
	/// <param name="StallLength">Length of a stall along the kerb, m.</param>
	/// <param name="Depth">How far the stalls reach from the kerb into the street, m.</param>
	/// <param name="Count">Number of stalls.</param>
	public readonly record struct StallGroup(StreetSide Side, ParkingKind Kind, float From, float StallLength, float Depth, int Count)
	{
		/// <summary>Lower end of the last stall, m down the street.</summary>
		public float To => From + (Count * StallLength);
	}

	/// <summary>Where a grindable stands. Engine-free.</summary>
	/// <param name="Spot">Index of its place in <see cref="StreetSpec.GrindSpots"/>.</param>
	/// <param name="Position">Its middle: distance down the street, m.</param>
	public readonly record struct PlacedGrindable(int Spot, float Position);

	/// <summary>
	/// Where the grindables stand and cars are parked on a street, and where its lanes run past them.
	/// Engine-free.
	/// </summary>
	public sealed class StreetPlan
	{
		public StreetPlan(
			IReadOnlyList<LanePoint> lanes,
			IReadOnlyList<PlacedGrindable> grindables,
			IReadOnlyList<StallGroup> stalls,
			IReadOnlyList<ParkedCar> cars)
		{
			Lanes = lanes;
			Grindables = grindables;
			Stalls = stalls;
			Cars = cars;
		}

		/// <summary>
		/// The points where the lanes bend, down the street. Between two of them the lanes run
		/// straight, above the first and below the last as there.
		/// </summary>
		public IReadOnlyList<LanePoint> Lanes { get; }

		/// <summary>The grindables, in the order of <see cref="StreetSpec.GrindableLengths"/>.</summary>
		public IReadOnlyList<PlacedGrindable> Grindables { get; }

		public IReadOnlyList<StallGroup> Stalls { get; }

		public IReadOnlyList<ParkedCar> Cars { get; }

		/// <summary>The lanes at a distance down the street, m.</summary>
		public LanePoint LanesAt(float position)
		{
			for (int i = 1; i < Lanes.Count; i++)
			{
				LanePoint before = Lanes[i - 1];
				LanePoint after = Lanes[i];
				if (position < after.Position)
				{
					float t = Math.Clamp((position - before.Position) / (after.Position - before.Position), 0f, 1f);
					return new LanePoint(
						position,
						before.Middle + ((after.Middle - before.Middle) * t),
						before.LaneWidth + ((after.LaneWidth - before.LaneWidth) * t));
				}
			}

			return Lanes[^1] with { Position = position };
		}
	}
}

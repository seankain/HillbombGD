using System;
using System.Collections.Generic;
using System.Linq;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Street
{
	/// <summary>
	/// Parks cars along the street of a chunk and lays its lanes past them: they share the width that
	/// the parked cars leave. Finds places on the kerb for the grindables. Lengths are metres. See
	/// docs/street-layout.md. Engine-free.
	/// </summary>
	public static class StreetPlanner
	{
		/// <summary>Least width of a lane. The cars that drive in it are up to 3.2 m wide.</summary>
		public const float MinLaneWidth = 3.8f;

		/// <summary>How far a lane may shift to the side per metre down the street.</summary>
		public const float MaxShift = 0.25f;

		/// <summary>Least distance between a parked car and the kerb.</summary>
		public const float KerbGap = 0.1f;

		/// <summary>Distance at which the lanes run straight already before a row of parked cars, and still do after it.</summary>
		public const float Approach = 2f;

		// Rows that begin or end closer together than this do so at the same place for the lanes, which
		// would shift too abruptly in between.
		private const float MinShiftLength = 8f;

		// Some drivers leave this much more room to the kerb than others.
		private const float KerbGapSpread = 0.2f;

		// Room that a car needs at either end because it is not quite in line.
		private const float TurnRoom = 0.05f;

		private static readonly ParkingStyle _parallel = new(StallGap: 0.9f, Shift: 0.25f, MaxTurnDeg: 1f, BackwardChance: 0.0);
		private static readonly ParkingStyle _perpendicular = new(StallGap: 0.5f, Shift: 0.08f, MaxTurnDeg: 2.5f, BackwardChance: 0.2);

		/// <summary>Draws the places of the grindables and the parked cars of a pattern, and lays the lanes past its rows.</summary>
		public static StreetPlan Plan(StreetSpec street, PatternSpec pattern, ref HouseRandom random)
		{
			ArgumentNullException.ThrowIfNull(street);

			List<StallGroup> stalls = MarkStalls(street, pattern);

			// A grindable in a row of parked cars does not change the lanes: FindProblem has seen them past the whole row.
			List<LanePoint> lanes = LayLanes(street, stalls);
			List<PlacedGrindable> grindables = PlaceGrindables(street, stalls, ref random);
			stalls.RemoveAll(group => grindables.Exists(grindable => IsBeside(group, street.GrindSpots[grindable.Spot])));
			var cars = new List<ParkedCar>();
			foreach (StallGroup group in stalls)
			{
				ParkCars(street, group, cars, ref random);
			}

			return new StreetPlan(lanes, grindables, stalls, cars);
		}

		/// <summary>Why a pattern does not suit the street, or null if it does.</summary>
		public static string FindProblem(StreetSpec street, PatternSpec pattern)
		{
			ArgumentNullException.ThrowIfNull(street);

			List<LanePoint> lanes = LayLanes(street, MarkStalls(street, pattern));
			float narrowest = lanes.Min(point => point.LaneWidth);
			if (narrowest < MinLaneWidth)
			{
				return $"it leaves lanes of {narrowest:0.0} m, but they have to be {MinLaneWidth:0.0} m wide";
			}

			for (int i = 1; i < lanes.Count; i++)
			{
				float length = lanes[i].Position - lanes[i - 1].Position;
				float shift = MathF.Max(
					MathF.Abs(lanes[i].MiddleOf(StreetSide.Oncoming) - lanes[i - 1].MiddleOf(StreetSide.Oncoming)),
					MathF.Abs(lanes[i].MiddleOf(StreetSide.Outgoing) - lanes[i - 1].MiddleOf(StreetSide.Outgoing)));
				if (shift > MaxShift * length)
				{
					return $"a lane would shift by {shift:0.0} m from {lanes[i - 1].Position:0.0} to {lanes[i].Position:0.0} m " +
						$"down the street; it needs {shift / MaxShift:0.0} m for that";
				}
			}

			return null;
		}

		private static ParkingStyle StyleOf(ParkingKind kind) => kind == ParkingKind.Perpendicular ? _perpendicular : _parallel;

		// Size of a parked vehicle across the street.
		private static float DepthOf(VehicleSize vehicle, ParkingKind kind) =>
			kind == ParkingKind.Perpendicular ? vehicle.Length : vehicle.Width;

		/// <summary>Divides the bays, as far as they lie in the rows of the pattern, into stalls.</summary>
		private static List<StallGroup> MarkStalls(StreetSpec street, PatternSpec pattern)
		{
			var stalls = new List<StallGroup>();
			var largest = new VehicleSize(street.Vehicles.Max(vehicle => vehicle.Length), street.Vehicles.Max(vehicle => vehicle.Width));
			foreach (BaySpec bay in street.Bays)
			{
				RowSpec row = bay.Side == StreetSide.Oncoming ? pattern.Oncoming : pattern.Outgoing;
				if (row.Kind == ParkingKind.None)
				{
					continue;
				}

				float from = MathF.Max(bay.From, row.From);
				float to = MathF.Min(bay.To, row.To);
				float carLength = row.Kind == ParkingKind.Perpendicular ? largest.Width : largest.Length;
				float stallLength = carLength + StyleOf(row.Kind).StallGap;
				int count = (int)MathF.Floor((to - from) / stallLength);
				if (count > 0)
				{
					float first = 0.5f * (from + to - (count * stallLength));
					float depth = KerbGap + KerbGapSpread + (2f * TurnRoom) + DepthOf(largest, row.Kind);
					stalls.Add(new StallGroup(bay.Side, row.Kind, first, stallLength, depth, count));
				}
			}

			return stalls;
		}

		private static bool IsBeside(StallGroup stalls, GrindSpotSpec spot) =>
			stalls.Side == spot.Side && stalls.From < spot.To && stalls.To > spot.From;

		/// <summary>
		/// Draws a place for each grindable, first among those that the pattern leaves free of parked cars. A
		/// grindable that is shorter than its place stands anywhere in it, a longer one in the middle.
		/// </summary>
		private static List<PlacedGrindable> PlaceGrindables(StreetSpec street, List<StallGroup> stalls, ref HouseRandom random)
		{
			ILookup<bool, int> spots = Enumerable.Range(0, street.GrindSpots.Count)
				.ToLookup(spot => stalls.Exists(group => IsBeside(group, street.GrindSpots[spot])));
			List<int> free = spots[false].ToList();
			List<int> besideCars = spots[true].ToList();
			var grindables = new List<PlacedGrindable>();
			foreach (float length in street.GrindableLengths.Take(street.GrindSpots.Count))
			{
				List<int> choices = free.Count > 0 ? free : besideCars;
				int choice = random.Index(choices.Count);
				GrindSpotSpec spot = street.GrindSpots[choices[choice]];
				float play = 0.5f * MathF.Max(0f, spot.To - spot.From - length);
				float position = (0.5f * (spot.From + spot.To)) + (float)random.Range(-play, play);
				grindables.Add(new PlacedGrindable(choices[choice], position));
				choices.RemoveAt(choice);
			}

			return grindables;
		}

		private static void ParkCars(StreetSpec street, StallGroup stalls, List<ParkedCar> cars, ref HouseRandom random)
		{
			ParkingStyle style = StyleOf(stalls.Kind);
			float side = stalls.Side == StreetSide.Oncoming ? 1f : -1f;
			double occupancy = random.Range(street.MinOccupancy, street.MaxOccupancy);
			for (int i = 0; i < stalls.Count; i++)
			{
				if (!random.Chance(occupancy))
				{
					continue;
				}

				int vehicle = random.Index(street.Vehicles.Count);
				float kerbGap = KerbGap + TurnRoom + (float)random.Range(0.0, KerbGapSpread);
				float x = side * (street.HalfWidth - kerbGap - (0.5f * DepthOf(street.Vehicles[vehicle], stalls.Kind)));
				float position = stalls.From + ((i + 0.5f) * stalls.StallLength) + (float)random.Range(-style.Shift, style.Shift);

				// With the front to the kerb, or in the direction in which cars drive on this side.
				float turn = stalls.Kind == ParkingKind.Perpendicular ? side * 90f : 90f + (side * 90f);
				turn += random.Chance(style.BackwardChance) ? 180f : 0f;
				turn += (float)random.Range(-style.MaxTurnDeg, style.MaxTurnDeg);
				cars.Add(new ParkedCar(x, position, turn, vehicle, random.Index(street.PaintCount)));
			}
		}

		/// <summary>
		/// Lets the lanes share what the rows of parked cars leave of the street. They shift from one
		/// row to the next, and between a row and the ends of the street.
		/// </summary>
		private static List<LanePoint> LayLanes(StreetSpec street, List<StallGroup> stalls)
		{
			Row? oncoming = FindRow(stalls, StreetSide.Oncoming);
			Row? outgoing = FindRow(stalls, StreetSide.Outgoing);
			var bends = new SortedSet<float>();
			foreach (Row row in new[] { oncoming, outgoing }.OfType<Row>())
			{
				bends.Add(row.From);
				bends.Add(row.To);
			}

			var lanes = new List<LanePoint> { new(0f, 0f, street.LaneWidth) };
			foreach (float bend in bends)
			{
				float oncomingEdge = street.HalfWidth - DepthAt(oncoming, bend);
				float outgoingEdge = street.HalfWidth - DepthAt(outgoing, bend);
				float share = 0.5f * (oncomingEdge + outgoingEdge);
				lanes.Add(new LanePoint(bend, 0.5f * (oncomingEdge - outgoingEdge), MathF.Min(share, street.LaneWidth)));
			}

			lanes.Add(new LanePoint(street.LanesEnd, 0f, street.LaneWidth));
			return lanes;
		}

		private static Row? FindRow(List<StallGroup> stalls, StreetSide side)
		{
			List<StallGroup> groups = stalls.FindAll(group => group.Side == side);
			return groups.Count == 0
				? null
				: new Row(groups.Min(group => group.From) - Approach, groups.Max(group => group.To) + Approach, groups[0].Depth);
		}

		private static float DepthAt(Row? row, float position)
		{
			return row is Row present && position > present.From - MinShiftLength && position < present.To + MinShiftLength
				? present.Depth
				: 0f;
		}

		/// <summary>The stretch in which the lanes have to run clear of the parked cars on one side.</summary>
		private readonly record struct Row(float From, float To, float Depth);

		/// <summary>How drivers park.</summary>
		/// <param name="StallGap">What a stall is longer along the kerb than the car.</param>
		/// <param name="Shift">How far a car stands off the middle of its stall, at most.</param>
		/// <param name="MaxTurnDeg">How far a car is out of line, at most.</param>
		/// <param name="BackwardChance">How often a car stands the other way round.</param>
		private readonly record struct ParkingStyle(float StallGap, float Shift, float MaxTurnDeg, double BackwardChance);
	}
}

using System;
using System.Collections.Generic;
using System.Linq;
using HillBomb3d.Buildings.Generation;
using Xunit;

namespace HillBomb3d.Street.Tests
{
	public class StreetPlannerTests
	{
		private const int Seeds = 300;

		private static readonly RowSpec _none = new(ParkingKind.None, 0f, 1000f);
		private static readonly RowSpec _parallel = new(ParkingKind.Parallel, 0f, 1000f);
		private static readonly RowSpec _perpendicular = new(ParkingKind.Perpendicular, 30f, 1000f);

		// The vehicles of HillChunk.tscn.
		private static readonly VehicleSize[] _vehicles =
		[
			new(5.29f, 2.08f),
			new(4.9f, 1.96f),
			new(4.29f, 1.93f),
			new(4.5f, 2.01f),
			new(5.25f, 2f),
		];

		// The places for the grindables in HillChunk.tscn, first those on the oncoming side.
		private static readonly GrindSpotSpec[] _grindSpots = new[] { StreetSide.Oncoming, StreetSide.Outgoing }
			.SelectMany(side => Enumerable.Range(0, 4).Select(i => new GrindSpotSpec(side, 14.3f + (20f * i), 25.8f + (20f * i)))).ToArray();

		// The rail and the red kerb of HillChunk.tscn. The red kerb is longer than its place.
		private static readonly float[] _grindables = [2.98f, 12.62f];

		// The street of HillChunk.tscn.
		private static readonly StreetSpec _street = CreateStreet(0.5f, 1f);

		public static TheoryData<string> Patterns => new(_patterns.Keys);

		private static readonly Dictionary<string, PatternSpec> _patterns = new()
		{
			["open"] = new(_none, _none),
			["parallel, oncoming side"] = new(_parallel, _none),
			["parallel, outgoing side"] = new(_none, _parallel),
			["parallel, both sides"] = new(_parallel, _parallel),
			["perpendicular, oncoming side"] = new(_perpendicular, _none),
			["perpendicular, outgoing side"] = new(_none, _perpendicular),
			["changing to the outgoing side"] = new(_perpendicular with { To = 43f }, _perpendicular with { From = 74f }),
			["changing to the oncoming side"] = new(_perpendicular with { From = 74f }, _perpendicular with { To = 43f }),
		};

		private static StreetSpec CreateStreet(float minOccupancy, float maxOccupancy, BaySpec[] bays = null, float[] grindables = null)
		{
			return new StreetSpec
			{
				HalfWidth = 7.2f,
				LaneWidth = 6f,
				LanesEnd = 124.4f,
				Vehicles = _vehicles,
				MinOccupancy = minOccupancy,
				MaxOccupancy = maxOccupancy,
				PaintCount = 8,
				Bays = bays ??
				[
					new BaySpec(StreetSide.Outgoing, 13.6f, 27.2f),
					new BaySpec(StreetSide.Outgoing, 34.5f, 47.1f),
					new BaySpec(StreetSide.Outgoing, 54.4f, 66.9f),
					new BaySpec(StreetSide.Outgoing, 74.2f, 87.8f),
					new BaySpec(StreetSide.Oncoming, 13.6f, 27.2f),
					new BaySpec(StreetSide.Oncoming, 34.5f, 47.1f),
					new BaySpec(StreetSide.Oncoming, 54.4f, 66.9f),
					new BaySpec(StreetSide.Oncoming, 74.2f, 87.8f),
				],
				GrindSpots = _grindSpots,
				GrindableLengths = grindables ?? _grindables,
			};
		}

		private static StreetPlan Plan(PatternSpec pattern, uint seed, StreetSpec street = null)
		{
			var random = new HouseRandom(seed);
			return StreetPlanner.Plan(street ?? _street, pattern, ref random);
		}

		// The space that a parked car takes up along and across the street.
		private static (float FromX, float ToX, float From, float To) Extent(ParkedCar car)
		{
			(float sin, float cos) = MathF.SinCos(car.TurnDeg * MathF.PI / 180f);
			(float length, float width) = _vehicles[car.Vehicle];
			float x = 0.5f * ((MathF.Abs(sin) * length) + (MathF.Abs(cos) * width));
			float z = 0.5f * ((MathF.Abs(cos) * length) + (MathF.Abs(sin) * width));
			return (car.X - x, car.X + x, car.Position - z, car.Position + z);
		}

		[Theory]
		[MemberData(nameof(Patterns))]
		public void PatternSuitsTheStreet(string name)
		{
			Assert.Null(StreetPlanner.FindProblem(_street, _patterns[name]));
		}

		[Theory]
		[MemberData(nameof(Patterns))]
		public void EachCarStandsInAStall(string name)
		{
			for (uint seed = 0; seed < Seeds; seed++)
			{
				StreetPlan plan = Plan(_patterns[name], seed);
				var taken = new HashSet<(StallGroup, int)>();
				foreach (ParkedCar car in plan.Cars)
				{
					(float fromX, float toX, float from, float to) = Extent(car);
					StreetSide side = car.X > 0f ? StreetSide.Oncoming : StreetSide.Outgoing;
					StallGroup stalls = Assert.Single(plan.Stalls, group => group.Side == side && car.Position > group.From && car.Position < group.To);
					int stall = (int)((car.Position - stalls.From) / stalls.StallLength);
					float upperEnd = stalls.From + (stall * stalls.StallLength);
					float nearKerb = side == StreetSide.Oncoming ? toX : -fromX;
					float farFromKerb = side == StreetSide.Oncoming ? fromX : -toX;

					Assert.True(taken.Add((stalls, stall)), $"seed {seed}: two cars in a stall");
					Assert.InRange(from, upperEnd, upperEnd + stalls.StallLength);
					Assert.InRange(to, upperEnd, upperEnd + stalls.StallLength);
					Assert.InRange(nearKerb, 0f, _street.HalfWidth - StreetPlanner.KerbGap);
					Assert.InRange(farFromKerb, _street.HalfWidth - stalls.Depth, _street.HalfWidth);
				}
			}
		}

		[Theory]
		[MemberData(nameof(Patterns))]
		public void StallsLieInTheBays_AndInTheRowOfTheirSide(string name)
		{
			PatternSpec pattern = _patterns[name];
			foreach (StallGroup stalls in Plan(pattern, 1).Stalls)
			{
				RowSpec row = stalls.Side == StreetSide.Oncoming ? pattern.Oncoming : pattern.Outgoing;

				Assert.Equal(row.Kind, stalls.Kind);
				Assert.InRange(stalls.From, row.From, row.To);
				Assert.InRange(stalls.To, row.From, row.To);
				Assert.Contains(_street.Bays, bay => bay.Side == stalls.Side && stalls.From >= bay.From && stalls.To <= bay.To);
			}
		}

		[Theory]
		[MemberData(nameof(Patterns))]
		public void EachGrindableHasAPlaceOfItsOwn_WithoutParkedCars(string name)
		{
			for (uint seed = 0; seed < Seeds; seed++)
			{
				StreetPlan plan = Plan(_patterns[name], seed);

				Assert.Equal(_grindables.Length, plan.Grindables.Select(grindable => grindable.Spot).Distinct().Count());
				for (int i = 0; i < _grindables.Length; i++)
				{
					GrindSpotSpec spot = _grindSpots[plan.Grindables[i].Spot];
					float middle = 0.5f * (spot.From + spot.To);
					float play = 0.5f * MathF.Max(0f, spot.To - spot.From - _grindables[i]);

					Assert.InRange(plan.Grindables[i].Position, middle - play, middle + play);
					Assert.DoesNotContain(plan.Stalls, stalls => stalls.Side == spot.Side && stalls.From < spot.To && stalls.To > spot.From);
					Assert.DoesNotContain(plan.Cars, car =>
					{
						(_, _, float from, float to) = Extent(car);
						return car.X > 0f == (spot.Side == StreetSide.Oncoming) && from < spot.To && to > spot.From;
					});
				}
			}
		}

		[Theory]
		[InlineData("open", new[] { 0, 1, 2, 3, 4, 5, 6, 7 })]
		[InlineData("parallel, oncoming side", new[] { 4, 5, 6, 7 })]
		[InlineData("parallel, outgoing side", new[] { 0, 1, 2, 3 })]
		[InlineData("parallel, both sides", new[] { 0, 1, 2, 3, 4, 5, 6, 7 })]
		[InlineData("perpendicular, oncoming side", new[] { 0, 4, 5, 6, 7 })]
		[InlineData("perpendicular, outgoing side", new[] { 0, 1, 2, 3, 4 })]
		[InlineData("changing to the outgoing side", new[] { 0, 2, 3, 4, 5, 6 })]
		[InlineData("changing to the oncoming side", new[] { 0, 1, 2, 4, 6, 7 })]
		public void GrindablesStandAnywhere_ButRatherWhereNoCarsAreParked(string name, int[] spots)
		{
			StreetPlan[] plans = Enumerable.Range(0, 1000).Select(seed => Plan(_patterns[name], (uint)seed)).ToArray();
			for (int i = 0; i < _grindables.Length; i++)
			{
				int[] taken = plans.Select(plan => plan.Grindables[i].Spot).ToArray();

				Assert.Equal(spots, taken.Distinct().Order());
				Assert.All(spots, spot => Assert.InRange((double)taken.Count(other => other == spot) / plans.Length, (1.0 / spots.Length) - 0.05, (1.0 / spots.Length) + 0.05));
			}
		}

		[Fact]
		public void ShortGrindablesStandAnywhereInTheirPlace()
		{
			float[] offMiddle = Enumerable.Range(0, Seeds).Select(seed => Plan(_patterns["open"], (uint)seed).Grindables[0])
				.Select(rail => rail.Position - (0.5f * (_grindSpots[rail.Spot].From + _grindSpots[rail.Spot].To))).ToArray();

			// The rail has 8.52 m to spare.
			Assert.InRange(offMiddle.Min(), -4.26f, -4f);
			Assert.InRange(offMiddle.Max(), 4f, 4.26f);
		}

		[Theory]
		[MemberData(nameof(Patterns))]
		public void GrindablesDoNotChangeTheLanes(string name)
		{
			StreetPlan without = Plan(_patterns[name], 1, CreateStreet(0.5f, 1f, grindables: []));

			Assert.Empty(without.Grindables);
			for (uint seed = 0; seed < Seeds; seed++)
			{
				Assert.Equal(without.Lanes, Plan(_patterns[name], seed).Lanes);
			}
		}

		[Fact]
		public void GrindablesWithoutAPlaceAreLeftOut()
		{
			StreetPlan plan = Plan(_patterns["open"], 1, CreateStreet(0.5f, 1f, grindables: Enumerable.Repeat(3f, 10).ToArray()));

			Assert.Equal(Enumerable.Range(0, _grindSpots.Length), plan.Grindables.Select(grindable => grindable.Spot).Order());
			Assert.Empty(plan.Cars);
		}

		[Theory]
		[MemberData(nameof(Patterns))]
		public void LanesRunClearOfTheStalls_AndWithinTheKerbs(string name)
		{
			StreetPlan plan = Plan(_patterns[name], 1);
			for (float position = 0f; position < _street.LanesEnd; position += 0.1f)
			{
				LanePoint lanes = plan.LanesAt(position);
				float oncomingEdge = lanes.Middle + lanes.LaneWidth;
				float outgoingEdge = lanes.Middle - lanes.LaneWidth;

				Assert.InRange(oncomingEdge, 0f, _street.HalfWidth + 0.001f);
				Assert.InRange(outgoingEdge, -_street.HalfWidth - 0.001f, 0f);
				foreach (StallGroup stalls in plan.Stalls.Where(group =>
					position > group.From - StreetPlanner.Approach && position < group.To + StreetPlanner.Approach))
				{
					float edge = stalls.Side == StreetSide.Oncoming ? oncomingEdge : -outgoingEdge;
					Assert.InRange(edge, 0f, _street.HalfWidth - stalls.Depth + 0.001f);
				}
			}
		}

		[Theory]
		[MemberData(nameof(Patterns))]
		public void LanesAreInTheirOrdinaryPlace_AtTheEndsOfTheStreet(string name)
		{
			StreetPlan plan = Plan(_patterns[name], 1);
			foreach (float position in new[] { -1f, 0f, _street.LanesEnd, _street.LanesEnd + 5f })
			{
				Assert.Equal(new LanePoint(position, 0f, _street.LaneWidth), plan.LanesAt(position));
			}
		}

		[Fact]
		public void LanesShiftAwayFromTheParkedCars()
		{
			LanePoint parkedOnTheOncomingSide = Plan(_patterns["perpendicular, oncoming side"], 1).LanesAt(60f);
			LanePoint parkedOnTheOutgoingSide = Plan(_patterns["perpendicular, outgoing side"], 1).LanesAt(60f);
			LanePoint parkedOnBothSides = Plan(_patterns["parallel, both sides"], 1).LanesAt(60f);

			Assert.InRange(parkedOnTheOncomingSide.Middle, -3f, -2.7f);
			Assert.InRange(parkedOnTheOutgoingSide.Middle, 2.7f, 3f);
			Assert.Equal(0f, parkedOnBothSides.Middle, 3);
			Assert.InRange(parkedOnBothSides.LaneWidth, 4.6f, 4.9f);
		}

		[Fact]
		public void LanesChangeSides_BetweenTheRows()
		{
			StreetPlan plan = Plan(_patterns["changing to the outgoing side"], 1);

			Assert.InRange(plan.LanesAt(40f).Middle, -3f, -2.7f);
			Assert.InRange(plan.LanesAt(58f).Middle, -0.5f, 0.5f);
			Assert.InRange(plan.LanesAt(80f).Middle, 2.7f, 3f);
		}

		[Theory]
		[InlineData(0f, 0f)]
		[InlineData(0.5f, 0.5f)]
		[InlineData(0.4f, 1f)]
		[InlineData(1f, 1f)]
		public void ShareOfTheStallsIsTaken(float minOccupancy, float maxOccupancy)
		{
			StreetSpec street = CreateStreet(minOccupancy, maxOccupancy);
			int cars = 0;
			int stalls = 0;
			for (uint seed = 0; seed < Seeds; seed++)
			{
				StreetPlan plan = Plan(_patterns["perpendicular, oncoming side"], seed, street);
				cars += plan.Cars.Count;
				stalls += plan.Stalls.Sum(group => group.Count);
			}

			Assert.Equal(13 * Seeds, stalls);
			Assert.InRange((double)cars / stalls, (0.5 * (minOccupancy + maxOccupancy)) - 0.03, (0.5 * (minOccupancy + maxOccupancy)) + 0.03);
		}

		[Fact]
		public void CarsFaceTheKerb_OrTheWayTheyDrive()
		{
			Assert.All(Plan(_patterns["parallel, outgoing side"], 1).Cars, car => Assert.InRange(car.TurnDeg, -1f, 1f));
			Assert.All(Plan(_patterns["parallel, oncoming side"], 1).Cars, car => Assert.InRange(car.TurnDeg, 179f, 181f));

			ParkedCar[] cars = Enumerable.Range(0, Seeds)
				.SelectMany(seed => Plan(_patterns["perpendicular, oncoming side"], (uint)seed).Cars).ToArray();
			int nosesToTheKerb = cars.Count(car => MathF.Abs(car.TurnDeg - 90f) <= 2.5f);
			int tailsToTheKerb = cars.Count(car => MathF.Abs(car.TurnDeg - 270f) <= 2.5f);
			Assert.Equal(cars.Length, nosesToTheKerb + tailsToTheKerb);
			Assert.InRange((double)tailsToTheKerb / cars.Length, 0.15, 0.25);
		}

		[Fact]
		public void AllPaintsOccur()
		{
			IEnumerable<int> paints = Enumerable.Range(0, Seeds)
				.SelectMany(seed => Plan(_patterns["parallel, both sides"], (uint)seed).Cars).Select(car => car.Paint);

			Assert.Equal(Enumerable.Range(0, _street.PaintCount), paints.Distinct().Order());
		}

		[Fact]
		public void VehiclesAreEquallyLikely()
		{
			int[] vehicles = Enumerable.Range(0, Seeds)
				.SelectMany(seed => Plan(_patterns["parallel, both sides"], (uint)seed).Cars).Select(car => car.Vehicle).ToArray();

			for (int i = 0; i < _vehicles.Length; i++)
			{
				Assert.InRange((double)vehicles.Count(vehicle => vehicle == i) / vehicles.Length, 0.17, 0.23);
			}
		}

		[Theory]
		[InlineData("parallel, both sides")]
		[InlineData("perpendicular, oncoming side")]
		[InlineData("perpendicular, outgoing side")]
		public void EachVehicleStandsCloseToTheKerb(string name)
		{
			ParkedCar[] cars = Enumerable.Range(0, Seeds).SelectMany(seed => Plan(_patterns[name], (uint)seed).Cars).ToArray();
			for (int i = 0; i < _vehicles.Length; i++)
			{
				// Short vehicles do not stand in the middle of a stall that has room for the largest.
				Assert.All(cars.Where(car => car.Vehicle == i), car =>
				{
					(float fromX, float toX, _, _) = Extent(car);
					Assert.InRange(_street.HalfWidth - MathF.Max(toX, -fromX), StreetPlanner.KerbGap, 0.36f);
				});
			}
		}

		[Fact]
		public void StallsHaveRoomForTheLargestVehicle()
		{
			// The longest vehicle is not the widest one.
			var street = new StreetSpec
			{
				HalfWidth = 7.2f,
				LaneWidth = 6f,
				LanesEnd = 124.4f,
				Vehicles = [new VehicleSize(5f, 1.8f), new VehicleSize(4f, 2f)],
				MinOccupancy = 1f,
				MaxOccupancy = 1f,
				PaintCount = 1,
				Bays = [new BaySpec(StreetSide.Oncoming, 40f, 60f)],
				GrindSpots = [],
				GrindableLengths = [],
			};
			StallGroup alongTheKerb = Assert.Single(Plan(_patterns["parallel, oncoming side"], 1, street).Stalls);
			StallGroup atARightAngle = Assert.Single(Plan(_patterns["perpendicular, oncoming side"], 1, street).Stalls);

			Assert.InRange(alongTheKerb.StallLength, 5f, 6f);
			Assert.InRange(alongTheKerb.Depth, 2f, 3f);
			Assert.InRange(atARightAngle.StallLength, 2f, 3f);
			Assert.InRange(atARightAngle.Depth, 5f, 6f);
		}

		[Fact]
		public void SameSeed_GivesTheSameStreet()
		{
			PatternSpec pattern = _patterns["perpendicular, outgoing side"];

			Assert.Equal(Plan(pattern, 7).Cars, Plan(pattern, 7).Cars);
			Assert.Equal(Plan(pattern, 7).Grindables, Plan(pattern, 7).Grindables);
			Assert.NotEqual(Plan(pattern, 7).Cars, Plan(pattern, 8).Cars);
			Assert.NotEqual(Plan(pattern, 7).Grindables, Plan(pattern, 8).Grindables);
		}

		[Fact]
		public void RowsThatEndCloseTogether_DoNotJerkTheLanes()
		{
			// The bays on the two sides end 1 m apart.
			StreetSpec street = CreateStreet(1f, 1f, [
				new BaySpec(StreetSide.Outgoing, 40f, 60f),
				new BaySpec(StreetSide.Oncoming, 41f, 61f),
			]);

			Assert.Null(StreetPlanner.FindProblem(street, _patterns["parallel, both sides"]));
		}

		[Fact]
		public void TooNarrowLanes_AreAProblem()
		{
			Assert.Contains("lanes of", StreetPlanner.FindProblem(_street, new PatternSpec(_perpendicular, _parallel)));
			Assert.Contains("lanes of", StreetPlanner.FindProblem(_street, new PatternSpec(_perpendicular, _perpendicular)));
		}

		[Fact]
		public void TooAbruptShift_IsAProblem()
		{
			StreetSpec street = CreateStreet(1f, 1f, [
				new BaySpec(StreetSide.Oncoming, 20f, 40f),
				new BaySpec(StreetSide.Outgoing, 58f, 80f),
			]);

			Assert.Contains("shift", StreetPlanner.FindProblem(_street, new PatternSpec(_none, _perpendicular with { From = 0f })));
			Assert.Contains("shift", StreetPlanner.FindProblem(street, new PatternSpec(_perpendicular with { From = 0f }, _perpendicular)));
		}
	}
}

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using Xunit;

namespace HillBomb3d.Buildings.Generation.Tests
{
	/// <summary>
	/// Invariants of <c>docs/procedural-houses-design.md</c> over many seeds for
	/// each of the design document's eight lot types. The seed count per lot
	/// defaults to 5 000; set HOUSE_TEST_SEEDS to change it.
	/// </summary>
	public class HouseInvariantTests
	{
		private const uint SeedBase = 1234;
		private const int DefaultSeedCount = 5000;
		private const int MaxReported = 10;

		private static readonly HouseStyle _style = HouseStyle.CreateDefault();

		public static TheoryData<string> CheckLotNames => PrototypeParityTests.TheoryRows(PrototypeFixture.Instance.Lots.Where(l => l.Set == "check").Select(l => l.Name));

		private static int SeedCount
		{
			get
			{
				string value = Environment.GetEnvironmentVariable("HOUSE_TEST_SEEDS");
				return int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int count) && (count > 0) ? count : DefaultSeedCount;
			}
		}

		/// <summary>Invariants 1 to 5, plus structural checks the prototype does not make.</summary>
		[Theory]
		[MemberData(nameof(CheckLotNames))]
		public void GeneratedHousesSatisfyInvariants(string lotName)
		{
			LotSpec lot = PrototypeFixture.Instance.FindLot(lotName).Spec;
			var generator = new HouseGenerator(_style);
			var blueprint = new HouseBlueprint();
			var errors = new List<string>();
			var failures = new List<string>();
			int failedHouses = 0;
			int seeds = SeedCount;
			for (int i = 0; i < seeds; i++)
			{
				uint seed = HouseHash.Combine(SeedBase, (uint)i);
				generator.Generate(lot, seed, blueprint);
				errors.Clear();
				HouseBlueprintValidator.Validate(lot, blueprint, errors);
				CheckStructure(lot, blueprint, errors);
				if (errors.Count > 0)
				{
					failedHouses++;
					if (failures.Count < MaxReported)
					{
						failures.Add($"seed {seed}: {string.Join("; ", errors)}");
					}
				}
			}

			Assert.True(failedHouses == 0, $"{lotName}: {failedHouses} of {seeds} houses violate invariants{Environment.NewLine}{string.Join(Environment.NewLine, failures)}");
		}

		/// <summary>Invariant 6: the same lot and seed produce an identical blueprint.</summary>
		[Fact]
		public void SameLotAndSeedProduceIdenticalBlueprints()
		{
			LotSpec lot = PrototypeFixture.Instance.Lots[0].Spec;
			var first = new HouseGenerator(_style);
			var second = new HouseGenerator(_style);
			var a = new HouseBlueprint();
			var b = new HouseBlueprint();
			int mismatches = 0;
			for (int i = 0; i < 1000; i++)
			{
				uint seed = HouseHash.Combine(99, (uint)i);
				first.Generate(lot, seed, a);
				second.Generate(lot, seed, b);
				mismatches += BlueprintAssert.Same(a, b) ? 0 : 1;
			}

			Assert.Equal(0, mismatches);
		}

		[Fact]
		public void ValidatorReportsBrokenBlueprints()
		{
			var lot = new LotSpec(8, 10, 17);
			var blueprint = new HouseBlueprint();
			new HouseGenerator(_style).Generate(lot, 5, blueprint);
			Assert.Empty(HouseBlueprintValidator.Validate(lot, blueprint));

			// A massing tile removed leaves a hole; the same tile added twice overlaps.
			int tile = blueprint.PieceList.FindIndex(p => p.Role == PieceRole.Massing);
			PiecePlacement removed = blueprint.PieceList[tile];
			blueprint.PieceList.RemoveAt(tile);
			Assert.Contains(HouseBlueprintValidator.Validate(lot, blueprint), e => e.StartsWith("facade coverage errors", StringComparison.Ordinal));

			blueprint.PieceList.Insert(tile, removed);
			blueprint.PieceList.Add(removed);
			Assert.Contains(HouseBlueprintValidator.Validate(lot, blueprint), e => e.StartsWith("facade coverage errors", StringComparison.Ordinal));
			blueprint.PieceList.RemoveAt(blueprint.PieceList.Count - 1);

			// A window outside the lot, and a main floor below the clearance.
			blueprint.PieceList.Add(new PiecePlacement(PieceId.Bay, PieceRole.Detail, 3.0, 5.0, 0.0, 0.0, 1.0, 1.0, 1.0));
			Assert.Contains(HouseBlueprintValidator.Validate(lot, blueprint), e => e.Contains("exceeds lot half-width", StringComparison.Ordinal));
			blueprint.PieceList.RemoveAt(blueprint.PieceList.Count - 1);

			blueprint.MainFloor = lot.GroundAt(lot.Width / 2);
			Assert.Contains("main floor too low", HouseBlueprintValidator.Validate(lot, blueprint));
		}

		private static void CheckStructure(in LotSpec lot, HouseBlueprint blueprint, List<string> errors)
		{
			int bays = blueprint.Columns.Count(c => c.Kind == ColumnKind.Bay);
			int entries = blueprint.Columns.Count(c => c.Kind == ColumnKind.Entry);
			int fires = blueprint.Columns.Count(c => c.Kind == ColumnKind.Fire);

			if (blueprint.GroundModules.Count != blueprint.Columns.Count)
			{
				errors.Add("one ground module per column expected");
			}

			if ((blueprint.Colliders.Count(c => c.Kind == ColliderKind.Massing) != 1)
				|| (blueprint.Colliders.Count(c => c.Kind == ColliderKind.Stoop) != entries)
				|| (blueprint.Colliders.Count(c => c.Kind == ColliderKind.BayStack) != bays))
			{
				errors.Add("colliders: expected one massing box, one stoop per entry and one stack per bay");
			}

			if (blueprint.CountPieces(PieceId.Bay) != (bays * blueprint.UpperStoreys))
			{
				errors.Add("expected one bay piece per bay column and upper storey");
			}

			if ((blueprint.CountPieces(PieceId.FireEscapeTop) != fires)
				|| (blueprint.CountPieces(PieceId.FireEscape) != (fires * (blueprint.UpperStoreys - 1))))
			{
				errors.Add("expected one fire escape per fire column and upper storey");
			}

			if ((blueprint.CountPieces(PieceId.Door) != entries)
				|| (blueprint.CountPieces(PieceId.Garage) != blueprint.GroundModules.Count(m => m.Kind == GroundModuleKind.Garage)))
			{
				errors.Add("expected one door per entry and one garage piece per garage module");
			}

			if (!lot.AllowGarage && (blueprint.CountPieces(PieceId.Garage) > 0))
			{
				errors.Add("garage on a lot that does not allow garages");
			}

			if ((blueprint.Parapet > 0.0) != (blueprint.Pieces.Count(p => p.Role == PieceRole.Parapet) == 1))
			{
				errors.Add("expected one parapet piece exactly when the parapet height is positive");
			}

			// Columns in layout order from the downhill end, non-overlapping, inside the lot.
			for (int i = 0; i < blueprint.Columns.Count; i++)
			{
				FacadeColumn column = blueprint.Columns[i];
				double left = column.X - (column.Width / 2);
				double right = column.X + (column.Width / 2);
				if ((left < ((-lot.Width / 2) - 1e-9)) || (right > ((lot.Width / 2) + 1e-9)))
				{
					errors.Add($"column {i} extends beyond the lot");
				}

				if ((i > 0) && ((blueprint.DownhillSign * (column.X - blueprint.Columns[i - 1].X)) > 0.0))
				{
					errors.Add($"column {i} is not laid out away from the downhill end");
				}
			}

			foreach (PiecePlacement piece in blueprint.Pieces)
			{
				if (!double.IsFinite(piece.X) || !double.IsFinite(piece.Y) || !double.IsFinite(piece.Z) || !double.IsFinite(piece.Yaw)
					|| !(piece.ScaleX > 0.0) || !(piece.ScaleY > 0.0) || !(piece.ScaleZ > 0.0)
					|| !double.IsFinite(piece.ScaleX) || !double.IsFinite(piece.ScaleY) || !double.IsFinite(piece.ScaleZ))
				{
					errors.Add($"{piece.Piece} has a non-finite value or a scale that is not positive");
					break;
				}
			}

			foreach (BoxCollider collider in blueprint.Colliders)
			{
				if (!double.IsFinite(collider.CenterX) || !double.IsFinite(collider.CenterY) || !double.IsFinite(collider.CenterZ)
					|| !(collider.SizeX > 0.0) || !(collider.SizeY > 0.0) || !(collider.SizeZ > 0.0))
				{
					errors.Add($"{collider.Kind} collider has a non-finite centre or a size that is not positive");
					break;
				}
			}
		}
	}
}

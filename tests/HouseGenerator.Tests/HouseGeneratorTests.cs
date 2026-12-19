using System;
using System.Linq;
using Xunit;

namespace HillBomb3d.Buildings.Generation.Tests
{
	public class HouseGeneratorTests
	{
		private static readonly HouseStyle _style = HouseStyle.CreateDefault();

		[Theory]
		[InlineData(8.0, HouseArchetype.RowHouse)]
		[InlineData(9.5, HouseArchetype.RowHouse)]
		[InlineData(10.4, HouseArchetype.TwoBayFlats)]
		[InlineData(13.0, HouseArchetype.TwoBayFlats)]
		[InlineData(13.6, HouseArchetype.Apartment)]
		[InlineData(20.0, HouseArchetype.Apartment)]
		public void LotWidthSelectsArchetype(double width, HouseArchetype expected)
		{
			var generator = new HouseGenerator(_style);
			var blueprint = new HouseBlueprint();
			for (uint seed = 0; seed < 50; seed++)
			{
				generator.Generate(new LotSpec(width, 10, 0), seed, blueprint);
				Assert.Equal(expected, blueprint.Archetype);
			}
		}

		[Theory]
		[InlineData(6.3)]
		[InlineData(10.0)]
		[InlineData(13.3)]
		[InlineData(20.5)]
		public void LotWithoutFittingArchetypeThrowsAndLeavesBlueprintCleared(double width)
		{
			var generator = new HouseGenerator(_style);
			var blueprint = new HouseBlueprint();
			generator.Generate(new LotSpec(8, 10, 0), 1, blueprint);

			Assert.Throws<ArgumentException>(() => generator.Generate(new LotSpec(width, 10, 0), 1, blueprint));
			Assert.Empty(blueprint.Pieces);
			Assert.Empty(blueprint.Colliders);
			Assert.Null(blueprint.Paint);
		}

		[Fact]
		public void ArchetypeMaskRestrictsTheDraw()
		{
			var generator = new HouseGenerator(_style);
			var blueprint = new HouseBlueprint();

			Assert.Throws<ArgumentException>(() => generator.Generate(new LotSpec(8, 10, 0, ArchetypeMask.TwoBayFlats | ArchetypeMask.Apartment), 1, blueprint));
			Assert.Throws<ArgumentException>(() => generator.Generate(new LotSpec(8, 10, 0, ArchetypeMask.None), 1, blueprint));

			// A style whose archetypes overlap in width: the mask decides.
			var overlapping = new HouseStyle
			{
				Archetypes = _style.Archetypes.Select(a => new ArchetypeStyle
				{
					Archetype = a.Archetype,
					MaxWidth = 20.0,
					MinUpperStoreys = a.MinUpperStoreys,
					MaxUpperStoreys = a.MaxUpperStoreys,
					Variants = a.Variants,
					GarageChance = a.GarageChance,
					MinParapet = a.MinParapet,
					MaxParapet = a.MaxParapet,
					Weight = a.Weight,
				}).ToArray(),
				PaintSchemes = _style.PaintSchemes,
			};
			var overlappingGenerator = new HouseGenerator(overlapping);
			int[] counts = new int[3];
			for (uint seed = 0; seed < 600; seed++)
			{
				overlappingGenerator.Generate(new LotSpec(16, 12, 0), seed, blueprint);
				counts[(int)blueprint.Archetype]++;
				overlappingGenerator.Generate(new LotSpec(16, 12, 0, ArchetypeMask.Apartment), seed, blueprint);
				Assert.Equal(HouseArchetype.Apartment, blueprint.Archetype);
			}

			// Weights 6 : 3 : 2 over 600 houses: expected 327, 164, 109.
			Assert.All(counts, c => Assert.True(c > 60, $"counts {string.Join(", ", counts)}"));
			Assert.True((counts[0] > counts[1]) && (counts[1] > counts[2]), $"counts {string.Join(", ", counts)}");
		}

		[Fact]
		public void AllowGarageFalseProducesNoGarages()
		{
			var generator = new HouseGenerator(_style);
			var blueprint = new HouseBlueprint();
			var lot = new LotSpec(11, 11, 0, allowGarage: false);
			for (uint seed = 0; seed < 500; seed++)
			{
				generator.Generate(lot, seed, blueprint);
				Assert.Equal(0, blueprint.CountPieces(PieceId.Garage));
				Assert.DoesNotContain(blueprint.GroundModules, m => m.Kind == GroundModuleKind.Garage);
				Assert.Empty(HouseBlueprintValidator.Validate(lot, blueprint));
			}
		}

		[Fact]
		public void GradeSetsTheDownhillEnd()
		{
			var generator = new HouseGenerator(_style);
			var blueprint = new HouseBlueprint();
			int flatStartsAtMinusX = 0;
			for (uint seed = 0; seed < 400; seed++)
			{
				generator.Generate(new LotSpec(8, 10, 17), seed, blueprint);
				Assert.Equal(-1, blueprint.DownhillSign);
				Assert.Equal(ColumnKind.Bay, blueprint.Columns[0].Kind);
				Assert.True(blueprint.Columns[0].X < blueprint.Columns[1].X);

				generator.Generate(new LotSpec(8, 10, -17), seed, blueprint);
				Assert.Equal(1, blueprint.DownhillSign);
				Assert.True(blueprint.Columns[0].X > blueprint.Columns[1].X);

				generator.Generate(new LotSpec(8, 10, 0), seed, blueprint);
				flatStartsAtMinusX += blueprint.DownhillSign < 0 ? 1 : 0;
			}

			// Flat lots start from either end with probability 0.5.
			Assert.InRange(flatStartsAtMinusX, 140, 260);
		}

		[Fact]
		public void ReusedBlueprintEqualsFreshBlueprint()
		{
			var generator = new HouseGenerator(_style);
			var reused = new HouseBlueprint();
			var lots = new[] { new LotSpec(18, 14, 0), new LotSpec(7, 10, 17), new LotSpec(11, 11, -17), new LotSpec(16, 14, 0) };
			for (uint seed = 0; seed < 200; seed++)
			{
				foreach (LotSpec lot in lots)
				{
					generator.Generate(lot, seed, reused);
					var fresh = new HouseBlueprint();
					new HouseGenerator(_style).Generate(lot, seed, fresh);
					Assert.True(BlueprintAssert.Same(fresh, reused), $"seed {seed}, lot {lot.Width} m");
				}
			}
		}

		[Fact]
		public void GenerationAllocatesNothingOnceWarm()
		{
			var generator = new HouseGenerator(_style);
			var blueprint = new HouseBlueprint();
			var lots = new[] { new LotSpec(8, 10, 17), new LotSpec(8, 10, -17), new LotSpec(18, 14, 0) };
			for (uint seed = 0; seed < 2000; seed++)
			{
				generator.Generate(lots[seed % 3], seed, blueprint);
			}

			long before = GC.GetAllocatedBytesForCurrentThread();
			for (uint seed = 0; seed < 300; seed++)
			{
				generator.Generate(lots[seed % 3], seed, blueprint);
			}

			long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
			Assert.Equal(0, allocated);
		}

		[Fact]
		public void SeedChangesTheHouse()
		{
			var generator = new HouseGenerator(_style);
			var a = new HouseBlueprint();
			var b = new HouseBlueprint();
			var lot = new LotSpec(8, 10, 17);
			int identical = 0;
			for (uint seed = 0; seed < 200; seed++)
			{
				generator.Generate(lot, seed, a);
				generator.Generate(lot, seed + 1000, b);
				identical += BlueprintAssert.Same(a, b) ? 1 : 0;
			}

			// Seeds differ, so the blueprints differ at least in Seed; check geometry too.
			Assert.Equal(0, identical);
			generator.Generate(lot, 1, a);
			generator.Generate(lot, 2, b);
			Assert.False(a.Pieces.SequenceEqual(b.Pieces));
		}

		[Theory]
		[InlineData(0.0, 10.0, 0.0)]
		[InlineData(-8.0, 10.0, 0.0)]
		[InlineData(double.NaN, 10.0, 0.0)]
		[InlineData(8.0, 0.0, 0.0)]
		[InlineData(8.0, double.PositiveInfinity, 0.0)]
		[InlineData(8.0, 10.0, 75.0)]
		[InlineData(8.0, 10.0, double.NaN)]
		public void InvalidLotThrows(double width, double depth, double grade)
		{
			var generator = new HouseGenerator(_style);
			Assert.Throws<ArgumentOutOfRangeException>(() => generator.Generate(new LotSpec(width, depth, grade), 1, new HouseBlueprint()));
		}

		[Fact]
		public void DefaultLotThrows()
		{
			var generator = new HouseGenerator(_style);
			Assert.Throws<ArgumentOutOfRangeException>(() => generator.Generate(default(LotSpec), 1, new HouseBlueprint()));
		}

		[Fact]
		public void NullArgumentsThrow()
		{
			Assert.Throws<ArgumentNullException>(() => new HouseGenerator(null));
			Assert.Throws<ArgumentNullException>(() => new HouseGenerator(_style).Generate(new LotSpec(8, 10, 0), 1, null));
		}

		[Fact]
		public void DefaultStyleMatchesDesignTables()
		{
			var style = HouseStyle.CreateDefault();
			style.Validate();

			Assert.Equal(new[] { HouseArchetype.RowHouse, HouseArchetype.TwoBayFlats, HouseArchetype.Apartment }, style.Archetypes.Select(a => a.Archetype));
			Assert.Equal(new[] { 9.5, 13.0, 20.0 }, style.Archetypes.Select(a => a.MaxWidth));
			Assert.Equal(new[] { 6.0, 3.0, 2.0 }, style.Archetypes.Select(a => a.Weight));
			Assert.Equal(14, style.PaintSchemes.Count);
			Assert.Equal(23.0, style.PaintSchemes.Sum(p => p.Weight));
			Assert.Equal(4.0, style.ColumnWidth(ColumnKind.Bay));
			Assert.Equal(2.4, style.ColumnWidth(ColumnKind.Entry), 12);
			Assert.Equal(3.2, style.ColumnWidth(ColumnKind.Fire), 12);
			// Bay · fire · entry · bay: the narrowest apartment lot.
			Assert.Equal(13.6, style.VariantMinWidth(style.Archetypes[2].Variants[0]), 12);
		}

		[Fact]
		public void InvalidStyleIsRejected()
		{
			var valid = HouseStyle.CreateDefault();

			Assert.Throws<ArgumentException>(() => new HouseGenerator(new HouseStyle { PaintSchemes = valid.PaintSchemes }));
			Assert.Throws<ArgumentException>(() => new HouseGenerator(new HouseStyle { Archetypes = valid.Archetypes }));
			Assert.Throws<ArgumentException>(() => new HouseGenerator(new HouseStyle
			{
				Archetypes = valid.Archetypes,
				PaintSchemes = new[] { new PaintScheme { Name = "bad", Body = new PaletteCell(8, 0), Trim = new PaletteCell(0, 0) } },
			}));
			Assert.Throws<ArgumentException>(() => new HouseGenerator(new HouseStyle
			{
				Archetypes = valid.Archetypes,
				PaintSchemes = valid.PaintSchemes,
				CorniceScales = Array.Empty<double>(),
			}));
			Assert.Throws<ArgumentException>(() => new HouseGenerator(new HouseStyle
			{
				Archetypes = new[] { new ArchetypeStyle { Archetype = HouseArchetype.RowHouse, MaxWidth = 9.5, MinUpperStoreys = 3, MaxUpperStoreys = 2, Variants = valid.Archetypes[0].Variants } },
				PaintSchemes = valid.PaintSchemes,
			}));
		}
	}
}

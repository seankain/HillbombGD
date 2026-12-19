using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using Xunit;

namespace HillBomb3d.Buildings.Generation.Tests
{
	/// <summary>
	/// The C# generator against the prototype: blueprint by blueprint for the
	/// fixture's cases, and through counts and sums over 2 000 seeds per lot.
	/// </summary>
	public class PrototypeParityTests
	{
		private static readonly HouseStyle _style = HouseStyle.CreateDefault();

		public static TheoryData<string> CaseNames => TheoryRows(PrototypeFixture.Instance.Cases.Select(c => c.Name));

		public static TheoryData<string> LotNames => TheoryRows(PrototypeFixture.Instance.Lots.Select(l => l.Name));

		[Fact]
		public void FixtureCoversEveryLotAndPiece()
		{
			PrototypeFixture fixture = PrototypeFixture.Instance;
			Assert.Equal(11, fixture.Lots.Count);
			Assert.Equal(8, fixture.Lots.Count(l => l.Set == "check"));
			Assert.All(fixture.Lots, lot => Assert.Contains(fixture.Cases, c => c.Lot == lot));

			var pieces = new HashSet<string>(fixture.Cases.SelectMany(c => c.Data.GetProperty("pieces").EnumerateArray().Select(p => p[0].GetString())));
			foreach (PieceId piece in Enum.GetValues<PieceId>())
			{
				Assert.Contains(PrototypeNames.Name(piece), pieces);
			}
		}

		[Theory]
		[MemberData(nameof(CaseNames))]
		public void BlueprintMatchesPrototype(string caseName)
		{
			FixtureCase fixtureCase = PrototypeFixture.Instance.FindCase(caseName);
			double tolerance = Math.Pow(10, -PrototypeFixture.Instance.Decimals);
			var generator = new HouseGenerator(_style);
			var blueprint = new HouseBlueprint();
			generator.Generate(fixtureCase.Lot.Spec, fixtureCase.Seed, blueprint);

			var check = new Comparer($"{caseName} (seed {fixtureCase.Seed})", tolerance);
			JsonElement expected = fixtureCase.Data;
			check.Equal("archetype", PrototypeNames.Archetype(expected.GetProperty("archetype").GetString()), blueprint.Archetype);
			check.Equal("variant", expected.GetProperty("variant").GetInt32(), blueprint.VariantIndex);
			check.Equal("downhillSign", expected.GetProperty("downhillSign").GetInt32(), blueprint.DownhillSign);
			check.Equal("upper", expected.GetProperty("upper").GetInt32(), blueprint.UpperStoreys);
			check.Equal("paint", expected.GetProperty("paint").GetString(), blueprint.Paint.Name);
			check.Equal("paint index", blueprint.PaintSchemeIndex, IndexOfPaint(blueprint.Paint));
			check.Near("corniceScale", expected.GetProperty("corniceScale").GetDouble(), blueprint.CorniceScale);
			check.Equal("cornice", PrototypeNames.Piece(expected.GetProperty("cornice").GetString()), blueprint.CornicePiece);
			check.Equal("beltCourse", expected.GetProperty("beltCourse").GetBoolean(), blueprint.HasBeltCourse);
			check.Equal("pairedWindows", expected.GetProperty("pairedWindows").GetBoolean(), blueprint.HasPairedWindows);
			check.Near("parapet", expected.GetProperty("parapet").GetDouble(), blueprint.Parapet);
			check.Near("depth", expected.GetProperty("depth").GetDouble(), blueprint.Depth);
			check.Near("mainFloor", expected.GetProperty("mainFloor").GetDouble(), blueprint.MainFloor);
			check.Near("roofLine", expected.GetProperty("roofLine").GetDouble(), blueprint.RoofLine);
			check.Near("top", expected.GetProperty("top").GetDouble(), blueprint.Top);
			check.Near("bottom", expected.GetProperty("bottom").GetDouble(), blueprint.Bottom);

			check.List("columns", expected.GetProperty("columns"), blueprint.Columns, (label, e, a) =>
			{
				check.Equal(label + ".kind", PrototypeNames.Column(e[0].GetString()), a.Kind);
				check.Near(label + ".x", e[1].GetDouble(), a.X);
				check.Near(label + ".width", e[2].GetDouble(), a.Width);
			});
			check.List("ground", expected.GetProperty("ground"), blueprint.GroundModules, (label, e, a) =>
			{
				check.Equal(label + ".kind", PrototypeNames.Ground(e[0].GetString()), a.Kind);
				check.Near(label + ".x", e[1].GetDouble(), a.X);
				check.Near(label + ".base", e[2].GetDouble(), a.Base);
				check.Near(label + ".top", e[3].GetDouble(), a.Top);
				check.Near(label + ".groundLow", e[4].GetDouble(), a.GroundLow);
				check.Near(label + ".groundHigh", e[5].GetDouble(), a.GroundHigh);
			});
			check.List("openings", expected.GetProperty("openings"), blueprint.Openings, (label, e, a) =>
			{
				check.Near(label + ".x0", e[0].GetDouble(), a.X0);
				check.Near(label + ".x1", e[1].GetDouble(), a.X1);
				check.Near(label + ".y0", e[2].GetDouble(), a.Y0);
				check.Near(label + ".y1", e[3].GetDouble(), a.Y1);
			});
			check.List("pieces", expected.GetProperty("pieces"), blueprint.Pieces, (label, e, a) =>
			{
				check.Equal(label + ".id", PrototypeNames.Piece(e[0].GetString()), a.Piece);
				check.Equal(label + ".role", PrototypeNames.Role(e[1].GetString()), a.Role);
				check.Near(label + ".x", e[2].GetDouble(), a.X);
				check.Near(label + ".y", e[3].GetDouble(), a.Y);
				check.Near(label + ".z", e[4].GetDouble(), a.Z);
				check.Near(label + ".yaw", e[5].GetDouble(), a.Yaw);
				check.Near(label + ".scaleX", e[6].GetDouble(), a.ScaleX);
				check.Near(label + ".scaleY", e[7].GetDouble(), a.ScaleY);
				check.Near(label + ".scaleZ", e[8].GetDouble(), a.ScaleZ);
			});
			check.List("colliders", expected.GetProperty("colliders"), blueprint.Colliders, (label, e, a) =>
			{
				check.Equal(label + ".kind", PrototypeNames.Collider(e[0].GetString()), a.Kind);
				check.Near(label + ".centerX", e[1].GetDouble(), a.CenterX);
				check.Near(label + ".centerY", e[2].GetDouble(), a.CenterY);
				check.Near(label + ".centerZ", e[3].GetDouble(), a.CenterZ);
				check.Near(label + ".sizeX", e[4].GetDouble(), a.SizeX);
				check.Near(label + ".sizeY", e[5].GetDouble(), a.SizeY);
				check.Near(label + ".sizeZ", e[6].GetDouble(), a.SizeZ);
			});

			check.AssertNoMismatches();
		}

		[Theory]
		[MemberData(nameof(LotNames))]
		public void AggregatesMatchPrototype(string lotName)
		{
			PrototypeFixture fixture = PrototypeFixture.Instance;
			FixtureLot lot = fixture.FindLot(lotName);
			JsonElement expected = fixture.Aggregates[lotName];
			var generator = new HouseGenerator(_style);
			var blueprint = new HouseBlueprint();
			var archetypes = new Dictionary<string, int>();
			var paints = new Dictionary<string, int>();
			var pieces = new Dictionary<string, int>();
			var roles = new Dictionary<string, int>();
			var colliders = new Dictionary<string, int>();
			var sums = new Dictionary<string, double>();
			int garageHouses = 0;
			int beltCourses = 0;
			int pairedWindows = 0;
			int smallCornices = 0;

			for (int i = 0; i < fixture.AggregateSeedCount; i++)
			{
				generator.Generate(lot.Spec, HouseHash.Combine(fixture.AggregateSeedBase, (uint)i), blueprint);
				Increment(archetypes, ArchetypeName(blueprint.Archetype));
				Increment(paints, blueprint.Paint.Name);
				garageHouses += blueprint.GroundModules.Any(m => m.Kind == GroundModuleKind.Garage) ? 1 : 0;
				beltCourses += blueprint.HasBeltCourse ? 1 : 0;
				pairedWindows += blueprint.HasPairedWindows ? 1 : 0;
				smallCornices += blueprint.CornicePiece == PieceId.DentilSmall ? 1 : 0;
				Add(sums, "mainFloor", blueprint.MainFloor);
				Add(sums, "roofLine", blueprint.RoofLine);
				Add(sums, "top", blueprint.Top);
				Add(sums, "bottom", blueprint.Bottom);
				Add(sums, "parapet", blueprint.Parapet);
				Add(sums, "upper", blueprint.UpperStoreys);
				Add(sums, "variant", blueprint.VariantIndex);
				Add(sums, "downhillSign", blueprint.DownhillSign);
				Add(sums, "corniceScale", blueprint.CorniceScale);
				foreach (FacadeColumn column in blueprint.Columns)
				{
					Add(sums, "columnX", column.X);
				}

				foreach (GroundModule module in blueprint.GroundModules)
				{
					Add(sums, "groundBase", module.Base);
					Add(sums, "groundTop", module.Top);
				}

				foreach (PiecePlacement piece in blueprint.Pieces)
				{
					Increment(pieces, PrototypeNames.Name(piece.Piece));
					Increment(roles, PrototypeNames.Name(piece.Role));
					Add(sums, "pieceX", piece.X);
					Add(sums, "pieceY", piece.Y);
					Add(sums, "pieceZ", piece.Z);
					Add(sums, "pieceYaw", piece.Yaw);
					Add(sums, "pieceScaleX", piece.ScaleX);
					Add(sums, "pieceScaleY", piece.ScaleY);
					Add(sums, "pieceScaleZ", piece.ScaleZ);
				}

				foreach (BoxCollider collider in blueprint.Colliders)
				{
					Increment(colliders, PrototypeNames.Name(collider.Kind));
					Add(sums, "colliderCenterX", collider.CenterX);
					Add(sums, "colliderCenterY", collider.CenterY);
					Add(sums, "colliderCenterZ", collider.CenterZ);
					Add(sums, "colliderSizeX", collider.SizeX);
					Add(sums, "colliderSizeY", collider.SizeY);
					Add(sums, "colliderSizeZ", collider.SizeZ);
				}
			}

			var check = new Comparer($"{lotName} aggregates", 0.0);
			check.Counts("archetypes", expected.GetProperty("archetypes"), archetypes);
			check.Counts("paints", expected.GetProperty("paints"), paints);
			check.Counts("pieces", expected.GetProperty("pieces"), pieces);
			check.Counts("roles", expected.GetProperty("roles"), roles);
			check.Counts("colliders", expected.GetProperty("colliders"), colliders);
			check.Equal("garageHouses", expected.GetProperty("garageHouses").GetInt32(), garageHouses);
			check.Equal("beltCourses", expected.GetProperty("beltCourses").GetInt32(), beltCourses);
			check.Equal("pairedWindows", expected.GetProperty("pairedWindows").GetInt32(), pairedWindows);
			check.Equal("smallCornices", expected.GetProperty("smallCornices").GetInt32(), smallCornices);
			foreach (JsonProperty sum in expected.GetProperty("sums").EnumerateObject())
			{
				double actual = sums.TryGetValue(sum.Name, out double value) ? value : 0.0;
				// Same values summed in the same order; 1e-9 relative allows for a
				// last-bit difference in Math.Tan between V8 and the C runtime.
				check.Relative("sums." + sum.Name, sum.Value.GetDouble(), actual, 1e-9);
			}

			check.AssertNoMismatches();
		}

		internal static TheoryData<string> TheoryRows(IEnumerable<string> values)
		{
			var data = new TheoryData<string>();
			foreach (string value in values)
			{
				data.Add(value);
			}

			return data;
		}

		private static int IndexOfPaint(PaintScheme paint)
		{
			for (int i = 0; i < _style.PaintSchemes.Count; i++)
			{
				if (ReferenceEquals(_style.PaintSchemes[i], paint))
				{
					return i;
				}
			}

			return -1;
		}

		private static string ArchetypeName(HouseArchetype archetype)
		{
			return archetype switch
			{
				HouseArchetype.RowHouse => "rowHouse",
				HouseArchetype.TwoBayFlats => "twoBayFlats",
				HouseArchetype.Apartment => "apartment",
				_ => throw new ArgumentOutOfRangeException(nameof(archetype), archetype, null),
			};
		}

		private static void Increment(Dictionary<string, int> counts, string key)
		{
			counts.TryGetValue(key, out int count);
			counts[key] = count + 1;
		}

		private static void Add(Dictionary<string, double> sums, string key, double value)
		{
			sums.TryGetValue(key, out double sum);
			sums[key] = sum + value;
		}

		/// <summary>Collects mismatches so that one failure reports all of them.</summary>
		private sealed class Comparer
		{
			private const int MaxReported = 25;

			private readonly string _context;
			private readonly double _tolerance;
			private readonly List<string> _mismatches = new();

			public Comparer(string context, double tolerance)
			{
				_context = context;
				_tolerance = tolerance;
			}

			public void Equal<T>(string label, T expected, T actual)
			{
				if (!EqualityComparer<T>.Default.Equals(expected, actual))
				{
					_mismatches.Add($"{label}: expected {expected}, got {actual}");
				}
			}

			public void Near(string label, double expected, double actual)
			{
				if (!(Math.Abs(expected - actual) <= _tolerance))
				{
					_mismatches.Add($"{label}: expected {expected:R}, got {actual:R}");
				}
			}

			public void Relative(string label, double expected, double actual, double relative)
			{
				if (!(Math.Abs(expected - actual) <= (relative * Math.Max(1.0, Math.Abs(expected)))))
				{
					_mismatches.Add($"{label}: expected {expected:R}, got {actual:R}");
				}
			}

			public void Counts(string label, JsonElement expected, Dictionary<string, int> actual)
			{
				var keys = new HashSet<string>(actual.Keys);
				foreach (JsonProperty entry in expected.EnumerateObject())
				{
					keys.Add(entry.Name);
				}

				foreach (string key in keys.OrderBy(k => k, StringComparer.Ordinal))
				{
					int want = expected.TryGetProperty(key, out JsonElement value) ? value.GetInt32() : 0;
					int got = actual.TryGetValue(key, out int count) ? count : 0;
					Equal($"{label}.{key}", want, got);
				}
			}

			public void List<T>(string label, JsonElement expected, IReadOnlyList<T> actual, Action<string, JsonElement, T> compareItem)
			{
				int expectedCount = expected.GetArrayLength();
				Equal(label + ".count", expectedCount, actual.Count);
				int count = Math.Min(expectedCount, actual.Count);
				for (int i = 0; i < count; i++)
				{
					compareItem($"{label}[{i}]", expected[i], actual[i]);
				}
			}

			public void AssertNoMismatches()
			{
				if (_mismatches.Count > 0)
				{
					string shown = string.Join(Environment.NewLine, _mismatches.Take(MaxReported));
					Assert.Fail($"{_context}: {_mismatches.Count} mismatches{Environment.NewLine}{shown}");
				}
			}
		}
	}
}

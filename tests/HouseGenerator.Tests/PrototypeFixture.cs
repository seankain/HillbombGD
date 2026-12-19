using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;

namespace HillBomb3d.Buildings.Generation.Tests
{
	/// <summary>A lot type from the fixture; <see cref="Set"/> is "check" for the design document's eight lot types.</summary>
	internal sealed record FixtureLot(string Name, string Set, LotSpec Spec);

	/// <summary>One exported blueprint; <see cref="Data"/> holds the prototype's values.</summary>
	internal sealed record FixtureCase(string Name, FixtureLot Lot, uint Seed, JsonElement Data);

	/// <summary>
	/// Reference values exported from the prototype by
	/// <c>tools/house-grammar-prototype/export_fixtures.mjs</c>
	/// (<c>Fixtures/prototype-blueprints.json</c>).
	/// </summary>
	internal sealed class PrototypeFixture
	{
		private const string FileName = "prototype-blueprints.json";

		private static readonly Lazy<PrototypeFixture> _instance = new(Load);

		private PrototypeFixture(JsonDocument document)
		{
			Root = document.RootElement;
			Decimals = Root.GetProperty("decimals").GetInt32();
			Lots = Root.GetProperty("lots").EnumerateArray().Select(ParseLot).ToList();
			var counters = new Dictionary<string, int>();
			Cases = Root.GetProperty("cases").EnumerateArray().Select(c =>
			{
				FixtureLot lot = FindLot(c.GetProperty("lot").GetString());
				counters.TryGetValue(lot.Name, out int index);
				counters[lot.Name] = index + 1;
				uint seed = c.GetProperty("seed").GetUInt32();
				return new FixtureCase($"{lot.Name}#{index}", lot, seed, c);
			}).ToList();
			Aggregates = Root.GetProperty("aggregates").EnumerateArray().ToDictionary(a => a.GetProperty("lot").GetString());
			AggregateSeedBase = Root.GetProperty("aggregateSeeds").GetProperty("base").GetUInt32();
			AggregateSeedCount = Root.GetProperty("aggregateSeeds").GetProperty("count").GetInt32();
		}

		public static PrototypeFixture Instance => _instance.Value;

		public JsonElement Root { get; }

		/// <summary>Decimals the case values were rounded to.</summary>
		public int Decimals { get; }

		public IReadOnlyList<FixtureLot> Lots { get; }

		public IReadOnlyList<FixtureCase> Cases { get; }

		public IReadOnlyDictionary<string, JsonElement> Aggregates { get; }

		public uint AggregateSeedBase { get; }

		public int AggregateSeedCount { get; }

		public FixtureLot FindLot(string name)
		{
			return Lots.FirstOrDefault(l => l.Name == name) ?? throw new KeyNotFoundException($"Lot '{name}' is not in the fixture.");
		}

		public FixtureCase FindCase(string name)
		{
			return Cases.FirstOrDefault(c => c.Name == name) ?? throw new KeyNotFoundException($"Case '{name}' is not in the fixture.");
		}

		private static PrototypeFixture Load()
		{
			string path = Path.Combine(AppContext.BaseDirectory, "Fixtures", FileName);
			using FileStream stream = File.OpenRead(path);
			return new PrototypeFixture(JsonDocument.Parse(stream));
		}

		private static FixtureLot ParseLot(JsonElement lot)
		{
			ArchetypeMask archetypes = ArchetypeMask.All;
			JsonElement names = lot.GetProperty("archetypes");
			if (names.ValueKind == JsonValueKind.Array)
			{
				archetypes = ArchetypeMask.None;
				foreach (JsonElement name in names.EnumerateArray())
				{
					archetypes |= PrototypeNames.Archetype(name.GetString()).ToMask();
				}
			}

			var spec = new LotSpec(
				lot.GetProperty("width").GetDouble(),
				lot.GetProperty("depth").GetDouble(),
				lot.GetProperty("gradeDeg").GetDouble(),
				archetypes,
				lot.GetProperty("allowGarage").GetBoolean());
			return new FixtureLot(lot.GetProperty("name").GetString(), lot.GetProperty("set").GetString(), spec);
		}
	}

	/// <summary>Maps the prototype's string ids to the C# enums.</summary>
	internal static class PrototypeNames
	{
		public static HouseArchetype Archetype(string name)
		{
			return name switch
			{
				"rowHouse" => HouseArchetype.RowHouse,
				"twoBayFlats" => HouseArchetype.TwoBayFlats,
				"apartment" => HouseArchetype.Apartment,
				_ => throw new ArgumentOutOfRangeException(nameof(name), name, null),
			};
		}

		public static PieceId Piece(string name)
		{
			return name switch
			{
				"cube" => PieceId.Cube,
				"bay" => PieceId.Bay,
				"window" => PieceId.Window,
				"door" => PieceId.Door,
				"garage" => PieceId.Garage,
				"dentil" => PieceId.Dentil,
				"dentil_small" => PieceId.DentilSmall,
				"fireescape" => PieceId.FireEscape,
				"fireescape_top" => PieceId.FireEscapeTop,
				_ => throw new ArgumentOutOfRangeException(nameof(name), name, null),
			};
		}

		public static string Name(PieceId piece)
		{
			return piece switch
			{
				PieceId.Cube => "cube",
				PieceId.Bay => "bay",
				PieceId.Window => "window",
				PieceId.Door => "door",
				PieceId.Garage => "garage",
				PieceId.Dentil => "dentil",
				PieceId.DentilSmall => "dentil_small",
				PieceId.FireEscape => "fireescape",
				PieceId.FireEscapeTop => "fireescape_top",
				_ => throw new ArgumentOutOfRangeException(nameof(piece), piece, null),
			};
		}

		public static PieceRole Role(string name)
		{
			return name switch
			{
				"massing" => PieceRole.Massing,
				"parapet" => PieceRole.Parapet,
				"detail" => PieceRole.Detail,
				_ => throw new ArgumentOutOfRangeException(nameof(name), name, null),
			};
		}

		public static string Name(PieceRole role)
		{
			return role switch
			{
				PieceRole.Massing => "massing",
				PieceRole.Parapet => "parapet",
				PieceRole.Detail => "detail",
				_ => throw new ArgumentOutOfRangeException(nameof(role), role, null),
			};
		}

		public static ColliderKind Collider(string name)
		{
			return name switch
			{
				"massing" => ColliderKind.Massing,
				"stoop" => ColliderKind.Stoop,
				"bay" => ColliderKind.BayStack,
				_ => throw new ArgumentOutOfRangeException(nameof(name), name, null),
			};
		}

		public static string Name(ColliderKind kind)
		{
			return kind switch
			{
				ColliderKind.Massing => "massing",
				ColliderKind.Stoop => "stoop",
				ColliderKind.BayStack => "bay",
				_ => throw new ArgumentOutOfRangeException(nameof(kind), kind, null),
			};
		}

		public static ColumnKind Column(string name)
		{
			return name switch
			{
				"bay" => ColumnKind.Bay,
				"entry" => ColumnKind.Entry,
				"fire" => ColumnKind.Fire,
				_ => throw new ArgumentOutOfRangeException(nameof(name), name, null),
			};
		}

		public static GroundModuleKind Ground(string name)
		{
			return name switch
			{
				"basement" => GroundModuleKind.Basement,
				"garage" => GroundModuleKind.Garage,
				"entry" => GroundModuleKind.Entry,
				_ => throw new ArgumentOutOfRangeException(nameof(name), name, null),
			};
		}
	}
}

using System;
using System.Collections.Generic;

namespace HillBomb3d.Buildings.Generation
{
	/// <summary>Cell of the 8 × 8 house palette, as (column, row) = floor(UV · 8).</summary>
	public readonly struct PaletteCell : IEquatable<PaletteCell>
	{
		public const int GridSize = 8;

		public PaletteCell(int column, int row)
		{
			Column = column;
			Row = row;
		}

		public int Column { get; }

		public int Row { get; }

		/// <summary>Row-major index in [0, 64).</summary>
		public int Index => (Row * GridSize) + Column;

		public bool IsValid => (Column >= 0) && (Column < GridSize) && (Row >= 0) && (Row < GridSize);

		public bool Equals(PaletteCell other) => (Column == other.Column) && (Row == other.Row);

		public override bool Equals(object obj) => (obj is PaletteCell other) && Equals(other);

		public override int GetHashCode() => Index;

		public override string ToString() => $"({Column},{Row})";

		public static bool operator ==(PaletteCell left, PaletteCell right) => left.Equals(right);

		public static bool operator !=(PaletteCell left, PaletteCell right) => !left.Equals(right);
	}

	/// <summary>Body and trim palette cells of a house, with a selection weight.</summary>
	public sealed class PaintScheme
	{
		public string Name { get; init; } = string.Empty;

		/// <summary>Replaces cell (3,4), the wall colour of the pieces.</summary>
		public PaletteCell Body { get; init; }

		/// <summary>Replaces cell (0,0), the trim colour of the pieces.</summary>
		public PaletteCell Trim { get; init; }

		public double Weight { get; init; } = 1.0;
	}

	/// <summary>Facade variants and parameter ranges of one archetype.</summary>
	public sealed class ArchetypeStyle
	{
		public HouseArchetype Archetype { get; init; }

		/// <summary>Widest lot this archetype is drawn for (m).</summary>
		public double MaxWidth { get; init; }

		public int MinUpperStoreys { get; init; }

		public int MaxUpperStoreys { get; init; }

		/// <summary>Column sequences, each listed from the downhill end of the lot.</summary>
		public IReadOnlyList<IReadOnlyList<ColumnKind>> Variants { get; init; } = Array.Empty<IReadOnlyList<ColumnKind>>();

		/// <summary>Chance that an eligible bay column gets a garage.</summary>
		public double GarageChance { get; init; }

		public double MinParapet { get; init; }

		public double MaxParapet { get; init; }

		public double Weight { get; init; } = 1.0;
	}

	/// <summary>
	/// Grammar parameters as plain data. <see cref="CreateDefault"/> returns the
	/// values of the prototype (<c>tools/house-grammar-prototype/grammar.js</c>).
	/// Archetype and paint scheme order matters: weighted draws walk the lists in order.
	/// </summary>
	public sealed class HouseStyle
	{
		public IReadOnlyList<ArchetypeStyle> Archetypes { get; init; } = Array.Empty<ArchetypeStyle>();

		/// <summary>Minimum width of a bay column (m).</summary>
		public double BayColumnWidth { get; init; } = HouseModules.BayWidth;

		/// <summary>Minimum width of an entry column (m).</summary>
		public double EntryColumnWidth { get; init; } = HouseModules.DoorWidth + 0.4;

		/// <summary>Minimum width of a fire escape column (m).</summary>
		public double FireColumnWidth { get; init; } = HouseModules.FireEscapeWidth + 0.3;

		/// <summary>Range of the random shares that split the slack width into piers.</summary>
		public double MinPierShare { get; init; } = 0.6;

		public double MaxPierShare { get; init; } = 1.4;

		public double NoParapetChance { get; init; } = 0.25;

		/// <summary>Chance of dentil_molding_small instead of dentil_molding for the cornice.</summary>
		public double SmallDentilChance { get; init; } = 0.3;

		public double BeltCourseChance { get; init; } = 0.5;

		/// <summary>Chance of window pairs in entry columns that are wide enough.</summary>
		public double PairedWindowsChance { get; init; } = 0.5;

		/// <summary>Vertical cornice scales, drawn uniformly.</summary>
		public IReadOnlyList<double> CorniceScales { get; init; } = new[] { 1.0, 1.5, 2.0 };

		public IReadOnlyList<PaintScheme> PaintSchemes { get; init; } = Array.Empty<PaintScheme>();

		public static HouseStyle CreateDefault()
		{
			return new HouseStyle
			{
				Archetypes = new[]
				{
					new ArchetypeStyle
					{
						Archetype = HouseArchetype.RowHouse,
						MaxWidth = 9.5,
						MinUpperStoreys = 2,
						MaxUpperStoreys = 3,
						Variants = new[]
						{
							Columns(ColumnKind.Bay, ColumnKind.Entry),
						},
						GarageChance = 0.75,
						MinParapet = 0.0,
						MaxParapet = 1.2,
						Weight = 6,
					},
					new ArchetypeStyle
					{
						Archetype = HouseArchetype.TwoBayFlats,
						MaxWidth = 13.0,
						MinUpperStoreys = 2,
						MaxUpperStoreys = 3,
						Variants = new[]
						{
							Columns(ColumnKind.Bay, ColumnKind.Entry, ColumnKind.Bay),
							Columns(ColumnKind.Bay, ColumnKind.Bay, ColumnKind.Entry),
						},
						GarageChance = 0.6,
						MinParapet = 0.3,
						MaxParapet = 1.2,
						Weight = 3,
					},
					new ArchetypeStyle
					{
						Archetype = HouseArchetype.Apartment,
						MaxWidth = 20.0,
						MinUpperStoreys = 3,
						MaxUpperStoreys = 4,
						Variants = new[]
						{
							Columns(ColumnKind.Bay, ColumnKind.Fire, ColumnKind.Entry, ColumnKind.Bay),
							Columns(ColumnKind.Bay, ColumnKind.Fire, ColumnKind.Entry, ColumnKind.Fire, ColumnKind.Bay),
						},
						GarageChance = 0.0,
						MinParapet = 0.6,
						MaxParapet = 1.5,
						Weight = 2,
					},
				},
				PaintSchemes = new[]
				{
					Paint("cream", 4, 3, 0, 0, 3),
					Paint("sand", 2, 4, 0, 0, 2),
					Paint("peach", 1, 4, 0, 0, 2),
					Paint("butter", 4, 2, 0, 0, 2),
					Paint("sky", 0, 1, 0, 0, 2),
					Paint("sage", 4, 1, 0, 0, 2),
					Paint("mist", 0, 7, 0, 0, 2),
					Paint("grey", 2, 0, 0, 0, 2),
					Paint("lilac", 4, 5, 0, 0, 1),
					Paint("rose", 0, 2, 0, 0, 1),
					Paint("slate", 2, 7, 0, 0, 1),
					Paint("navy", 3, 1, 0, 0, 1),
					Paint("brick", 2, 2, 1, 0, 1),
					Paint("white", 0, 0, 3, 0, 1),
				},
			};
		}

		public double ColumnWidth(ColumnKind kind)
		{
			return kind switch
			{
				ColumnKind.Bay => BayColumnWidth,
				ColumnKind.Entry => EntryColumnWidth,
				ColumnKind.Fire => FireColumnWidth,
				_ => throw new ArgumentOutOfRangeException(nameof(kind), kind, null),
			};
		}

		/// <summary>
		/// Reads a facade variant written as column names separated by commas or white space, for
		/// example "Bay, Entry"; the names are those of <see cref="ColumnKind"/>, in any letter case.
		/// </summary>
		/// <exception cref="ArgumentException">The text names no column, or an unknown one.</exception>
		public static IReadOnlyList<ColumnKind> ParseColumns(string text)
		{
			string[] names = (text ?? string.Empty).Split(new[] { ',', ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
			if (names.Length == 0)
			{
				throw new ArgumentException("A facade variant needs at least one column.");
			}

			var columns = new ColumnKind[names.Length];
			for (int i = 0; i < names.Length; i++)
			{
				columns[i] = ParseColumn(names[i]);
			}

			return columns;
		}

		/// <summary>Writes a facade variant in the form <see cref="ParseColumns"/> reads, for example "Bay, Entry".</summary>
		public static string FormatColumns(IReadOnlyList<ColumnKind> columns)
		{
			ArgumentNullException.ThrowIfNull(columns);
			return string.Join(", ", columns);
		}

		/// <summary>Sum of the column minimum widths, added from the first column.</summary>
		public double VariantMinWidth(IReadOnlyList<ColumnKind> columns)
		{
			double sum = 0.0;
			for (int i = 0; i < columns.Count; i++)
			{
				sum += ColumnWidth(columns[i]);
			}

			return sum;
		}

		/// <summary>Throws <see cref="ArgumentException"/> when the data cannot drive the generator.</summary>
		public void Validate()
		{
			if ((Archetypes == null) || (Archetypes.Count == 0))
			{
				throw new ArgumentException("At least one archetype is required.");
			}

			for (int i = 0; i < Archetypes.Count; i++)
			{
				ValidateArchetype(Archetypes[i], i);
			}

			RequirePositive(BayColumnWidth, nameof(BayColumnWidth));
			RequirePositive(EntryColumnWidth, nameof(EntryColumnWidth));
			RequirePositive(FireColumnWidth, nameof(FireColumnWidth));
			RequirePositive(MinPierShare, nameof(MinPierShare));
			if (!(MaxPierShare >= MinPierShare) || double.IsInfinity(MaxPierShare))
			{
				throw new ArgumentException($"{nameof(MaxPierShare)} must be finite and at least {nameof(MinPierShare)}.");
			}

			RequireProbability(NoParapetChance, nameof(NoParapetChance));
			RequireProbability(SmallDentilChance, nameof(SmallDentilChance));
			RequireProbability(BeltCourseChance, nameof(BeltCourseChance));
			RequireProbability(PairedWindowsChance, nameof(PairedWindowsChance));

			if ((CorniceScales == null) || (CorniceScales.Count == 0))
			{
				throw new ArgumentException("At least one cornice scale is required.");
			}

			for (int i = 0; i < CorniceScales.Count; i++)
			{
				RequirePositive(CorniceScales[i], $"{nameof(CorniceScales)}[{i}]");
			}

			if ((PaintSchemes == null) || (PaintSchemes.Count == 0))
			{
				throw new ArgumentException("At least one paint scheme is required.");
			}

			double paintWeight = 0.0;
			for (int i = 0; i < PaintSchemes.Count; i++)
			{
				PaintScheme paint = PaintSchemes[i] ?? throw new ArgumentException($"Paint scheme {i} is null.");
				if (!paint.Body.IsValid || !paint.Trim.IsValid)
				{
					throw new ArgumentException($"Paint scheme '{paint.Name}' has a cell outside the {PaletteCell.GridSize} × {PaletteCell.GridSize} palette.");
				}

				RequireWeight(paint.Weight, $"paint scheme '{paint.Name}'");
				paintWeight += paint.Weight;
			}

			if (!(paintWeight > 0.0))
			{
				throw new ArgumentException("Paint scheme weights must not all be zero.");
			}
		}

		private static IReadOnlyList<ColumnKind> Columns(params ColumnKind[] columns)
		{
			return columns;
		}

		// Compares names only: Enum.TryParse would also accept numbers and comma-separated lists.
		private static ColumnKind ParseColumn(string name)
		{
			foreach (ColumnKind kind in Enum.GetValues<ColumnKind>())
			{
				if (string.Equals(name, kind.ToString(), StringComparison.OrdinalIgnoreCase))
				{
					return kind;
				}
			}

			throw new ArgumentException($"Unknown column \"{name}\"; use {string.Join(", ", Enum.GetNames<ColumnKind>())}.");
		}

		private static PaintScheme Paint(string name, int bodyColumn, int bodyRow, int trimColumn, int trimRow, double weight)
		{
			return new PaintScheme
			{
				Name = name,
				Body = new PaletteCell(bodyColumn, bodyRow),
				Trim = new PaletteCell(trimColumn, trimRow),
				Weight = weight,
			};
		}

		private static void ValidateArchetype(ArchetypeStyle archetype, int index)
		{
			if (archetype == null)
			{
				throw new ArgumentException($"Archetype {index} is null.");
			}

			string name = archetype.Archetype.ToString();
			RequirePositive(archetype.MaxWidth, $"{name} {nameof(ArchetypeStyle.MaxWidth)}");
			if ((archetype.MinUpperStoreys < 1) || (archetype.MaxUpperStoreys < archetype.MinUpperStoreys))
			{
				throw new ArgumentException($"{name}: upper storeys must satisfy 1 <= min <= max.");
			}

			if ((archetype.Variants == null) || (archetype.Variants.Count == 0))
			{
				throw new ArgumentException($"{name}: at least one facade variant is required.");
			}

			for (int v = 0; v < archetype.Variants.Count; v++)
			{
				if ((archetype.Variants[v] == null) || (archetype.Variants[v].Count == 0))
				{
					throw new ArgumentException($"{name}: facade variant {v} has no columns.");
				}
			}

			RequireProbability(archetype.GarageChance, $"{name} {nameof(ArchetypeStyle.GarageChance)}");
			if (!(archetype.MinParapet >= 0.0) || !(archetype.MaxParapet >= archetype.MinParapet) || double.IsInfinity(archetype.MaxParapet))
			{
				throw new ArgumentException($"{name}: parapet heights must satisfy 0 <= min <= max.");
			}

			RequireWeight(archetype.Weight, name);
		}

		private static void RequirePositive(double value, string name)
		{
			if (!(value > 0.0) || double.IsInfinity(value))
			{
				throw new ArgumentException($"{name} must be positive and finite.");
			}
		}

		private static void RequireProbability(double value, string name)
		{
			if (!(value >= 0.0) || !(value <= 1.0))
			{
				throw new ArgumentException($"{name} must be in [0, 1].");
			}
		}

		private static void RequireWeight(double value, string name)
		{
			if (!(value >= 0.0) || double.IsInfinity(value))
			{
				throw new ArgumentException($"Weight of {name} must be finite and not negative.");
			}
		}
	}
}

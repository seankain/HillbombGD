using System;

namespace HillBomb3d.Buildings.Generation
{
	/// <summary>Catalog pieces a blueprint places. Prototype ids in brackets.</summary>
	public enum PieceId
	{
		/// <summary>default_cube scaled into massing tiles and parapets [cube].</summary>
		Cube,

		/// <summary>single_bay, one storey [bay].</summary>
		Bay,

		/// <summary>window_1, sash and glass [window].</summary>
		Window,

		/// <summary>door1 with stoop [door].</summary>
		Door,

		/// <summary>Garage-col [garage].</summary>
		Garage,

		/// <summary>dentil_molding segment [dentil].</summary>
		Dentil,

		/// <summary>dentil_molding_small segment [dentil_small].</summary>
		DentilSmall,

		/// <summary>fireescape, upper storeys [fireescape].</summary>
		FireEscape,

		/// <summary>fireescape_top, first upper storey [fireescape_top].</summary>
		FireEscapeTop,
	}

	/// <summary>What a placed piece is for.</summary>
	public enum PieceRole
	{
		/// <summary>Bays, windows, doors, garages, moldings, fire escapes.</summary>
		Detail,

		/// <summary>Facade massing tile (a scaled cube from the facade plane back to the lot depth).</summary>
		Massing,

		/// <summary>Parapet cube above the roof line.</summary>
		Parapet,
	}

	/// <summary>Facade column types of a facade variant.</summary>
	public enum ColumnKind
	{
		Bay,
		Entry,
		Fire,
	}

	/// <summary>Ground storey module of a column.</summary>
	public enum GroundModuleKind
	{
		Basement,
		Garage,
		Entry,
	}

	/// <summary>Collision box types of a blueprint.</summary>
	public enum ColliderKind
	{
		/// <summary>The whole massing, one per house.</summary>
		Massing,

		/// <summary>Entry stoop, one per entry column.</summary>
		Stoop,

		/// <summary>Bay stack from the main floor to the roof line, one per bay column.</summary>
		BayStack,
	}

	public enum HouseArchetype
	{
		RowHouse,
		TwoBayFlats,
		Apartment,
	}

	/// <summary>Set of allowed archetypes; bit i is <see cref="HouseArchetype"/> value i.</summary>
	[Flags]
	public enum ArchetypeMask
	{
		None = 0,
		RowHouse = 1 << (int)HouseArchetype.RowHouse,
		TwoBayFlats = 1 << (int)HouseArchetype.TwoBayFlats,
		Apartment = 1 << (int)HouseArchetype.Apartment,
		All = RowHouse | TwoBayFlats | Apartment,
	}

	public static class ArchetypeMaskExtensions
	{
		public static ArchetypeMask ToMask(this HouseArchetype archetype)
		{
			return (ArchetypeMask)(1 << (int)archetype);
		}

		public static bool Allows(this ArchetypeMask mask, HouseArchetype archetype)
		{
			return (mask & archetype.ToMask()) != 0;
		}
	}
}

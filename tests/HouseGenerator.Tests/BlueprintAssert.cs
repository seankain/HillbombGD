using System.Collections.Generic;

namespace HillBomb3d.Buildings.Generation.Tests
{
	internal static class BlueprintAssert
	{
		/// <summary>True when both blueprints hold exactly the same values.</summary>
		public static bool Same(HouseBlueprint a, HouseBlueprint b)
		{
			return (a.Seed == b.Seed)
				&& (a.Archetype == b.Archetype)
				&& (a.VariantIndex == b.VariantIndex)
				&& (a.DownhillSign == b.DownhillSign)
				&& (a.UpperStoreys == b.UpperStoreys)
				&& a.Parapet.Equals(b.Parapet)
				&& a.Depth.Equals(b.Depth)
				&& (a.PaintSchemeIndex == b.PaintSchemeIndex)
				&& ReferenceEquals(a.Paint, b.Paint)
				&& a.CorniceScale.Equals(b.CorniceScale)
				&& (a.CornicePiece == b.CornicePiece)
				&& (a.HasBeltCourse == b.HasBeltCourse)
				&& (a.HasPairedWindows == b.HasPairedWindows)
				&& a.MainFloor.Equals(b.MainFloor)
				&& a.RoofLine.Equals(b.RoofLine)
				&& a.Top.Equals(b.Top)
				&& a.Bottom.Equals(b.Bottom)
				&& SameItems(a.Columns, b.Columns)
				&& SameItems(a.GroundModules, b.GroundModules)
				&& SameItems(a.Openings, b.Openings)
				&& SameItems(a.Pieces, b.Pieces)
				&& SameItems(a.Colliders, b.Colliders);
		}

		private static bool SameItems<T>(IReadOnlyList<T> a, IReadOnlyList<T> b)
			where T : struct
		{
			if (a.Count != b.Count)
			{
				return false;
			}

			for (int i = 0; i < a.Count; i++)
			{
				// Default struct equality compares every field with Equals.
				if (!a[i].Equals(b[i]))
				{
					return false;
				}
			}

			return true;
		}
	}
}

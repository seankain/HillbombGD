using System;

namespace HillBomb3d.Buildings.Generation
{
	/// <summary>
	/// Per-instance paint data of the paint shader (<c>assets/materials/house_paint.gdshader</c>).
	/// The shader reads the body cell from <c>INSTANCE_CUSTOM.x</c> and the trim cell from
	/// <c>INSTANCE_CUSTOM.y</c>. A cell index i is stored as (i + 0.5) / 64 and decoded as
	/// floor(value · 64), which stays exact when the renderer stores the value as a half float
	/// or as a 16-bit normalized integer.
	/// </summary>
	public static class HousePaint
	{
		/// <summary>Number of palette cells.</summary>
		public const int CellCount = PaletteCell.GridSize * PaletteCell.GridSize;

		/// <summary>Encodes a palette cell for one <c>INSTANCE_CUSTOM</c> component.</summary>
		/// <exception cref="ArgumentOutOfRangeException">The cell lies outside the palette.</exception>
		public static float EncodeCell(PaletteCell cell)
		{
			if (!cell.IsValid)
			{
				throw new ArgumentOutOfRangeException(nameof(cell), cell, "Cell lies outside the 8 × 8 palette.");
			}

			return (cell.Index + 0.5f) / CellCount;
		}

		/// <summary>Decodes a component as the shader does: floor(value · 64).</summary>
		public static int DecodeCell(float value) => (int)MathF.Floor(value * CellCount);
	}
}

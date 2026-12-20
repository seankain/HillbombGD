using System;
using Xunit;

namespace HillBomb3d.Buildings.Generation.Tests
{
	public class HousePaintTests
	{
		public static TheoryData<int> CellIndices()
		{
			TheoryData<int> data = new();
			for (int i = 0; i < HousePaint.CellCount; i++)
			{
				data.Add(i);
			}

			return data;
		}

		[Theory]
		[MemberData(nameof(CellIndices))]
		public void EncodedCellsDecodeExactly(int index)
		{
			PaletteCell cell = new(index % PaletteCell.GridSize, index / PaletteCell.GridSize);
			float encoded = HousePaint.EncodeCell(cell);

			Assert.Equal(index, HousePaint.DecodeCell(encoded));
			Assert.InRange(encoded, 0f, 1f);
		}

		[Theory]
		[MemberData(nameof(CellIndices))]
		public void EncodedCellsSurviveHalfFloatStorage(int index)
		{
			PaletteCell cell = new(index % PaletteCell.GridSize, index / PaletteCell.GridSize);
			float stored = (float)(Half)HousePaint.EncodeCell(cell);

			Assert.Equal(index, HousePaint.DecodeCell(stored));
		}

		[Theory]
		[MemberData(nameof(CellIndices))]
		public void EncodedCellsSurviveUnorm16Storage(int index)
		{
			PaletteCell cell = new(index % PaletteCell.GridSize, index / PaletteCell.GridSize);
			float encoded = HousePaint.EncodeCell(cell);
			float stored = MathF.Round(encoded * ushort.MaxValue) / ushort.MaxValue;

			Assert.Equal(index, HousePaint.DecodeCell(stored));
		}

		[Fact]
		public void DefaultSchemeCellsEncodeToTheDocumentedValues()
		{
			// Body cell (3,4) has index 35, trim cell (0,0) index 0.
			Assert.Equal(35.5f / 64f, HousePaint.EncodeCell(new PaletteCell(3, 4)));
			Assert.Equal(0.5f / 64f, HousePaint.EncodeCell(new PaletteCell(0, 0)));
		}

		[Theory]
		[InlineData(-1, 0)]
		[InlineData(8, 0)]
		[InlineData(0, -1)]
		[InlineData(0, 8)]
		public void CellsOutsideThePaletteAreRejected(int column, int row)
		{
			Assert.Throws<ArgumentOutOfRangeException>(() => HousePaint.EncodeCell(new PaletteCell(column, row)));
		}

		[Fact]
		public void EveryDefaultPaintSchemeEncodes()
		{
			foreach (PaintScheme scheme in HouseStyle.CreateDefault().PaintSchemes)
			{
				Assert.Equal(scheme.Body.Index, HousePaint.DecodeCell(HousePaint.EncodeCell(scheme.Body)));
				Assert.Equal(scheme.Trim.Index, HousePaint.DecodeCell(HousePaint.EncodeCell(scheme.Trim)));
			}
		}
	}
}

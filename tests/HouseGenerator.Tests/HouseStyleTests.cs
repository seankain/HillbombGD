using System;
using System.Collections.Generic;
using Xunit;

namespace HillBomb3d.Buildings.Generation.Tests
{
	public class HouseStyleTests
	{
		[Theory]
		[InlineData("Bay, Entry", new[] { ColumnKind.Bay, ColumnKind.Entry })]
		[InlineData("bay entry bay", new[] { ColumnKind.Bay, ColumnKind.Entry, ColumnKind.Bay })]
		[InlineData(" BAY,\tfire ,, Entry ", new[] { ColumnKind.Bay, ColumnKind.Fire, ColumnKind.Entry })]
		[InlineData("Fire", new[] { ColumnKind.Fire })]
		public void ParseColumnsReadsNames(string text, ColumnKind[] expected)
		{
			Assert.Equal(expected, HouseStyle.ParseColumns(text));
		}

		[Theory]
		[InlineData(null)]
		[InlineData("")]
		[InlineData(" , ")]
		[InlineData("Bay, Door")]
		[InlineData("1")]
		[InlineData("Bay|Entry")]
		public void ParseColumnsRejectsTextWithoutKnownColumns(string text)
		{
			Assert.Throws<ArgumentException>(() => HouseStyle.ParseColumns(text));
		}

		[Fact]
		public void ParseColumnsNamesTheUnknownColumn()
		{
			ArgumentException e = Assert.Throws<ArgumentException>(() => HouseStyle.ParseColumns("Bay, Door"));
			Assert.Contains("\"Door\"", e.Message);
		}

		[Fact]
		public void FormattedVariantsParseBack()
		{
			foreach (ArchetypeStyle archetype in HouseStyle.CreateDefault().Archetypes)
			{
				foreach (IReadOnlyList<ColumnKind> variant in archetype.Variants)
				{
					string text = HouseStyle.FormatColumns(variant);
					Assert.Equal(variant, HouseStyle.ParseColumns(text));
				}
			}

			Assert.Equal("Bay, Fire, Entry, Bay", HouseStyle.FormatColumns(new[] { ColumnKind.Bay, ColumnKind.Fire, ColumnKind.Entry, ColumnKind.Bay }));
		}
	}
}

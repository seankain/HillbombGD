using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using Xunit;

namespace HillBomb3d.Buildings.Generation.Tests
{
	public class HouseRandomTests
	{
		[Fact]
		public void FirstOutputsMatchDesignReference()
		{
			var random = new HouseRandom(42);
			uint[] actual = { random.NextUInt(), random.NextUInt(), random.NextUInt(), random.NextUInt() };

			Assert.Equal(new uint[] { 2837322924, 544945897, 479756282, 3500138142 }, actual);
		}

		[Fact]
		public void CombineMatchesDesignReference()
		{
			Assert.Equal(2120372186u, HouseHash.Combine(1, 2, 3));
		}

		[Fact]
		public void SequencesMatchPrototype()
		{
			foreach (JsonElement entry in PrototypeFixture.Instance.Root.GetProperty("random").EnumerateArray())
			{
				uint seed = entry.GetProperty("seed").GetUInt32();
				uint[] expected = entry.GetProperty("next").EnumerateArray().Select(v => v.GetUInt32()).ToArray();
				var random = new HouseRandom(seed);
				uint[] actual = expected.Select(_ => random.NextUInt()).ToArray();

				Assert.True(expected.SequenceEqual(actual), $"seed {seed}: expected {string.Join(", ", expected)}, got {string.Join(", ", actual)}");
			}
		}

		[Fact]
		public void HelpersMatchPrototype()
		{
			JsonElement root = PrototypeFixture.Instance.Root;
			JsonElement[] ops = root.GetProperty("helperOps").EnumerateArray().ToArray();
			foreach (JsonElement entry in root.GetProperty("helpers").EnumerateArray())
			{
				uint seed = entry.GetProperty("seed").GetUInt32();
				double[] expected = entry.GetProperty("results").EnumerateArray().Select(v => v.GetDouble()).ToArray();
				var random = new HouseRandom(seed);
				for (int i = 0; i < expected.Length; i++)
				{
					JsonElement op = ops[i % ops.Length];
					double actual = Apply(ref random, op);

					// Same operations in the same order: the values are bit-identical.
					Assert.True(expected[i] == actual, $"seed {seed}, call {i} ({op}): expected {expected[i]:R}, got {actual:R}");
				}
			}
		}

		[Fact]
		public void HashesMatchPrototype()
		{
			foreach (JsonElement entry in PrototypeFixture.Instance.Root.GetProperty("hashes").EnumerateArray())
			{
				uint[] values = entry.GetProperty("values").EnumerateArray().Select(v => v.GetUInt32()).ToArray();
				uint expected = entry.GetProperty("hash").GetUInt32();

				Assert.Equal(expected, HouseHash.Combine(values));
				switch (values.Length)
				{
					case 1:
						Assert.Equal(expected, HouseHash.Combine(values[0]));
						break;
					case 2:
						Assert.Equal(expected, HouseHash.Combine(values[0], values[1]));
						break;
					case 3:
						Assert.Equal(expected, HouseHash.Combine(values[0], values[1], values[2]));
						break;
					case 4:
						Assert.Equal(expected, HouseHash.Combine(values[0], values[1], values[2], values[3]));
						break;
				}
			}
		}

		[Fact]
		public void NegativeIntegersHashAsTheirTwosComplement()
		{
			// The prototype converts with v >>> 0; C# callers cast int exports to uint.
			Assert.Equal(HouseHash.Combine(uint.MaxValue), HouseHash.Combine(unchecked((uint)-1)));
		}

		[Fact]
		public void DrawsStayInRange()
		{
			var random = new HouseRandom(7);
			var seenInts = new HashSet<int>();
			for (int i = 0; i < 100_000; i++)
			{
				double unit = random.NextDouble();
				Assert.InRange(unit, 0.0, Math.BitDecrement(1.0));

				double range = random.Range(0.6, 1.4);
				Assert.InRange(range, 0.6, 1.4);
				Assert.True(range < 1.4);

				int value = random.RangeInt(3, 5);
				Assert.InRange(value, 3, 5);
				seenInts.Add(value);

				Assert.InRange(random.Index(7), 0, 6);
			}

			Assert.Equal(new[] { 3, 4, 5 }, seenInts.OrderBy(v => v));
		}

		[Fact]
		public void WeightedIndexNeverReturnsZeroWeights()
		{
			var random = new HouseRandom(11);
			double[] weights = { 0.0, 2.0, 0.0, 1.0, 0.0 };
			int[] counts = new int[weights.Length];
			for (int i = 0; i < 30_000; i++)
			{
				counts[random.WeightedIndex(weights)]++;
			}

			Assert.Equal(0, counts[0]);
			Assert.Equal(0, counts[2]);
			Assert.Equal(0, counts[4]);
			// Expected ratio 2:1; the bound is far outside sampling noise.
			Assert.InRange(counts[1] / (double)counts[3], 1.8, 2.2);
		}

		[Fact]
		public void InvalidArgumentsThrow()
		{
			var random = new HouseRandom(1);

			Assert.Throws<ArgumentOutOfRangeException>(() => random.Index(0));
			Assert.Throws<ArgumentException>(() => random.WeightedIndex(ReadOnlySpan<double>.Empty));
		}

		private static double Apply(ref HouseRandom random, JsonElement op)
		{
			string name = op[0].GetString();
			return name switch
			{
				"range" => random.Range(op[1].GetDouble(), op[2].GetDouble()),
				"int" => random.RangeInt(op[1].GetInt32(), op[2].GetInt32()),
				"chance" => random.Chance(op[1].GetDouble()) ? 1 : 0,
				"pick" => random.Index(op[1].GetInt32()),
				"weighted" => random.WeightedIndex(op[1].EnumerateArray().Select(w => w.GetDouble()).ToArray()),
				_ => throw new ArgumentOutOfRangeException(nameof(op), name, null),
			};
		}
	}
}

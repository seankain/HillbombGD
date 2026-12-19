using System;

namespace HillBomb3d.Buildings.Generation
{
	/// <summary>
	/// Integer hashing for house seeds. Bit-identical to <c>hash32</c> and
	/// <c>splitmix32</c> in <c>tools/house-grammar-prototype/grammar.js</c>.
	/// </summary>
	public static class HouseHash
	{
		/// <summary>Initial hash state and splitmix32 increment (golden ratio).</summary>
		public const uint GoldenRatio = 0x9e3779b9u;

		public static uint Combine(uint a)
		{
			return Mix(GoldenRatio, a);
		}

		public static uint Combine(uint a, uint b)
		{
			return Mix(Mix(GoldenRatio, a), b);
		}

		public static uint Combine(uint a, uint b, uint c)
		{
			return Mix(Mix(Mix(GoldenRatio, a), b), c);
		}

		public static uint Combine(uint a, uint b, uint c, uint d)
		{
			return Mix(Mix(Mix(Mix(GoldenRatio, a), b), c), d);
		}

		/// <summary>Mixes the values in order; an empty span returns <see cref="GoldenRatio"/>.</summary>
		public static uint Combine(ReadOnlySpan<uint> values)
		{
			uint h = GoldenRatio;
			for (int i = 0; i < values.Length; i++)
			{
				h = Mix(h, values[i]);
			}

			return h;
		}

		/// <summary>One splitmix32 step: advances <paramref name="state"/> and returns the next output.</summary>
		public static uint SplitMix32(ref uint state)
		{
			unchecked
			{
				state += GoldenRatio;
				uint z = state;
				z = (z ^ (z >> 16)) * 0x85ebca6bu;
				z = (z ^ (z >> 13)) * 0xc2b2ae35u;
				return z ^ (z >> 16);
			}
		}

		private static uint Mix(uint h, uint value)
		{
			unchecked
			{
				h ^= value;
				h = (h ^ (h >> 16)) * 0x21f0aaadu;
				h = (h ^ (h >> 15)) * 0x735a2d97u;
				return h ^ (h >> 15);
			}
		}
	}
}

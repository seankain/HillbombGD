using System;

namespace HillBomb3d.Buildings.Generation
{
	/// <summary>
	/// xoshiro128** generator seeded through splitmix32. Every method consumes
	/// exactly the draws of its counterpart in the prototype's <c>HouseRandom</c>
	/// (<c>tools/house-grammar-prototype/grammar.js</c>), so both produce the same
	/// sequences. A mutable struct: pass it by reference.
	/// </summary>
	public struct HouseRandom
	{
		private const double TwoPow32 = 4294967296.0;

		private uint _s0;
		private uint _s1;
		private uint _s2;
		private uint _s3;

		public HouseRandom(uint seed)
		{
			uint state = seed;
			_s0 = HouseHash.SplitMix32(ref state);
			_s1 = HouseHash.SplitMix32(ref state);
			_s2 = HouseHash.SplitMix32(ref state);
			_s3 = HouseHash.SplitMix32(ref state);
		}

		/// <summary>Next 32-bit output (prototype: <c>nextU32</c>).</summary>
		public uint NextUInt()
		{
			unchecked
			{
				uint result = RotateLeft(_s1 * 5u, 7) * 9u;
				uint t = _s1 << 9;
				_s2 ^= _s0;
				_s3 ^= _s1;
				_s1 ^= _s2;
				_s0 ^= _s3;
				_s2 ^= t;
				_s3 = RotateLeft(_s3, 11);
				return result;
			}
		}

		/// <summary>Uniform in [0, 1) with 32-bit resolution (prototype: <c>float</c>).</summary>
		public double NextDouble()
		{
			return NextUInt() / TwoPow32;
		}

		/// <summary>Uniform in [min, max) (prototype: <c>range</c>).</summary>
		public double Range(double min, double max)
		{
			return min + ((max - min) * NextDouble());
		}

		/// <summary>Uniform integer in [min, maxInclusive] (prototype: <c>int</c>).</summary>
		public int RangeInt(int min, int maxInclusive)
		{
			return min + (int)Math.Floor(NextDouble() * ((maxInclusive - min) + 1));
		}

		/// <summary>True with probability <paramref name="probability"/> (prototype: <c>chance</c>).</summary>
		public bool Chance(double probability)
		{
			return NextDouble() < probability;
		}

		/// <summary>Uniform index in [0, count) (prototype: <c>pick</c>).</summary>
		public int Index(int count)
		{
			if (count <= 0)
			{
				throw new ArgumentOutOfRangeException(nameof(count), count, "Count must be positive.");
			}

			return (int)Math.Floor(NextDouble() * count);
		}

		/// <summary>
		/// Index drawn with probability proportional to its weight (prototype:
		/// <c>weighted</c>). Weights are summed from the first; one draw.
		/// </summary>
		public int WeightedIndex(ReadOnlySpan<double> weights)
		{
			if (weights.IsEmpty)
			{
				throw new ArgumentException("At least one weight is required.", nameof(weights));
			}

			double total = 0.0;
			for (int i = 0; i < weights.Length; i++)
			{
				total += weights[i];
			}

			double r = NextDouble() * total;
			for (int i = 0; i < weights.Length; i++)
			{
				r -= weights[i];
				if (r < 0.0)
				{
					return i;
				}
			}

			return weights.Length - 1;
		}

		private static uint RotateLeft(uint x, int k)
		{
			return (x << k) | (x >> (32 - k));
		}
	}
}

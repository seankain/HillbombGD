using System;
using Xunit;

namespace HillBomb3d.Replay.Tests
{
	public class ReplayBufferTests
	{
		[Fact]
		public void Append_KeepsTheNewestFramesUpToTheLimit()
		{
			var buffer = new ReplayBuffer(2, 5) { Limit = 3 };

			for (int tick = 0; tick < 6; tick++)
			{
				Span<float> frame = buffer.Append();
				frame[0] = tick;
				frame[1] = -tick;
			}

			Assert.Equal(3, buffer.Count);
			Assert.Equal(3, buffer.FirstTick);
			Assert.Equal(5, buffer.LastTick);
			Assert.Equal(new[] { 3f, -3f }, buffer.FrameAt(0).ToArray());
			Assert.Equal(new[] { 5f, -5f }, buffer.Last().ToArray());
		}

		[Fact]
		public void RaisingTheLimit_KeepsEveryLaterFrame()
		{
			var buffer = new ReplayBuffer(1, 8) { Limit = 3 };
			AppendTicks(buffer, 4); // ticks 0..3, tick 0 dropped

			buffer.Limit = 8;
			AppendTicks(buffer, 5); // ticks 4..8

			Assert.Equal(1, buffer.FirstTick);
			Assert.Equal(8, buffer.LastTick);
			for (long tick = buffer.FirstTick; tick <= buffer.LastTick; tick++)
			{
				Assert.Equal(tick, buffer.Frame(tick)[0]);
			}
		}

		[Fact]
		public void LoweringTheLimit_DropsTheOldestFramesAtOnce()
		{
			var buffer = new ReplayBuffer(1, 10);
			AppendTicks(buffer, 10);

			buffer.Limit = 4;

			Assert.Equal(4, buffer.Count);
			Assert.Equal(6, buffer.FirstTick);
			Assert.Equal(6f, buffer.FrameAt(0)[0]);
		}

		[Fact]
		public void Limit_StaysWithinOneAndTheCapacity()
		{
			var buffer = new ReplayBuffer(1, 4);

			buffer.Limit = 0;
			Assert.Equal(1, buffer.Limit);

			buffer.Limit = 9;
			Assert.Equal(4, buffer.Limit);
		}

		[Fact]
		public void Frame_ClampsToTheRecordedTicks()
		{
			var buffer = new ReplayBuffer(1, 4);
			AppendTicks(buffer, 6); // ticks 2..5 kept

			Assert.Equal(2f, buffer.Frame(-10)[0]);
			Assert.Equal(5f, buffer.Frame(99)[0]);
			Assert.Equal(4f, buffer.Frame(4)[0]);
		}

		[Fact]
		public void FrameAt_RejectsIndicesOutsideTheFrames()
		{
			var buffer = new ReplayBuffer(1, 4);
			AppendTicks(buffer, 2);

			Assert.Throws<ArgumentOutOfRangeException>(() => buffer.FrameAt(2));
			Assert.Throws<ArgumentOutOfRangeException>(() => buffer.FrameAt(-1));
		}

		[Fact]
		public void Clear_StartsAgainAtTickZero()
		{
			var buffer = new ReplayBuffer(1, 4);
			AppendTicks(buffer, 7);

			buffer.Clear();
			buffer.Append()[0] = 42f;

			Assert.Equal(1, buffer.Count);
			Assert.Equal(0, buffer.FirstTick);
			Assert.Equal(0, buffer.LastTick);
			Assert.Equal(42f, buffer.Frame(0)[0]);
		}

		[Fact]
		public void Duration_IsTheTimeFromTheFirstToTheLastFrame()
		{
			var buffer = new ReplayBuffer(1, 200);
			Assert.Equal(0.0, buffer.Duration(1.0 / 60.0));

			AppendTicks(buffer, 121);

			Assert.Equal(2.0, buffer.Duration(1.0 / 60.0), 9);
		}

		[Fact]
		public void Constructor_RejectsEmptyFramesAndBuffers()
		{
			Assert.Throws<ArgumentOutOfRangeException>(() => new ReplayBuffer(0, 4));
			Assert.Throws<ArgumentOutOfRangeException>(() => new ReplayBuffer(4, 0));
		}

		private static void AppendTicks(ReplayBuffer buffer, int count)
		{
			for (int i = 0; i < count; i++)
			{
				long tick = buffer.Count == 0 ? buffer.FirstTick : buffer.LastTick + 1;
				buffer.Append()[0] = tick;
			}
		}
	}
}

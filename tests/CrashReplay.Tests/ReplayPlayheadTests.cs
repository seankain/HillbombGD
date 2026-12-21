using System;
using Xunit;

namespace HillBomb3d.Replay.Tests
{
	public class ReplayPlayheadTests
	{
		private const double Tick = 1.0 / 60.0;

		[Fact]
		public void Advance_MovesByRealTimeAtTheSpeed()
		{
			var playhead = new ReplayPlayhead();
			playhead.Start(10, 130);

			playhead.Advance(0.5, Tick);
			Assert.Equal(40.0, playhead.Tick, 9);

			playhead.Speed = 0.25;
			playhead.Advance(1.0, Tick);
			Assert.Equal(55.0, playhead.Tick, 9);
		}

		[Fact]
		public void Advance_HoldsTheLastTickThenStartsOver()
		{
			var playhead = new ReplayPlayhead { HoldSeconds = 1.0 };
			playhead.Start(0, 60);

			playhead.Advance(1.2, Tick);
			Assert.Equal(60.0, playhead.Tick);
			Assert.True(playhead.Holding);
			Assert.Equal(0, playhead.Loops);

			playhead.Advance(0.5, Tick);
			Assert.Equal(60.0, playhead.Tick);

			playhead.Advance(0.6, Tick);
			Assert.Equal(0.0, playhead.Tick);
			Assert.False(playhead.Holding);
			Assert.Equal(1, playhead.Loops);
		}

		[Fact]
		public void Advance_WithoutHold_StartsOverOnReachingTheEnd()
		{
			var playhead = new ReplayPlayhead { HoldSeconds = 0.0 };
			playhead.Start(5, 65);

			playhead.Advance(1.0, Tick);

			Assert.Equal(5.0, playhead.Tick);
			Assert.Equal(1, playhead.Loops);
		}

		[Fact]
		public void Advance_DoesNothingWhilePaused()
		{
			var playhead = new ReplayPlayhead();
			playhead.Start(0, 600);
			playhead.Advance(1.0, Tick);

			playhead.Paused = true;
			playhead.Advance(3.0, Tick);

			Assert.Equal(60.0, playhead.Tick, 9);
		}

		[Fact]
		public void Seek_ClampsToTheRecordingAndEndsTheHold()
		{
			var playhead = new ReplayPlayhead();
			playhead.Start(100, 200);
			playhead.Advance(10.0, Tick);
			Assert.True(playhead.Holding);

			playhead.Seek(20.0);

			Assert.Equal(100.0, playhead.Tick);
			Assert.False(playhead.Holding);

			playhead.Seek(1e9);
			Assert.Equal(200.0, playhead.Tick);
		}

		[Fact]
		public void ElapsedAndLength_AreInSeconds()
		{
			var playhead = new ReplayPlayhead();
			playhead.Start(30, 270);
			playhead.Advance(1.5, Tick);

			Assert.Equal(1.5, playhead.Elapsed(Tick), 9);
			Assert.Equal(4.0, playhead.Length(Tick), 9);
		}

		[Fact]
		public void Start_RejectsAnEmptyRange()
		{
			var playhead = new ReplayPlayhead();

			Assert.Throws<ArgumentException>(() => playhead.Start(10, 9));
		}
	}
}

using System;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// Position in a recording of physics ticks while it plays in a loop: advances by real time,
	/// holds on the last tick for <see cref="HoldSeconds"/>, then starts over. Engine-free.
	/// </summary>
	public sealed class ReplayPlayhead
	{
		private double _hold; // s left on the last tick before the next loop

		/// <summary>Shown tick; fractional between two recorded ticks.</summary>
		public double Tick { get; private set; }

		public long FirstTick { get; private set; }

		public long LastTick { get; private set; }

		/// <summary>Playback rate; 1 is real time.</summary>
		public double Speed { get; set; } = 1.0;

		/// <summary>Seconds the last tick stays on screen before the replay starts over.</summary>
		public double HoldSeconds { get; set; } = 1.0;

		public bool Paused { get; set; }

		/// <summary>Times the replay has started over since <see cref="Start"/>.</summary>
		public int Loops { get; private set; }

		/// <summary>True while the playhead waits on the last tick.</summary>
		public bool Holding => _hold > 0.0;

		/// <summary>Plays the ticks <paramref name="firstTick"/> to <paramref name="lastTick"/> from the start.</summary>
		public void Start(long firstTick, long lastTick)
		{
			if (lastTick < firstTick)
			{
				throw new ArgumentException("The last tick precedes the first.", nameof(lastTick));
			}

			FirstTick = firstTick;
			LastTick = lastTick;
			Tick = firstTick;
			Loops = 0;
			_hold = 0.0;
			Paused = false;
		}

		/// <summary>Advances by <paramref name="seconds"/> of real time at <paramref name="tickSeconds"/> per tick.</summary>
		public void Advance(double seconds, double tickSeconds)
		{
			if (Paused || seconds <= 0.0 || tickSeconds <= 0.0)
			{
				return;
			}

			if (_hold > 0.0)
			{
				_hold -= seconds;
				if (_hold <= 0.0)
				{
					Restart();
				}

				return;
			}

			Tick += seconds * Speed / tickSeconds;
			if (Tick < LastTick)
			{
				return;
			}

			Tick = LastTick;
			if (HoldSeconds > 0.0)
			{
				_hold = HoldSeconds;
			}
			else
			{
				Restart();
			}
		}

		/// <summary>Moves to a tick, clamped to the recording, and ends any hold.</summary>
		public void Seek(double tick)
		{
			Tick = Math.Clamp(tick, FirstTick, LastTick);
			_hold = 0.0;
		}

		/// <summary>Seconds from the first tick to the shown tick.</summary>
		public double Elapsed(double tickSeconds)
		{
			return (Tick - FirstTick) * tickSeconds;
		}

		/// <summary>Seconds from the first to the last tick.</summary>
		public double Length(double tickSeconds)
		{
			return (LastTick - FirstTick) * tickSeconds;
		}

		private void Restart()
		{
			_hold = 0.0;
			Tick = FirstTick;
			Loops++;
		}
	}
}

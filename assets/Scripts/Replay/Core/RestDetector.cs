using System;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// Decides when a fallen body has come to rest: every part slower than the speed limits for
	/// <see cref="StillSeconds"/> in a row, or every part asleep, but not before
	/// <see cref="MinSeconds"/>; after <see cref="MaxSeconds"/> it counts as at rest regardless.
	/// Engine-free.
	/// </summary>
	public sealed class RestDetector
	{
		private double _elapsed;
		private double _still;

		/// <summary>Fastest linear speed of any part that still counts as still, m/s.</summary>
		public float MaxLinearSpeed { get; set; } = 0.3f;

		/// <summary>Fastest angular speed of any part that still counts as still, rad/s.</summary>
		public float MaxAngularSpeed { get; set; } = 1.5f;

		/// <summary>Seconds in a row the parts must stay still.</summary>
		public double StillSeconds { get; set; } = 0.75;

		/// <summary>Seconds after the start before rest can be reported.</summary>
		public double MinSeconds { get; set; } = 1.0;

		/// <summary>Seconds after the start at which rest is reported even if the parts still move.</summary>
		public double MaxSeconds { get; set; } = 10.0;

		/// <summary>Seconds since <see cref="Reset"/>.</summary>
		public double Elapsed => _elapsed;

		/// <summary>True once rest has been reported.</summary>
		public bool AtRest { get; private set; }

		/// <summary>True when rest was reported because <see cref="MaxSeconds"/> elapsed.</summary>
		public bool TimedOut { get; private set; }

		public void Reset()
		{
			_elapsed = 0.0;
			_still = 0.0;
			AtRest = false;
			TimedOut = false;
		}

		/// <summary>
		/// Adds one step of <paramref name="seconds"/>. <paramref name="maxLinearSpeed"/> and
		/// <paramref name="maxAngularSpeed"/> are the fastest speeds of any part; <paramref name="allAsleep"/>
		/// is true when the physics engine has put every part to sleep. Returns <see cref="AtRest"/>.
		/// </summary>
		public bool Update(float maxLinearSpeed, float maxAngularSpeed, bool allAsleep, double seconds)
		{
			if (AtRest)
			{
				return true;
			}

			_elapsed += Math.Max(seconds, 0.0);
			bool still = allAsleep || (maxLinearSpeed <= MaxLinearSpeed && maxAngularSpeed <= MaxAngularSpeed);
			_still = still ? _still + Math.Max(seconds, 0.0) : 0.0;

			if (_elapsed >= MaxSeconds)
			{
				AtRest = true;
				TimedOut = !(allAsleep || _still >= StillSeconds);
			}
			else if (_elapsed >= MinSeconds && (allAsleep || _still >= StillSeconds))
			{
				AtRest = true;
			}

			return AtRest;
		}
	}
}

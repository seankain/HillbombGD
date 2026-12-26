using System;

namespace HillBomb3d.Board.Physics
{
	/// <summary>Vertical motion of the board in the air, with a stronger pull on the way down.</summary>
	public static class JumpArc
	{
		/// <summary>
		/// Height gained in <paramref name="time"/> seconds, metres, negative below the start.
		/// </summary>
		/// <param name="verticalSpeed">Vertical speed at the start, m/s, positive upward.</param>
		/// <param name="riseGravity">Gravity while the board rises, m/s².</param>
		/// <param name="fallGravity">Gravity while it falls, m/s².</param>
		/// <param name="time">Time from the start, s.</param>
		public static float Rise(float verticalSpeed, float riseGravity, float fallGravity, float time)
		{
			float timeToApex = MathF.Max(verticalSpeed / riseGravity, 0f);
			if (time <= timeToApex)
			{
				return time * (verticalSpeed - (0.5f * riseGravity * time));
			}

			float apex = 0.5f * verticalSpeed * timeToApex;
			float fallTime = time - timeToApex;
			return apex + (fallTime * (MathF.Min(verticalSpeed, 0f) - (0.5f * fallGravity * fallTime)));
		}

		/// <summary>
		/// Pull toward ground that falls away under the flight, m/s², on top of gravity. The faster the
		/// board goes downhill, the faster the street falls away from it, and the longer gravity alone
		/// takes to bring it back. This pull grows by the same measure: a board that rolls off a crest is
		/// back on the street in less than 2 / <paramref name="rate"/> seconds at any speed.
		/// </summary>
		/// <param name="rate">Pull for each m/s at which the ground falls away, 1/s.</param>
		/// <param name="groundFall">Speed at which the ground under the board descends as it flies on, m/s; negative where it rises.</param>
		/// <param name="takeoffSink">
		/// Speed at which the board descended itself when it took off, m/s, as from a rail down the street.
		/// It keeps up with that much of the ground's without a pull. Negative when it went up.
		/// </param>
		public static float DownhillPull(float rate, float groundFall, float takeoffSink)
		{
			return rate * MathF.Max(groundFall - MathF.Max(takeoffSink, 0f), 0f);
		}
	}
}

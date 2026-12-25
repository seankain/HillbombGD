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
	}
}

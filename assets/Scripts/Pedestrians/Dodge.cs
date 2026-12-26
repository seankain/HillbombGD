using System;

namespace HillBomb3d.Pedestrians
{
	/// <summary>
	/// Where a pedestrian dashes to get out of the way of a skateboarder: straight to one side of the
	/// course. Engine-free.
	/// </summary>
	public static class Dodge
	{
		/// <summary>Speed of the dash, m/s.</summary>
		public const float Speed = 4.5f;

		/// <summary>Acceleration at the start and the end of the dash, m/s².</summary>
		public const float Acceleration = 10.0f;

		/// <summary>Distance to the course at which a pedestrian feels safe, m.</summary>
		public const float SafeDistance = 2.5f;

		/// <summary>
		/// Chooses the distance to dash to the right of the course, m; negative to the left. The side
		/// is the one that gets the pedestrian farther from the course before the skateboarder is
		/// there; if both are as good, the nearer one.
		/// </summary>
		/// <param name="approach">Course of the skateboarder.</param>
		/// <param name="roomRight">How far the pedestrian can run to the right, m.</param>
		/// <param name="roomLeft">How far the pedestrian can run to the left, m.</param>
		public static float Choose(Approach approach, float roomRight, float roomLeft)
		{
			float right = Math.Clamp(SafeDistance - approach.Offset, 0.0f, roomRight);
			float left = Math.Clamp(SafeDistance + approach.Offset, 0.0f, roomLeft);
			float reach = Reach(approach.Time);

			// Distance from the course on the side of the dash when the skateboarder is level.
			float clearRight = approach.Offset + MathF.Min(right, reach);
			float clearLeft = -approach.Offset + MathF.Min(left, reach);
			if (MathF.Abs(clearRight - clearLeft) < 0.01f)
			{
				return (right <= left) ? right : -left;
			}

			return (clearRight > clearLeft) ? right : -left;
		}

		/// <summary>Distance of a dash from standing in <paramref name="time"/> seconds, m.</summary>
		public static float Reach(float time)
		{
			float accelerating = Math.Clamp(time, 0.0f, Speed / Acceleration);
			return (0.5f * Acceleration * accelerating * accelerating) + (Speed * MathF.Max(time - accelerating, 0.0f));
		}
	}
}

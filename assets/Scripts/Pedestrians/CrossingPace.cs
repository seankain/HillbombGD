using System;

namespace HillBomb3d.Pedestrians
{
	/// <summary>
	/// How fast a pedestrian crosses a street while the light holds its cars back. Engine-free.
	/// </summary>
	public static class CrossingPace
	{
		/// <summary>Fastest walk with which a pedestrian still sets out, m/s. Whoever would have to be faster waits.</summary>
		public const float BriskWalk = 2.4f;

		/// <summary>Time between the arrival at the far kerb and the green light for the cars, s.</summary>
		public const float Reserve = 1.0f;

		/// <summary>Whether a pedestrian who sets out now reaches the far kerb in time.</summary>
		/// <param name="distance">Distance to the far kerb, m.</param>
		/// <param name="redTimeLeft">Time until the cars get green, s; 0 while they have green or yellow.</param>
		public static bool CanStart(float distance, float redTimeLeft)
		{
			return distance <= BriskWalk * (redTimeLeft - Reserve);
		}

		/// <summary>
		/// The pedestrian's own pace, or as much more as it takes to reach the far kerb in time, at most
		/// <paramref name="fastest"/>.
		/// </summary>
		public static float Choose(float distance, float redTimeLeft, float ownPace, float fastest)
		{
			float time = redTimeLeft - Reserve;
			float needed = (time > 0.0f) ? (distance / time) : fastest;
			return Math.Clamp(needed, MathF.Min(ownPace, fastest), fastest);
		}
	}
}

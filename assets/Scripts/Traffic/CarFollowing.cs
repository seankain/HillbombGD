using System;

namespace HillBomb3d.Traffic
{
	/// <summary>
	/// How hard a car accelerates or brakes to keep its distance to what is ahead: the Intelligent
	/// Driver Model (Treiber, Hennecke and Helbing, 2000). Gaps are measured from bumper to bumper.
	/// Engine-free.
	/// </summary>
	public sealed class CarFollowing
	{
		// Cars aim to stop this far before a line, so that they do not roll over it, m.
		private const float StopMargin = 0.05f;

		/// <summary>Gap to the car ahead in a standing queue, m.</summary>
		public float StandingGap { get; set; } = 3.0f;

		/// <summary>Time a car stays behind the one ahead, in addition to <see cref="StandingGap"/>, s.</summary>
		public float Headway { get; set; } = 1.8f;

		/// <summary>Acceleration from a standstill on a free road, m/s².</summary>
		public float MaxAcceleration { get; set; } = 2.5f;

		/// <summary>Deceleration with which a car approaches a slower one, m/s².</summary>
		public float ComfortableBraking { get; set; } = 3.0f;

		/// <summary>Deceleration for a stop at a light; a car that needs more drives on, m/s².</summary>
		public float StopLineBraking { get; set; } = 4.0f;

		/// <summary>Limit of the deceleration in an emergency, m/s².</summary>
		public float HardestBraking { get; set; } = 8.0f;

		/// <summary>Acceleration on a free road, m/s²; 0 at the cruise speed.</summary>
		public float Accelerate(float speed, float cruiseSpeed)
		{
			return Accelerate(speed, cruiseSpeed, float.PositiveInfinity, 0.0f);
		}

		/// <summary>Acceleration behind something <paramref name="gap"/> metres ahead, m/s²; negative to brake.</summary>
		public float Accelerate(float speed, float cruiseSpeed, float gap, float speedAhead)
		{
			if (gap <= 0.0f)
			{
				return -HardestBraking;
			}

			float closing = (speed * (speed - speedAhead)) / (2.0f * MathF.Sqrt(MaxAcceleration * ComfortableBraking));
			float wantedGap = StandingGap + MathF.Max((speed * Headway) + closing, 0.0f);
			float free = MathF.Pow(speed / cruiseSpeed, 4.0f);
			float interaction = (wantedGap / gap) * (wantedGap / gap);
			return MathF.Max(MaxAcceleration * (1.0f - free - interaction), -HardestBraking);
		}

		/// <summary>
		/// Acceleration that brings a car to a stop at a line <paramref name="distance"/> metres ahead,
		/// m/s². It stops before the line if <see cref="CanStopWithin"/> holds.
		/// </summary>
		public float AccelerateToStop(float speed, float cruiseSpeed, float distance)
		{
			float room = distance - StopMargin;
			if (room <= 0.0f)
			{
				return -HardestBraking;
			}

			// The following model keeps a gap but does not promise to stop at a point: from a low speed
			// close to the line it would roll over it.
			float acceleration = Accelerate(speed, cruiseSpeed, room + StandingGap, 0.0f);
			float needed = (speed * speed) / (2.0f * room);
			return needed > ComfortableBraking
				? MathF.Max(MathF.Min(acceleration, -needed), -HardestBraking)
				: acceleration;
		}

		/// <summary>Whether a car can stop within <paramref name="distance"/> metres with <see cref="StopLineBraking"/>.</summary>
		public bool CanStopWithin(float speed, float distance)
		{
			return speed * speed <= 2.0f * StopLineBraking * distance;
		}
	}
}

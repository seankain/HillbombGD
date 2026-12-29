using System;

namespace HillBomb3d.Traffic
{
	/// <summary>
	/// The person at the wheel: does not hold the middle of the lane nor a constant speed. Drifts to
	/// the sides of the lane as the car drives on, so a standing car does not move sideways, and wants
	/// to drive faster at one time and slower at another. Some drivers are calmer than others.
	/// Engine-free.
	/// </summary>
	public sealed class Driver
	{
		/// <summary>
		/// Limit of <see cref="Offset"/> on a wide lane, m. The lanes are 6 m apart and the cars up to
		/// 3.2 m wide: with 1.4 m two oncoming cars could touch.
		/// </summary>
		public const float MaxDrift = 1.2f;

		/// <summary>Limit of the change of the speed, as a share of it.</summary>
		public const float MaxSpeedChange = 0.2f;

		/// <summary>The calmest driver drifts and changes the speed by this share of the limits.</summary>
		public const float Calmest = 0.5f;

		// Seconds, at the driver's own speed, for a drift by MaxDrift.
		private const float MinDriftDuration = 1.6f;
		private const float MaxDriftDuration = 3.2f;

		// Seconds for a change of the speed by MaxSpeedChange.
		private const float MinSpeedDuration = 2.0f;
		private const float MaxSpeedDuration = 5.0f;

		private readonly float _meanSpeed;
		private readonly float _wheelbase;
		private readonly float _restlessness;
		private readonly SmoothNoise _drift;
		private readonly SmoothNoise _speed;
		private float _rearOffset;

		public Driver(int seed, float meanSpeed, float wheelbase)
		{
			var random = new Random(seed);
			_meanSpeed = meanSpeed;
			_wheelbase = wheelbase;
			_restlessness = Calmest + ((1.0f - Calmest) * random.NextSingle());
			_drift = new SmoothNoise(random, MinDriftDuration, MaxDriftDuration);
			_speed = new SmoothNoise(random, MinSpeedDuration, MaxSpeedDuration);
			_rearOffset = Offset;
		}

		/// <summary>Speed the driver wants on a free road at the moment, m/s.</summary>
		public float CruiseSpeed => _meanSpeed * (1.0f + (MaxSpeedChange * _restlessness * _speed.Value));

		/// <summary>Limit of <see cref="Offset"/> at the moment, m: less than <see cref="MaxDrift"/> on a narrow lane.</summary>
		public float DriftLimit { get; set; } = MaxDrift;

		/// <summary>Front axle to the right of the middle of the lane, m.</summary>
		public float Offset => DriftLimit * _restlessness * _drift.Value;

		/// <summary>Angle by which the car points to the right of the lane, radians.</summary>
		public float Yaw => MathF.Asin(Math.Clamp((Offset - _rearOffset) / _wheelbase, -1.0f, 1.0f));

		public void Wait(float seconds)
		{
			_speed.Advance(seconds);
		}

		public void Drive(float distance)
		{
			_drift.Advance(distance / _meanSpeed);

			// The rear axle rolls towards the front axle, so it cuts the bends and stays within the limit.
			_rearOffset += (Offset - _rearOffset) * MathF.Min(distance / _wheelbase, 1.0f);
		}
	}
}

using System;

namespace HillBomb3d.Menu
{
	/// <summary>
	/// Spin of a wheel on its axle. Every push adds speed up to a maximum, and the friction of the bearing
	/// takes speed away at a constant rate until the wheel stands still. Engine-free.
	/// </summary>
	public sealed class WheelSpin
	{
		private readonly float _pushSpeed;
		private readonly float _maxSpeed;
		private readonly float _friction;

		/// <param name="pushSpeed">Speed that one push adds, rad/s.</param>
		/// <param name="maxSpeed">Speed that no push exceeds, rad/s.</param>
		/// <param name="friction">Speed that the wheel loses in a second, rad/s².</param>
		public WheelSpin(float pushSpeed, float maxSpeed, float friction)
		{
			_pushSpeed = pushSpeed;
			_maxSpeed = maxSpeed;
			_friction = friction;
		}

		/// <summary>Current speed, rad/s; 0 while the wheel stands still.</summary>
		public float Speed { get; private set; }

		public void Push()
		{
			Speed = MathF.Min(Speed + _pushSpeed, _maxSpeed);
		}

		/// <summary>Lets the wheel spin for <paramref name="seconds"/>.</summary>
		/// <returns>The angle that it turns in this time, radians.</returns>
		public float Advance(float seconds)
		{
			float loss = _friction * seconds;

			// The wheel can come to a stop before the time is over.
			float time = Speed >= loss ? seconds : Speed / _friction;
			float angle = (Speed - (0.5f * _friction * time)) * time;
			Speed = MathF.Max(Speed - loss, 0f);
			return angle;
		}
	}
}

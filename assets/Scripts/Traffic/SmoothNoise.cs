using System;

namespace HillBomb3d.Traffic
{
	/// <summary>
	/// A value between -1 and 1 that keeps moving to new random values, without corners. A large move
	/// takes longer than a small one, so that all are about equally sharp. Engine-free.
	/// </summary>
	public sealed class SmoothNoise
	{
		private readonly Random _random;
		private readonly float _minDuration;
		private readonly float _maxDuration;
		private float _from;
		private float _to;
		private float _time;
		private float _duration;

		/// <summary>Starts at a random value. The durations are those of a move by 1.</summary>
		public SmoothNoise(Random random, float minDuration, float maxDuration)
		{
			_random = random;
			_minDuration = minDuration;
			_maxDuration = maxDuration;
			_to = ChooseValue();
			StartMove();
			Value = _from;
		}

		public float Value { get; private set; }

		public void Advance(float time)
		{
			_time += time;
			while (_time >= _duration)
			{
				_time -= _duration;
				StartMove();
			}

			// Quintic easing: neither the speed nor the acceleration of the value jumps.
			float t = _time / _duration;
			Value = _from + ((_to - _from) * t * t * t * ((t * ((t * 6.0f) - 15.0f)) + 10.0f));
		}

		private void StartMove()
		{
			_from = _to;
			_to = ChooseValue();
			float unitDuration = _minDuration + ((_maxDuration - _minDuration) * _random.NextSingle());
			_duration = MathF.Max(MathF.Sqrt(MathF.Abs(_to - _from)) * unitDuration, 0.1f);
		}

		private float ChooseValue()
		{
			return (_random.NextSingle() * 2.0f) - 1.0f;
		}
	}
}

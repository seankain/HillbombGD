using System;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// A fade to black and back. <see cref="FadeOut"/> moves <see cref="Opacity"/> to 1 and
	/// <see cref="FadeIn"/> moves it to 0 as <see cref="Advance"/> is called, at the constant rate that
	/// crosses the whole range in the given time. Engine-free.
	/// </summary>
	public sealed class ScreenFade
	{
		private float _target;
		private float _rate; // opacity per second

		/// <summary>0 shows the scene; 1 is black.</summary>
		public float Opacity { get; private set; }

		/// <summary>True until the opacity reaches the end of the last fade begun.</summary>
		public bool Fading => Opacity != _target;

		/// <summary>Fades to black, over <paramref name="seconds"/> from a clear view; 0 or less is a cut.</summary>
		public void FadeOut(double seconds)
		{
			Begin(1f, seconds);
		}

		/// <summary>Fades back from black, over <paramref name="seconds"/> from black; 0 or less is a cut.</summary>
		public void FadeIn(double seconds)
		{
			Begin(0f, seconds);
		}

		/// <summary>Shows the scene at once.</summary>
		public void Clear()
		{
			Opacity = 0f;
			_target = 0f;
		}

		public void Advance(double seconds)
		{
			float step = (float)(Math.Max(seconds, 0.0) * _rate);
			float remaining = _target - Opacity;
			Opacity = Math.Abs(remaining) <= step ? _target : Opacity + (Math.Sign(remaining) * step);
		}

		private void Begin(float target, double seconds)
		{
			_target = target;
			if (seconds > 0.0)
			{
				_rate = (float)(1.0 / seconds);
			}
			else
			{
				_rate = 0f;
				Opacity = target;
			}
		}
	}
}

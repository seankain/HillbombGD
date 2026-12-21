using System;
using System.Numerics;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// The view of a camera that stands still and turns and zooms to keep a moving subject framed, as
	/// a camera on a tripod does. <see cref="Yaw"/> and <see cref="Pitch"/> aim at the subject, and
	/// <see cref="Fov"/> narrows as the subject moves away, so that <see cref="SubjectHeight"/> fills
	/// <see cref="Framing"/> of the view height, within <see cref="MinFov"/> and <see cref="MaxFov"/>.
	/// After <see cref="Start"/> or <see cref="PanOver"/> the view turns and zooms from where it is to
	/// the subject over <see cref="PanSeconds"/>, easing in and out.
	/// </summary>
	/// <remarks>
	/// Y is up. At yaw and pitch 0 the view looks along −Z; a positive yaw turns it toward −X and a
	/// positive pitch tilts it up. Fields of view are vertical, in degrees. Zoom eases evenly in the
	/// logarithm of the tangent of half the field of view, so that each step changes the size of the
	/// subject on screen by the same factor. Engine-free.
	/// </remarks>
	public sealed class PanZoomView
	{
		private const float MinFovLimit = 0.1f;   // degrees
		private const float MaxFovLimit = 179f;   // degrees
		private const float MinDistance = 1e-3f;  // m
		private const float MinHorizontal = 1e-4f; // m; a subject closer to straight above or below keeps the yaw

		private float _fromYaw;
		private float _fromPitch;
		private float _fromZoom;
		private float _trackYaw;
		private float _trackPitch;
		private float _trackZoom;
		private double _panElapsed;
		private bool _tracking;

		/// <summary>Height of the subject kept in frame, m.</summary>
		public float SubjectHeight { get; set; } = 1.8f;

		/// <summary>Fraction of the view height the subject fills.</summary>
		public float Framing { get; set; } = 0.35f;

		/// <summary>Narrowest field of view, the longest zoom, degrees.</summary>
		public float MinFov { get; set; } = 12f;

		/// <summary>Widest field of view, degrees.</summary>
		public float MaxFov { get; set; } = 70f;

		/// <summary>Length of a pan over to the subject, s; 0 or less turns to it at once.</summary>
		public float PanSeconds { get; set; } = 1.2f;

		/// <summary>How fast the aim follows the subject, 1/s; 0 or less keeps it on the subject.</summary>
		public float TrackRate { get; set; } = 15f;

		/// <summary>How fast the zoom follows the subject's distance, 1/s; 0 or less keeps it exact.</summary>
		public float ZoomRate { get; set; } = 8f;

		/// <summary>Steepest tilt, up or down, rad.</summary>
		public float MaxPitch { get; set; } = 1.4f;

		/// <summary>Where the camera stands.</summary>
		public Vector3 Position { get; private set; }

		/// <summary>Turn about the vertical, rad.</summary>
		public float Yaw { get; private set; }

		/// <summary>Tilt, positive up, rad.</summary>
		public float Pitch { get; private set; }

		/// <summary>Vertical field of view, degrees.</summary>
		public float Fov { get; private set; } = 70f;

		/// <summary>True from <see cref="Start"/> or <see cref="PanOver"/> until the pan over has taken <see cref="PanSeconds"/>.</summary>
		public bool Panning { get; private set; }

		/// <summary>Unit direction of view.</summary>
		public Vector3 Forward => Direction(Yaw, Pitch);

		/// <summary>
		/// Stands at <paramref name="position"/>, looking along <paramref name="look"/> with the field of
		/// view <paramref name="fov"/>; the updates that follow pan over to the subject.
		/// </summary>
		public void Start(Vector3 position, Vector3 look, float fov)
		{
			Position = position;
			Yaw = YawOf(look, 0f);
			Pitch = Math.Clamp(PitchOf(look, 0f), -MaxPitch, MaxPitch);
			Fov = Math.Clamp(fov, MinFovLimit, MaxFovLimit);
			PanOver();
		}

		/// <summary>Starts a new pan over to the subject from the view now.</summary>
		public void PanOver()
		{
			_fromYaw = Yaw;
			_fromPitch = Pitch;
			_fromZoom = Zoom(Fov);
			_panElapsed = 0.0;
			_tracking = false;
			Panning = true;
		}

		/// <summary>Turns and zooms toward <paramref name="subject"/> over <paramref name="seconds"/>.</summary>
		public void Update(Vector3 subject, double seconds)
		{
			double dt = Math.Max(seconds, 0.0);
			Vector3 to = subject - Position;
			float yaw = YawOf(to, _tracking ? _trackYaw : Yaw);
			float pitch = Math.Clamp(PitchOf(to, _tracking ? _trackPitch : Pitch), -MaxPitch, MaxPitch);
			float zoom = Zoom(Math.Clamp(FramingFov(to.Length(), SubjectHeight, Framing), MinFov, MaxFov));

			if (!_tracking)
			{
				_trackYaw = yaw;
				_trackPitch = pitch;
				_trackZoom = zoom;

				// Turn the shorter way, chosen once, so that the pan keeps its direction as the subject moves.
				_fromYaw = _trackYaw + WrapAngle(_fromYaw - _trackYaw);
				_tracking = true;
			}
			else
			{
				float aim = Blend(TrackRate, dt);
				_trackYaw += WrapAngle(yaw - _trackYaw) * aim;
				_trackPitch += (pitch - _trackPitch) * aim;
				_trackZoom += (zoom - _trackZoom) * Blend(ZoomRate, dt);
			}

			float progress = 1f;
			if (Panning)
			{
				_panElapsed += dt;
				if (PanSeconds > 0f && _panElapsed < PanSeconds)
				{
					progress = SmoothStep((float)(_panElapsed / PanSeconds));
				}
				else
				{
					Panning = false;
				}
			}

			Yaw = _fromYaw + ((_trackYaw - _fromYaw) * progress);
			Pitch = _fromPitch + ((_trackPitch - _fromPitch) * progress);
			Fov = FovOf(_fromZoom + ((_trackZoom - _fromZoom) * progress));
		}

		/// <summary>
		/// Vertical field of view, degrees, in which a subject <paramref name="height"/> tall at
		/// <paramref name="distance"/> fills <paramref name="framing"/> of the view height.
		/// </summary>
		public static float FramingFov(float distance, float height, float framing)
		{
			float span = height / (2f * Math.Max(distance, MinDistance) * Math.Max(framing, 1e-3f));
			return 2f * MathF.Atan(span) * (180f / MathF.PI);
		}

		/// <summary>Unit direction of view for <paramref name="yaw"/> and <paramref name="pitch"/>, rad.</summary>
		public static Vector3 Direction(float yaw, float pitch)
		{
			float cosPitch = MathF.Cos(pitch);
			return new Vector3(-cosPitch * MathF.Sin(yaw), MathF.Sin(pitch), -cosPitch * MathF.Cos(yaw));
		}

		/// <summary>
		/// Moves the field of view <paramref name="fov"/> toward <paramref name="target"/> at
		/// <paramref name="rate"/>, 1/s, over <paramref name="seconds"/>, evenly in zoom; a rate of 0 or
		/// less reaches it at once.
		/// </summary>
		public static float EaseFov(float fov, float target, float rate, double seconds)
		{
			float zoom = Zoom(fov);
			return FovOf(zoom + ((Zoom(target) - zoom) * Blend(rate, Math.Max(seconds, 0.0))));
		}

		private static float YawOf(Vector3 direction, float fallback)
		{
			float horizontal = MathF.Sqrt((direction.X * direction.X) + (direction.Z * direction.Z));
			return horizontal > MinHorizontal ? MathF.Atan2(-direction.X, -direction.Z) : fallback;
		}

		private static float PitchOf(Vector3 direction, float fallback)
		{
			float horizontal = MathF.Sqrt((direction.X * direction.X) + (direction.Z * direction.Z));
			return horizontal > MinHorizontal || MathF.Abs(direction.Y) > MinHorizontal
				? MathF.Atan2(direction.Y, horizontal)
				: fallback;
		}

		/// <summary>The zoom of a field of view: the logarithm of the tangent of half of it.</summary>
		private static float Zoom(float fov)
		{
			float half = Math.Clamp(fov, MinFovLimit, MaxFovLimit) * (MathF.PI / 360f);
			return MathF.Log(MathF.Tan(half));
		}

		private static float FovOf(float zoom)
		{
			return 2f * MathF.Atan(MathF.Exp(zoom)) * (180f / MathF.PI);
		}

		/// <summary>Fraction of the remaining way an exponential follow at <paramref name="rate"/> covers in <paramref name="seconds"/>.</summary>
		private static float Blend(float rate, double seconds)
		{
			return rate > 0f ? 1f - MathF.Exp(-rate * (float)seconds) : 1f;
		}

		private static float SmoothStep(float t)
		{
			float x = Math.Clamp(t, 0f, 1f);
			return x * x * (3f - (2f * x));
		}

		/// <summary>The angle in [−π, π).</summary>
		private static float WrapAngle(float angle)
		{
			return angle - (2f * MathF.PI * MathF.Floor((angle + MathF.PI) / (2f * MathF.PI)));
		}
	}
}

using System;
using Godot;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// Spectator camera for the crash replay. After <see cref="Track"/> it stands still and pans, tilts
	/// and zooms to keep a point, such as the rider's hips, framed, until the player first looks or
	/// moves; it then zooms back out to the field of view it took over. Hold the right mouse button to
	/// look around; move with the Forward, Backward, Left and Right actions, rise and sink with
	/// FreeCamUp and FreeCamDown, hold FreeCamFast to move faster; the mouse wheel sets the speed. Runs
	/// while the game is paused.
	/// </summary>
	[GlobalClass]
	public partial class FreeFlyCamera : Camera3D
	{
		[Export] public float MoveSpeed = 5f;          // m/s
		[Export] public float FastMultiplier = 4f;
		[Export] public float MinMoveSpeed = 0.5f;     // m/s
		[Export] public float MaxMoveSpeed = 80f;      // m/s
		[Export] public float LookSensitivity = 0.003f; // rad per pixel of mouse motion

		[ExportGroup("Tracking")]
		[Export] public float SubjectHeight = 1.8f; // m kept in frame
		[Export(PropertyHint.Range, "0.05,1,0.05")] public float Framing = 0.35f; // fraction of the view height the subject fills
		[Export] public float MinFov = 12f;         // degrees, vertical: the longest zoom
		[Export] public float MaxFov = 70f;         // degrees, vertical: the widest view while tracking
		[Export] public float PanSeconds = 1.2f;    // s, the pan over to the subject
		[Export] public float TrackRate = 15f;      // 1/s, how fast the aim follows the subject; 0 keeps it on the subject
		[Export] public float ZoomRate = 8f;        // 1/s, how fast the zoom follows the subject's distance; 0 keeps it exact
		[Export] public float ZoomOutRate = 4f;     // 1/s, how fast the view zooms back out once the player has the camera

		private const float MaxPitch = 1.55f; // rad, just short of straight up or down
		private const float WheelStep = 1.25f;

		private readonly PanZoomView _view = new PanZoomView();
		private Func<Vector3?> _subject;
		private float _viewFov = 68f;
		private float _yaw;
		private float _pitch;
		private bool _looking;

		/// <summary>True between <see cref="Begin"/> and <see cref="End"/>.</summary>
		public bool Flying { get; private set; }

		/// <summary>True from <see cref="Track"/> until the player first looks or moves.</summary>
		public bool Tracking { get; private set; }

		/// <summary>True while tracking, from <see cref="Track"/> or <see cref="PanOver"/> until the pan over to the subject ends.</summary>
		public bool Panning => Tracking && _view.Panning;

		/// <summary>Field of view taken over in <see cref="Begin"/>, degrees; the view zooms back out to it once the player has the camera.</summary>
		public float ViewFov => _viewFov;

		public override void _Ready()
		{
			ProcessMode = ProcessModeEnum.Always;
			TopLevel = true;
			Current = false;
		}

		/// <summary>Takes over the view from <paramref name="from"/>, starting where it looks from.</summary>
		public void Begin(Camera3D from)
		{
			if (from != null && from != this)
			{
				GlobalTransform = from.GlobalTransform.Orthonormalized();
				Fov = from.Fov;
				Near = from.Near;
				Far = from.Far;
				Environment = from.Environment;
				Attributes = from.Attributes;
			}

			_viewFov = Fov;
			ReadAngles();
			GlobalTransform = new Transform3D(Basis.FromEuler(new Vector3(_pitch, _yaw, 0f)), GlobalPosition);
			Tracking = false;
			Flying = true;
			MakeCurrent();
		}

		/// <summary>
		/// Stands at <paramref name="position"/> looking along <paramref name="look"/>, then pans over to
		/// the point <paramref name="subject"/> returns each frame and pans and zooms to keep it framed,
		/// until the player first looks or moves; a null subject holds the view. Call after
		/// <see cref="Begin"/>.
		/// </summary>
		public void Track(Vector3 position, Vector3 look, Func<Vector3?> subject)
		{
			_subject = subject;
			_view.SubjectHeight = SubjectHeight;
			_view.Framing = Framing;
			_view.MinFov = MinFov;
			_view.MaxFov = Mathf.Max(MaxFov, MinFov);
			_view.PanSeconds = PanSeconds;
			_view.TrackRate = TrackRate;
			_view.ZoomRate = ZoomRate;
			_view.Start(ToNumerics(position), ToNumerics(look), Fov);
			ApplyView();
			Tracking = Flying && subject != null;
		}

		/// <summary>While tracking, pans over to the subject again from the view now, as when the replay starts over.</summary>
		public void PanOver()
		{
			if (Tracking)
			{
				_view.PanOver();
			}
		}

		public void End()
		{
			Flying = false;
			Tracking = false;
			_subject = null;
			SetLooking(false);
			if (Current)
			{
				ClearCurrent(false);
			}
		}

		public override void _UnhandledInput(InputEvent @event)
		{
			if (!Flying)
			{
				return;
			}

			if (@event is InputEventMouseButton button)
			{
				if (button.ButtonIndex == MouseButton.Right)
				{
					if (button.Pressed)
					{
						// Looking around hands the camera to the player.
						Tracking = false;
					}

					SetLooking(button.Pressed);
					GetViewport().SetInputAsHandled();
				}
				else if (button.Pressed && button.ButtonIndex == MouseButton.WheelUp)
				{
					MoveSpeed = Mathf.Min(MoveSpeed * WheelStep, MaxMoveSpeed);
					GetViewport().SetInputAsHandled();
				}
				else if (button.Pressed && button.ButtonIndex == MouseButton.WheelDown)
				{
					MoveSpeed = Mathf.Max(MoveSpeed / WheelStep, MinMoveSpeed);
					GetViewport().SetInputAsHandled();
				}
			}
			else if (@event is InputEventMouseMotion motion && _looking)
			{
				_yaw -= motion.Relative.X * LookSensitivity;
				_pitch = Mathf.Clamp(_pitch - (motion.Relative.Y * LookSensitivity), -MaxPitch, MaxPitch);
				GlobalTransform = new Transform3D(Basis.FromEuler(new Vector3(_pitch, _yaw, 0f)), GlobalPosition);
				GetViewport().SetInputAsHandled();
			}
		}

		public override void _Process(double delta)
		{
			if (!Flying)
			{
				return;
			}

			var input = new Vector3(
				Input.GetAxis("Left", "Right"),
				Input.GetAxis("FreeCamDown", "FreeCamUp"),
				Input.GetAxis("Forward", "Backward"));
			if (input.LengthSquared() > 1f)
			{
				input = input.Normalized();
			}

			if (Tracking)
			{
				if (input.LengthSquared() == 0f)
				{
					UpdateTracking(delta);
					return;
				}

				// Moving hands the camera to the player, from where it is now.
				Tracking = false;
			}

			ZoomOut(delta);

			// Moves follow the view; rising and sinking stay vertical.
			float speed = MoveSpeed * (Input.IsActionPressed("FreeCamFast") ? FastMultiplier : 1f);
			Vector3 move = (GlobalTransform.Basis * new Vector3(input.X, 0f, input.Z)) + (Vector3.Up * input.Y);
			GlobalPosition += move * speed * (float)delta;
		}

		private void UpdateTracking(double delta)
		{
			Vector3? subject = _subject?.Invoke();
			if (subject == null)
			{
				return;
			}

			_view.Update(ToNumerics(subject.Value), delta);
			ApplyView();
		}

		private void ApplyView()
		{
			_yaw = _view.Yaw;
			_pitch = _view.Pitch;
			GlobalTransform = new Transform3D(Basis.FromEuler(new Vector3(_pitch, _yaw, 0f)), ToGodot(_view.Position));
			Fov = _view.Fov;
		}

		/// <summary>Back to the field of view taken over in <see cref="Begin"/>, once the player has the camera.</summary>
		private void ZoomOut(double delta)
		{
			if (Mathf.Abs(Fov - _viewFov) < 1e-3f)
			{
				Fov = _viewFov;
				return;
			}

			Fov = PanZoomView.EaseFov(Fov, _viewFov, ZoomOutRate, delta);
		}

		private void SetLooking(bool looking)
		{
			if (looking && !_looking)
			{
				// Something else may have turned the camera since the last look: turn from where it points.
				ReadAngles();
			}

			_looking = looking;
			Input.MouseMode = looking ? Input.MouseModeEnum.Captured : Input.MouseModeEnum.Visible;
		}

		/// <summary>Takes the yaw and the pitch from where the camera points now.</summary>
		private void ReadAngles()
		{
			Vector3 euler = GlobalTransform.Basis.Orthonormalized().GetEuler();
			_pitch = Mathf.Clamp(euler.X, -MaxPitch, MaxPitch);
			_yaw = euler.Y;
		}

		private static System.Numerics.Vector3 ToNumerics(Vector3 v)
		{
			return new System.Numerics.Vector3(v.X, v.Y, v.Z);
		}

		private static Vector3 ToGodot(System.Numerics.Vector3 v)
		{
			return new Vector3(v.X, v.Y, v.Z);
		}
	}
}

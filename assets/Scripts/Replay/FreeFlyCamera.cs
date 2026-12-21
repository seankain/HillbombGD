using Godot;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// Spectator camera for the crash replay. Hold the right mouse button to look around; move with
	/// the Forward, Backward, Left and Right actions, rise and sink with FreeCamUp and FreeCamDown,
	/// hold FreeCamFast to move faster; the mouse wheel sets the speed. Runs while the game is paused.
	/// </summary>
	[GlobalClass]
	public partial class FreeFlyCamera : Camera3D
	{
		[Export] public float MoveSpeed = 5f;          // m/s
		[Export] public float FastMultiplier = 4f;
		[Export] public float MinMoveSpeed = 0.5f;     // m/s
		[Export] public float MaxMoveSpeed = 80f;      // m/s
		[Export] public float LookSensitivity = 0.003f; // rad per pixel of mouse motion

		private const float MaxPitch = 1.55f; // rad, just short of straight up or down
		private const float WheelStep = 1.25f;

		private float _yaw;
		private float _pitch;
		private bool _looking;

		/// <summary>True between <see cref="Begin"/> and <see cref="End"/>.</summary>
		public bool Flying { get; private set; }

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

			ReadAngles();
			GlobalTransform = new Transform3D(Basis.FromEuler(new Vector3(_pitch, _yaw, 0f)), GlobalPosition);
			Flying = true;
			MakeCurrent();
		}

		public void End()
		{
			Flying = false;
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

			// Moves follow the view; rising and sinking stay vertical.
			float speed = MoveSpeed * (Input.IsActionPressed("FreeCamFast") ? FastMultiplier : 1f);
			Vector3 move = (GlobalTransform.Basis * new Vector3(input.X, 0f, input.Z)) + (Vector3.Up * input.Y);
			GlobalPosition += move * speed * (float)delta;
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
	}
}

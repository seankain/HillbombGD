using Godot;
using HillBomb3d.Board.Physics;

/// <summary>Values of the board on the screen, for debugging. Hidden until the ToggleDebugHud action shows them.</summary>
public partial class DebugHud : Control
{
	private BoardController _board;

	private Label _frontRayVal;
	private Label _rearRayVal;
	private Label _groundedVal;
	private Label _velocityVal;
	private Label _leanVal;
	private Label _surfaceNormalVal;
	private Label _slopeAngleVal;
	private Label _slidingVal;
	private Label _grindingVal;
	private Label _speedVal;
	private Label _stanceVal;
	private Label _steerVal;
	private Label _gripVal;
	private Label _wobbleVal;
	private Label _setupVal;

	public override void _Ready()
	{
		// It can be shown and hidden while the game is paused too.
		ProcessMode = ProcessModeEnum.Always;
		Hide();

		_board = GetTree().GetFirstNodeInGroup("Player") as BoardController
			  ?? GetNode<BoardController>("../BoardController");

		_frontRayVal = GetNode<Label>("VBoxContainer/FrontRayHBox/FrontRayValue");
		_rearRayVal = GetNode<Label>("VBoxContainer/RearRayHBox/RearRayValue");
		_groundedVal = GetNode<Label>("VBoxContainer/GroundedHBox/GroundedValue");
		_velocityVal = GetNode<Label>("VBoxContainer/VelocityHBox/VelocityValue");
		_leanVal = GetNode<Label>("VBoxContainer/LeanHBox/LeanValue");
		_surfaceNormalVal = GetNode<Label>("VBoxContainer/SurfaceNormalHBox/SurfaceNormalValue");
		_slopeAngleVal = GetNode<Label>("VBoxContainer/SlopeAngleHBox/SlopeAngleValue");
		_slidingVal = GetNodeOrNull<Label>("VBoxContainer/SlidingHBox/SlidingValue");
		_grindingVal = GetNodeOrNull<Label>("VBoxContainer/GrindingHBox/GrindingValue");

		var rows = GetNode<VBoxContainer>("VBoxContainer");
		_speedVal = AddRow(rows, "Speed: ");
		_stanceVal = AddRow(rows, "Rider: ");
		_steerVal = AddRow(rows, "Steer: ");
		_gripVal = AddRow(rows, "Grip: ");
		_wobbleVal = AddRow(rows, "Wobble: ");
		_setupVal = AddRow(rows, "Setup: ");
	}

	private static Label AddRow(VBoxContainer rows, string caption)
	{
		var row = new HBoxContainer();
		row.AddChild(new Label { Text = caption });
		var value = new Label { Text = "---" };
		row.AddChild(value);
		rows.AddChild(row);
		return value;
	}

	public override void _UnhandledInput(InputEvent @event)
	{
		if (@event.IsActionPressed("ToggleDebugHud"))
		{
			Visible = !Visible;
			GetViewport().SetInputAsHandled();
		}
	}

	public override void _Process(double delta)
	{
		if (!Visible || _board == null)
		{
			return;
		}

		bool frontHit = _board.FrontTruckRay != null && _board.FrontTruckRay.IsColliding();
		bool rearHit = _board.RearTruckRay != null && _board.RearTruckRay.IsColliding();

		_frontRayVal.Text = frontHit ? "HIT" : "MISS";
		_rearRayVal.Text = rearHit ? "HIT" : "MISS";
		_groundedVal.Text = _board.Grounded ? "YES" : "NO";

		Vector3 vel = _board.Velocity;
		_velocityVal.Text = $"({vel.X:F2}, {vel.Y:F2}, {vel.Z:F2})  |{vel.Length():F2}| m/s";

		float leanDeg = Mathf.RadToDeg(_board.LeanAngle);
		int hipShiftCm = Mathf.RoundToInt(_board.HipShift * 100f);
		_leanVal.Text = $"{leanDeg:F1}° (hips {hipShiftCm} cm)";

		if (_board.Grounded)
		{
			Vector3 n = _board.CurrentSurfaceNormal;
			_surfaceNormalVal.Text = $"({n.X:F3}, {n.Y:F3}, {n.Z:F3})";
			_slopeAngleVal.Text = $"{Mathf.RadToDeg(_board.SlopeAngle):F1}°";
		}
		else
		{
			_surfaceNormalVal.Text = "N/A (airborne)";
			_slopeAngleVal.Text = "N/A (airborne)";
		}

		if (_slidingVal != null)
		{
			_slidingVal.Text = _board.IsSliding ? "YES" : "NO";
		}

		if (_grindingVal != null)
		{
			_grindingVal.Text = _board.IsGrinding ? "YES" : "NO";
		}

		UpdateHandling();
	}

	/// <summary>Speed, stance, steering, grip, wobble and setup values of the board's physics model.</summary>
	private void UpdateHandling()
	{
		BoardStepReport step = _board.LastStep;
		SkateboardSetup setup = _board.ActiveSetup;
		float g = _board.gravity;

		_speedVal.Text = $"{_board.Speed * 3.6f:F1} km/h ({_board.Speed:F2} m/s)";

		string push = _board.Stance == RiderStance.Pushing ? $" {_board.PushProgress * 100f:F0} %" : string.Empty;
		_stanceVal.Text = $"{_board.Stance}{push}{(_board.Fakie ? ", fakie" : "")}";

		string radius = Mathf.Abs(step.Curvature) > 1e-4f ? $"{1f / Mathf.Abs(step.Curvature):F1} m" : "straight";
		_steerVal.Text = $"deck {Deg(_board.DeckTilt):F1}° of {Deg(setup.MaxDeckTilt):F1}°  "
			+ $"front axle {Deg(step.FrontSteerAngle):F1}° of {Deg(setup.MaxFrontSteerAngle):F1}°  turn radius {radius}";

		string skid = _board.IsSkidding ? "  SKID" : string.Empty;
		_gripVal.Text = $"side {step.TireLateralAccel / g:F2} g of {step.GripLimit / g:F2} g  "
			+ $"slip {Deg(_board.SlipAngle):F1}°  cornering drag {step.CorneringDrag:F2} m/s²{skid}";

		_wobbleVal.Text = step.WobbleOnsetSpeed > 0f
			? $"{step.WobbleIntensity:F2} (starts at {step.WobbleOnsetSpeed * 3.6f:F0} km/h)"
			: "N/A (not on the ground)";

		_setupVal.Text = $"trucks {setup.TruckTightness:F2} (min radius {setup.MinTurnRadius:F2} m)  "
			+ $"bushings {setup.BushingHardness:F0}A (in {1f / setup.BushingTurnInRate:F2} s, back {1f / setup.BushingReturnRate:F2} s)  "
			+ $"wheels {setup.WheelHardness:F0}A (grip {setup.StaticGrip:F2}, slide {setup.SlidingGrip:F2})";
	}

	private static float Deg(float radians)
	{
		return Mathf.RadToDeg(radians);
	}
}

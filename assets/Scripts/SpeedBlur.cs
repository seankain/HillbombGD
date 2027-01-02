using Godot;

/// <summary>
/// Blurs the view toward its edges like tunnel vision, to show speed without moving the camera. Lies
/// between the 3D view and the HUD, and is hidden while there is nothing to blur. <see cref="CameraController"/>
/// controls it. See docs/speed-feel.md.
/// </summary>
public partial class SpeedBlur : CanvasLayer
{
	// Below this the blur cannot be seen; the layer is hidden, and so costs nothing.
	private const float MinStrength = 0.01f;

	private static readonly StringName _strengthParameter = "strength";
	private static readonly StringName _aheadParameter = "ahead";
	private static readonly StringName _boardParameter = "board";

	private float _strength;

	/// <summary>Covers the screen; its material uses speed_blur.gdshader.</summary>
	[Export] public ColorRect Overlay;

	/// <summary>How strongly the edges are blurred, 0..1; 0 leaves the view sharp.</summary>
	public float Strength
	{
		get => _strength;
		set
		{
			_strength = value;
			Visible = value >= MinStrength;
			SetParameter(_strengthParameter, value);
		}
	}

	public override void _Notification(int what)
	{
		// The view of a paused game is that of another camera. The next Strength shows the blur again.
		if (what == NotificationPaused)
		{
			Hide();
		}
	}

	/// <summary>
	/// Sets the two points around which, and between which, the view stays sharp, each from 0 to 1 across
	/// the screen from its top left corner.
	/// </summary>
	/// <param name="ahead">The point toward which the board moves; the blur follows the lines that lead away from it.</param>
	/// <param name="board">The board.</param>
	public void SetFocus(Vector2 ahead, Vector2 board)
	{
		SetParameter(_aheadParameter, ahead);
		SetParameter(_boardParameter, board);
	}

	private void SetParameter(StringName name, Variant value)
	{
		(Overlay?.Material as ShaderMaterial)?.SetShaderParameter(name, value);
	}
}

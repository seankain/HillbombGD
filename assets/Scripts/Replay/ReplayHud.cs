using Godot;

namespace HillBomb3d.Replay
{
	/// <summary>
	/// On-screen text for the crash replay, the reset key while the rider falls and the replay time
	/// and controls while it plays, and the black the view fades through into the replay. The text
	/// stays on top of the black.
	/// </summary>
	[GlobalClass]
	public partial class ReplayHud : CanvasLayer
	{
		private const string FallingText = "R  reset";
		private const string ControlsText =
			"Hold right mouse or arrows  look    W A S D  move    Q E  down/up    Shift  fast    wheel  speed\n"
			+ "P or Esc  pause    R  reset";

		private ColorRect _fade;
		private Label _status;
		private Label _controls;

		/// <summary>Opacity of the black over the view: 0 clear, 1 black.</summary>
		public float FadeOpacity => _fade != null && _fade.Visible ? _fade.Color.A : 0f;

		public override void _Ready()
		{
			ProcessMode = ProcessModeEnum.Always;
			Layer = 10;

			// Added first, so that it is drawn under the text.
			_fade = new ColorRect { Color = new Color(0f, 0f, 0f, 0f), MouseFilter = Control.MouseFilterEnum.Ignore };
			_fade.SetAnchorsAndOffsetsPreset(Control.LayoutPreset.FullRect);
			AddChild(_fade);

			_status = MakeLabel(28, new Vector2(24f, 20f));
			_controls = MakeLabel(16, Vector2.Zero);
			_controls.AnchorTop = 1f;
			_controls.AnchorBottom = 1f;
			_controls.OffsetLeft = 24f;
			_controls.OffsetTop = -64f;
			_controls.GrowVertical = Control.GrowDirection.Begin;
			HideAll();
		}

		/// <summary>Shown from the crash until the replay starts.</summary>
		public void ShowFalling()
		{
			_status.Text = FallingText;
			_status.Visible = true;
			_controls.Visible = false;
		}

		/// <summary>Replay position and length, seconds.</summary>
		public void ShowReplay(double elapsed, double length, bool paused)
		{
			_status.Text = $"REPLAY  {elapsed:0.0} / {length:0.0} s{(paused ? "   paused" : string.Empty)}";
			_status.Visible = true;
			_controls.Text = ControlsText;
			_controls.Visible = true;
		}

		/// <summary>Covers the view with black of <paramref name="opacity"/>, 0 clear to 1 black.</summary>
		public void SetFade(float opacity)
		{
			if (_fade == null)
			{
				return;
			}

			float alpha = Mathf.Clamp(opacity, 0f, 1f);
			_fade.Color = new Color(0f, 0f, 0f, alpha);
			_fade.Visible = alpha > 0f;
		}

		/// <summary>Hides the text and the black.</summary>
		public void HideAll()
		{
			if (_status == null)
			{
				return;
			}

			_status.Visible = false;
			_controls.Visible = false;
			SetFade(0f);
		}

		private Label MakeLabel(int fontSize, Vector2 position)
		{
			var label = new Label { Position = position, MouseFilter = Control.MouseFilterEnum.Ignore };
			label.AddThemeFontSizeOverride("font_size", fontSize);
			label.AddThemeColorOverride("font_color", Colors.White);
			label.AddThemeColorOverride("font_outline_color", Colors.Black);
			label.AddThemeConstantOverride("outline_size", 6);
			AddChild(label);
			return label;
		}
	}
}

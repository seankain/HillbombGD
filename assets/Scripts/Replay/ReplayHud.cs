using Godot;

namespace HillBomb3d.Replay
{
	/// <summary>On-screen text for the crash replay: the reset key while the rider falls, and the replay time and controls while it plays.</summary>
	[GlobalClass]
	public partial class ReplayHud : CanvasLayer
	{
		private const string FallingText = "R  reset";
		private const string ControlsText =
			"Hold right mouse  look    W A S D  move    Q E  down/up    Shift  fast    wheel  speed\n"
			+ "P  pause    R  reset";

		private Label _status;
		private Label _controls;

		public override void _Ready()
		{
			ProcessMode = ProcessModeEnum.Always;
			Layer = 10;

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

		public void HideAll()
		{
			if (_status == null)
			{
				return;
			}

			_status.Visible = false;
			_controls.Visible = false;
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

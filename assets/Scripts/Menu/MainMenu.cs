using Godot;

namespace HillBomb3d.Menu
{
	/// <summary>
	/// The main menu, with which the game begins: a street of the game with its traffic and pedestrians, the
	/// skateboarder on the stoop of one of its houses, and the canvas in front. See docs/main-menu.md.
	/// </summary>
	[GlobalClass]
	public partial class MainMenu : Node3D
	{
		// The canvas is laid out for a window of this size and scaled to the actual one.
		private static readonly Vector2I _layoutSize = new(1152, 648);

		private (Window.ContentScaleModeEnum Mode, Window.ContentScaleAspectEnum Aspect, Vector2I Size) _previousScale;

		/// <summary>The street. It is another one every time, with a new seed.</summary>
		[Export] public ChunkCycler Street;

		[Export] public MenuStoop Stoop;

		/// <summary>The scene in which the game is played.</summary>
		[Export(PropertyHint.File, "*.tscn")] public string LevelScene;

		[ExportGroup("Canvas")]
		[Export] public Control Entries;

		[Export] public Button Start;

		[Export] public Button Options;

		[Export] public Button Exit;

		[Export] public OptionsMenu OptionsMenu;

		public override void _EnterTree()
		{
			Window window = GetWindow();
			_previousScale = (window.ContentScaleMode, window.ContentScaleAspect, window.ContentScaleSize);
			window.ContentScaleMode = Window.ContentScaleModeEnum.CanvasItems;
			window.ContentScaleAspect = Window.ContentScaleAspectEnum.Expand;
			window.ContentScaleSize = _layoutSize;
		}

		// The level has a layout of its own.
		public override void _ExitTree()
		{
			Window window = GetWindow();
			(window.ContentScaleMode, window.ContentScaleAspect, window.ContentScaleSize) = _previousScale;
		}

		public override void _Ready()
		{
			Stoop.MoveToStoop(Street.ActiveRunSeed);
			HidePedestrianPaths();

			Start.Pressed += () => GetTree().ChangeSceneToFile(LevelScene);
			Options.Pressed += OpenOptions;
			Exit.Pressed += () => GetTree().Quit();
			OptionsMenu.Closed += CloseOptions;
			FocusUnderMouse();
			Start.GrabFocus();
		}

		// In debug builds the pedestrians draw the path they follow, in the level too.
		private void HidePedestrianPaths()
		{
			foreach (Node agent in Street.FindChildren("*", nameof(NavigationAgent3D), owned: false))
			{
				((NavigationAgent3D)agent).DebugEnabled = false;
			}
		}

		// The mouse moves the focus as the keys do, so that it is always one button that is highlighted.
		private void FocusUnderMouse()
		{
			foreach (Node node in FindChildren("*", nameof(Button)))
			{
				var button = (Button)node;
				button.MouseEntered += () => button.GrabFocus();
			}
		}

		private void OpenOptions()
		{
			Entries.Hide();
			OptionsMenu.Open();
		}

		private void CloseOptions()
		{
			OptionsMenu.Hide();
			Entries.Show();
			Options.GrabFocus();
		}
	}
}

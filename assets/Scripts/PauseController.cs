using Godot;
using HillBomb3d.Replay;

/// <summary>
/// The Pause action pauses the game, and pressed again resumes it. During the pause the view is that of
/// <see cref="FreeCamera"/>, which starts from the view of the game and which the player can move; the
/// camera of the game stays in its place and has the view again afterwards.
/// </summary>
/// <remarks>
/// The crash replay pauses the scene tree for itself. This node does nothing then;
/// <see cref="CrashReplay"/> pauses the playback with the action.
/// </remarks>
public partial class PauseController : Node
{
	[Export] public FreeFlyCamera FreeCamera;

	/// <summary>Shown while the game is paused.</summary>
	[Export] public CanvasLayer Hud;

	private Camera3D _gameCamera;

	/// <summary>True while the player has paused the game.</summary>
	public bool Paused { get; private set; }

	public override void _Ready()
	{
		ProcessMode = ProcessModeEnum.Always;
	}

	public override void _ExitTree()
	{
		// Otherwise the next scene would start paused.
		if (Paused)
		{
			GetTree().Paused = false;
		}
	}

	public override void _UnhandledInput(InputEvent @event)
	{
		if (!@event.IsActionPressed("Pause"))
		{
			return;
		}

		if (Paused)
		{
			Resume();
		}
		else if (!GetTree().Paused)
		{
			Pause();
		}

		GetViewport().SetInputAsHandled();
	}

	private void Pause()
	{
		Paused = true;
		GetTree().Paused = true;
		_gameCamera = GetViewport().GetCamera3D();
		FreeCamera.Begin(_gameCamera);
		Hud.Show();
	}

	private void Resume()
	{
		Hud.Hide();
		FreeCamera.End();
		_gameCamera?.MakeCurrent();
		GetTree().Paused = false;
		Paused = false;
	}
}

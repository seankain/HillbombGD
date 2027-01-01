using Godot;

namespace HillBomb3d.Menu
{
	/// <summary>
	/// The player's settings of the main window. The window itself holds them while the game runs, in the
	/// level too; a file holds them between runs.
	/// </summary>
	public sealed class DisplaySettings
	{
		private const string FilePath = "user://settings.cfg";
		private const string Section = "display";

		private readonly Window _window;

		public DisplaySettings(Window window)
		{
			_window = window;
		}

		public bool Fullscreen
		{
			get => _window.Mode is Window.ModeEnum.Fullscreen or Window.ModeEnum.ExclusiveFullscreen;
			set
			{
				// A window that is maximized stays so.
				if (value != Fullscreen)
				{
					_window.Mode = value ? Window.ModeEnum.ExclusiveFullscreen : Window.ModeEnum.Windowed;
				}
			}
		}

		public bool VSync
		{
			get => DisplayServer.WindowGetVsyncMode() != DisplayServer.VSyncMode.Disabled;
			set => DisplayServer.WindowSetVsyncMode(value ? DisplayServer.VSyncMode.Enabled : DisplayServer.VSyncMode.Disabled);
		}

		/// <summary>Multisample anti-aliasing of the 3D view.</summary>
		public Viewport.Msaa AntiAliasing
		{
			get => _window.Msaa3D;
			set => _window.Msaa3D = value;
		}

		/// <summary>Applies the settings in the file. Those that it does not hold stay as they are.</summary>
		public void Load()
		{
			var file = new ConfigFile();
			if (file.Load(FilePath) != Error.Ok)
			{
				return;
			}

			Fullscreen = file.GetValue(Section, nameof(Fullscreen), Fullscreen).AsBool();
			VSync = file.GetValue(Section, nameof(VSync), VSync).AsBool();
			AntiAliasing = (Viewport.Msaa)file.GetValue(Section, nameof(AntiAliasing), (int)AntiAliasing).AsInt32();
		}

		public void Save()
		{
			var file = new ConfigFile();
			file.SetValue(Section, nameof(Fullscreen), Fullscreen);
			file.SetValue(Section, nameof(VSync), VSync);
			file.SetValue(Section, nameof(AntiAliasing), (int)AntiAliasing);
			Error error = file.Save(FilePath);
			if (error != Error.Ok)
			{
				GD.PushWarning($"The settings could not be saved to {FilePath}: {error}");
			}
		}
	}
}

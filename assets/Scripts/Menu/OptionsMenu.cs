using System;
using Godot;

namespace HillBomb3d.Menu
{
	/// <summary>
	/// The options of the main menu, one button each. A press changes the setting to its next value, which
	/// applies at once and is saved.
	/// </summary>
	[GlobalClass]
	public partial class OptionsMenu : VBoxContainer
	{
		private DisplaySettings _settings;

		[Export] public Button Fullscreen;

		[Export] public Button VSync;

		[Export] public Button AntiAliasing;

		[Export] public Button Back;

		/// <summary>The player leaves the options.</summary>
		public event Action Closed;

		public override void _Ready()
		{
			_settings = new DisplaySettings(GetWindow());
			_settings.Load();

			Fullscreen.Pressed += () => Change(() => _settings.Fullscreen = !_settings.Fullscreen);
			VSync.Pressed += () => Change(() => _settings.VSync = !_settings.VSync);
			AntiAliasing.Pressed += () => Change(() => _settings.AntiAliasing = Next(_settings.AntiAliasing));
			Back.Pressed += () => Closed?.Invoke();
			Hide();
		}

		public override void _UnhandledInput(InputEvent @event)
		{
			if (Visible && @event.IsActionPressed("ui_cancel"))
			{
				GetViewport().SetInputAsHandled();
				Closed?.Invoke();
			}
		}

		/// <summary>Shows the options with the current settings.</summary>
		public void Open()
		{
			ShowSettings();
			Show();
			Fullscreen.GrabFocus();
		}

		private void Change(Action change)
		{
			change();
			_settings.Save();
			ShowSettings();
		}

		private void ShowSettings()
		{
			Fullscreen.Text = $"Fullscreen: {OnOrOff(_settings.Fullscreen)}";
			VSync.Text = $"VSync: {OnOrOff(_settings.VSync)}";
			AntiAliasing.Text = _settings.AntiAliasing == Viewport.Msaa.Disabled
				? $"Anti-aliasing: {OnOrOff(false)}"
				: $"Anti-aliasing: {1 << (int)_settings.AntiAliasing}x";
		}

		private static string OnOrOff(bool on)
		{
			return on ? "On" : "Off";
		}

		private static Viewport.Msaa Next(Viewport.Msaa value)
		{
			return (Viewport.Msaa)(((int)value + 1) % (int)Viewport.Msaa.Max);
		}
	}
}

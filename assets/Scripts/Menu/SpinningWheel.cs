using Godot;

namespace HillBomb3d.Menu
{
	/// <summary>
	/// A skateboard wheel on the canvas. Every click on it adds speed to its spin, which runs down slowly.
	/// The control shows the picture of <see cref="View"/>, a 3D scene of its own. See docs/main-menu.md.
	/// </summary>
	[GlobalClass]
	public partial class SpinningWheel : TextureRect
	{
		private static readonly StringName _sweepParameter = "sweep";

		private WheelSpin _spin;
		private float _angle;

		/// <summary>Draws the wheel, which fills the picture.</summary>
		[Export] public SubViewport View;

		/// <summary>Turns about its x axis, which is the axle of the model and points to the camera.</summary>
		[Export] public Node3D Wheel;

		/// <summary>The material of the model, with skateboard_wheel.gdshader.</summary>
		[Export] public ShaderMaterial Surface;

		/// <summary>Speed that a click adds, rad/s.</summary>
		[Export] public float ClickSpeed = 4f;

		/// <summary>Speed at which further clicks add nothing, rad/s.</summary>
		[Export] public float MaxSpeed = 30f;

		/// <summary>Speed that the wheel loses in a second, rad/s².</summary>
		[Export] public float Friction = 1.5f;

		/// <summary>Current speed of the wheel, rad/s.</summary>
		public float Speed => _spin.Speed;

		public override void _Ready()
		{
			_spin = new WheelSpin(ClickSpeed, MaxSpeed, Friction);
			Texture = View.GetTexture();
		}

		public override void _Process(double delta)
		{
			// As many pixels as the wheel covers on the screen, where the canvas may be scaled.
			View.Size = (Vector2I)(Size * GetViewport().GetStretchTransform().Scale).Round();

			// Clockwise, as a wheel that rolls to the right.
			float turned = _spin.Advance((float)delta);
			_angle = Mathf.PosMod(_angle - turned, Mathf.Tau);
			Wheel.Rotation = new Vector3(_angle, 0f, 0f);
			Surface.SetShaderParameter(_sweepParameter, turned);
		}

		public override void _GuiInput(InputEvent @event)
		{
			if (@event is InputEventMouseButton { ButtonIndex: MouseButton.Left, Pressed: true })
			{
				_spin.Push();
				AcceptEvent();
			}
		}

		// The outline of the wheel is close to the ellipse that touches the edges of the picture.
		public override bool _HasPoint(Vector2 point)
		{
			return ((2f * point / Size) - Vector2.One).LengthSquared() <= 1f;
		}
	}
}

using Godot;

namespace HillBomb3d.Pedestrians
{
	/// <summary>The colours of one pedestrian, see <see cref="MobileNpc.Paint"/>.</summary>
	/// <param name="Hair">Also of the eyebrows, which are darker.</param>
	/// <param name="Top">The hooded sweatshirt of the man and the jacket of the woman.</param>
	/// <param name="Shirt">What the top leaves open at the neck and, on the woman, in front.</param>
	public readonly record struct PedestrianColors(
		Color Skin, Color Hair, Color Eyes, Color Top, Color Shirt, Color Trousers, Color Shoes);

	/// <summary>
	/// Colours from which pedestrians draw theirs. Each colour of a list is equally likely; one that is
	/// listed twice is twice as likely. See docs/pedestrians.md.
	/// </summary>
	[GlobalClass]
	public partial class PedestrianPalette : Resource
	{
		[Export]
		public Color[] Skins { get; set; } = [];

		[Export]
		public Color[] Hairs { get; set; } = [];

		[Export]
		public Color[] Eyes { get; set; } = [];

		[Export]
		public Color[] Tops { get; set; } = [];

		[Export]
		public Color[] Shirts { get; set; } = [];

		[Export]
		public Color[] Trousers { get; set; } = [];

		[Export]
		public Color[] Shoes { get; set; } = [];

		/// <summary>Draws the colours of a pedestrian, each independently of the others.</summary>
		public PedestrianColors Draw(RandomNumberGenerator rng)
		{
			return new PedestrianColors(
				Pick(Skins, rng), Pick(Hairs, rng), Pick(Eyes, rng), Pick(Tops, rng), Pick(Shirts, rng), Pick(Trousers, rng), Pick(Shoes, rng));
		}

		private static Color Pick(Color[] colors, RandomNumberGenerator rng)
		{
			return colors.Length == 0 ? Godot.Colors.White : colors[rng.RandiRange(0, colors.Length - 1)];
		}
	}
}

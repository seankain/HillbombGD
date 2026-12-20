using Godot;
using HillBomb3d.Board.Physics;

namespace HillBomb3d.Board
{
	/// <summary>
	/// Skateboard equipment as an editable resource: truck tightness, bushing hardness, wheel
	/// hardness and truck geometry. <see cref="ToSetup"/> converts it to the
	/// <see cref="SkateboardSetup"/> that <see cref="SkateboardMotion"/> uses; see there for the
	/// derived steer angles, rates and grip.
	/// </summary>
	[GlobalClass]
	public partial class SkateboardSetupResource : Resource
	{
		/// <summary>
		/// 0 = loose, 1 = tight. Sets the maximum deck tilt (15° loose to 5° tight) and through the
		/// truck geometry the maximum steer angle and the minimum turn radius. Tighter trucks also
		/// raise the speed at which speed wobble starts.
		/// </summary>
		[Export(PropertyHint.Range, "0,1,0.01")]
		public float TruckTightness { get; set; } = SkateboardSetup.Street.TruckTightness;

		/// <summary>
		/// Bushing durometer, Shore A. Sets the turning rate: soft bushings tilt the deck into a turn
		/// quickly and return it to centre slowly, hard bushings the reverse. Harder bushings also
		/// raise the speed at which speed wobble starts.
		/// </summary>
		[Export(PropertyHint.Range, "78,100,1,suffix:A")]
		public float BushingHardness { get; set; } = SkateboardSetup.Street.BushingHardness;

		/// <summary>
		/// Wheel durometer, Shore A. Sets the grip: soft wheels hold more side force before they
		/// slide, hard wheels break loose earlier and slide further.
		/// </summary>
		[Export(PropertyHint.Range, "78,101,1,suffix:A")]
		public float WheelHardness { get; set; } = SkateboardSetup.Street.WheelHardness;

		/// <summary>Front truck pivot axis angle above the deck, degrees.</summary>
		[Export(PropertyHint.Range, "1,85,0.5,suffix:°")]
		public float FrontPivotAngleDeg { get; set; } = SkateboardSetup.Street.FrontPivotAngleDeg;

		/// <summary>Rear truck pivot axis angle above the deck, degrees.</summary>
		[Export(PropertyHint.Range, "1,85,0.5,suffix:°")]
		public float RearPivotAngleDeg { get; set; } = SkateboardSetup.Street.RearPivotAngleDeg;

		/// <summary>Front to rear axle distance, metres.</summary>
		[Export(PropertyHint.Range, "0.2,1.2,0.01,suffix:m")]
		public float Wheelbase { get; set; } = SkateboardSetup.Street.Wheelbase;

		/// <summary>The setup the physics model uses; out-of-range values are clamped.</summary>
		public SkateboardSetup ToSetup()
		{
			return new SkateboardSetup(
				TruckTightness,
				BushingHardness,
				WheelHardness,
				FrontPivotAngleDeg,
				RearPivotAngleDeg,
				Wheelbase);
		}
	}
}

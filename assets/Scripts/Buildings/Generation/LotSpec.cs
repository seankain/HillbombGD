using System;

namespace HillBomb3d.Buildings.Generation
{
	/// <summary>
	/// A building lot in its own frame: origin at the centre of the front lot
	/// line at sidewalk grade, +Z toward the street, +X along the street, +Y up;
	/// metres. The sidewalk height along the front lot line is
	/// <see cref="GroundAt"/>(x) = tan(<see cref="GradeDegrees"/>) · x.
	/// </summary>
	public readonly struct LotSpec
	{
		public LotSpec(double width, double depth, double gradeDegrees, ArchetypeMask archetypes = ArchetypeMask.All, bool allowGarage = true)
		{
			Width = width;
			Depth = depth;
			GradeDegrees = gradeDegrees;
			Archetypes = archetypes;
			AllowGarage = allowGarage;
			// Same expression as the prototype's groundAt, so both get the same slope.
			Slope = Math.Tan(gradeDegrees * Math.PI / 180);
		}

		/// <summary>Facade width, measured horizontally.</summary>
		public double Width { get; }

		/// <summary>Massing depth behind the facade plane.</summary>
		public double Depth { get; }

		/// <summary>Sidewalk grade along +X; positive means the sidewalk rises toward +X.</summary>
		public double GradeDegrees { get; }

		public ArchetypeMask Archetypes { get; }

		public bool AllowGarage { get; }

		/// <summary>tan(<see cref="GradeDegrees"/>): sidewalk rise per metre along +X.</summary>
		public double Slope { get; }

		/// <summary>Sidewalk height at <paramref name="x"/> along the front lot line.</summary>
		public double GroundAt(double x)
		{
			return Slope * x;
		}

		/// <summary>Throws <see cref="ArgumentOutOfRangeException"/> for a lot the generator cannot use.</summary>
		public void Validate()
		{
			if (!(Width > 0.0) || double.IsInfinity(Width))
			{
				throw new ArgumentOutOfRangeException(nameof(Width), Width, "Lot width must be positive and finite.");
			}

			if (!(Depth > 0.0) || double.IsInfinity(Depth))
			{
				throw new ArgumentOutOfRangeException(nameof(Depth), Depth, "Lot depth must be positive and finite.");
			}

			if (!(Math.Abs(GradeDegrees) < 60.0))
			{
				throw new ArgumentOutOfRangeException(nameof(GradeDegrees), GradeDegrees, "Lot grade must be within ±60 degrees.");
			}
		}
	}
}

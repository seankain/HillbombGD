using System;
using System.Collections.Generic;
using System.Globalization;

namespace HillBomb3d.Buildings.Generation
{
	/// <summary>
	/// Checks a blueprint against invariants 1 to 5 of
	/// <c>docs/procedural-houses-design.md</c> ("Invariants"). A port of
	/// <c>checkBlueprint</c> in <c>tools/house-grammar-prototype/grammar.js</c>
	/// with the same tolerances and the same facade sample grid.
	/// </summary>
	public static class HouseBlueprintValidator
	{
		private const double LotEdgeTolerance = 1e-3;
		private const double Tolerance = 1e-6;
		private const double LowestTreadBelowThreshold = 0.349;
		private const double MaxBuriedStair = 0.6;
		private const double MaxGarageGradeOffset = 0.62;
		private const double MainFloorClearance = 0.6;
		private const double SampleStep = 0.1;
		private const double SampleOffset = 0.05;

		/// <summary>Returns one message per violated invariant; empty when the blueprint is valid.</summary>
		public static List<string> Validate(in LotSpec lot, HouseBlueprint blueprint)
		{
			var errors = new List<string>();
			Validate(lot, blueprint, errors);
			return errors;
		}

		/// <summary>Appends one message per violated invariant to <paramref name="errors"/>.</summary>
		public static void Validate(in LotSpec lot, HouseBlueprint blueprint, List<string> errors)
		{
			ArgumentNullException.ThrowIfNull(blueprint);
			ArgumentNullException.ThrowIfNull(errors);

			double width = lot.Width;

			// 1. Every piece lies within the lot width.
			for (int i = 0; i < blueprint.Pieces.Count; i++)
			{
				PiecePlacement piece = blueprint.Pieces[i];
				if (piece.Piece == PieceId.Cube)
				{
					continue;
				}

				double halfExtent = piece.Piece switch
				{
					PieceId.Bay => HouseModules.BayWidth / 2,
					PieceId.Garage => HouseModules.GarageWidth / 2,
					PieceId.Door => HouseModules.DoorWidth / 2,
					_ => 0.0,
				};
				if ((Math.Abs(piece.X) + halfExtent) > ((width / 2) + LotEdgeTolerance))
				{
					errors.Add(Format($"{piece.Piece} at x={piece.X:F2} exceeds lot half-width {width / 2}"));
				}
			}

			// 2. Entry plinths reach the grade; 3. garages follow the grade and stay below F1.
			for (int i = 0; i < blueprint.GroundModules.Count; i++)
			{
				GroundModule module = blueprint.GroundModules[i];
				if (module.Kind == GroundModuleKind.Entry)
				{
					if (module.Base > (module.GroundLow + Tolerance))
					{
						errors.Add(Format($"entry plinth floats: base {module.Base:F2} > ground {module.GroundLow:F2}"));
					}

					double lowestTread = module.Base + HouseModules.DoorBelow - LowestTreadBelowThreshold;
					if ((module.GroundHigh - lowestTread) > MaxBuriedStair)
					{
						errors.Add(Format($"entry stair buried {module.GroundHigh - lowestTread:F2} m"));
					}
				}
				else if (module.Kind == GroundModuleKind.Garage)
				{
					if (Math.Max(module.GroundHigh - module.Base, module.Base - module.GroundLow) > MaxGarageGradeOffset)
					{
						errors.Add(Format($"garage off grade {module.GroundHigh - module.Base:F2}"));
					}

					if (module.Top > (blueprint.MainFloor + Tolerance))
					{
						errors.Add("garage intrudes into storey 1");
					}
				}
			}

			// 4. Main floor clearance above the highest facade grade.
			if (blueprint.MainFloor < (Math.Max(lot.GroundAt(-width / 2), lot.GroundAt(width / 2)) + MainFloorClearance - Tolerance))
			{
				errors.Add("main floor too low");
			}

			// 5. Every facade point between the grade and the roof line lies in
			// exactly one massing tile or opening (strictly inside; 0.1 m grid).
			var rects = new List<FacadeRect>();
			for (int i = 0; i < blueprint.Pieces.Count; i++)
			{
				PiecePlacement piece = blueprint.Pieces[i];
				if (piece.Role == PieceRole.Massing)
				{
					rects.Add(new FacadeRect(piece.X - piece.ScaleX, piece.X + piece.ScaleX, piece.Y - piece.ScaleY, piece.Y + piece.ScaleY));
				}
			}

			for (int i = 0; i < blueprint.Openings.Count; i++)
			{
				rects.Add(blueprint.Openings[i]);
			}

			var column = new List<FacadeRect>();
			int bad = 0;
			for (double x = (-width / 2) + SampleOffset; x < (width / 2); x += SampleStep)
			{
				column.Clear();
				for (int i = 0; i < rects.Count; i++)
				{
					if ((x > rects[i].X0) && (x < rects[i].X1))
					{
						column.Add(rects[i]);
					}
				}

				for (double y = lot.GroundAt(x) + SampleOffset; y < blueprint.RoofLine; y += SampleStep)
				{
					int covering = 0;
					for (int i = 0; i < column.Count; i++)
					{
						if ((y > column[i].Y0) && (y < column[i].Y1))
						{
							covering++;
						}
					}

					if (covering != 1)
					{
						bad++;
					}
				}
			}

			if (bad > 0)
			{
				errors.Add(Format($"facade coverage errors at {bad} sample points"));
			}
		}

		private static string Format(FormattableString message)
		{
			return message.ToString(CultureInfo.InvariantCulture);
		}
	}
}

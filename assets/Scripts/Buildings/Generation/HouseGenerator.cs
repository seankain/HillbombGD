using System;
using System.Collections.Generic;

namespace HillBomb3d.Buildings.Generation
{
	/// <summary>
	/// Builds the blueprint of one San Francisco style house for a lot and a seed,
	/// following the facade grammar of <c>docs/procedural-houses-design.md</c>.
	/// A port of <c>generateHouse</c> in <c>tools/house-grammar-prototype/grammar.js</c>:
	/// random numbers are drawn in the same order and the arithmetic is the same,
	/// so both produce the same blueprint for the same lot and seed.
	/// </summary>
	/// <remarks>
	/// Holds scratch buffers: use one instance per thread. Generation allocates
	/// nothing once the buffers and the blueprint's lists have grown.
	/// </remarks>
	public sealed class HouseGenerator
	{
		// Variant fit and flat-lot tolerances.
		private const double WidthTolerance = 1e-6;
		private const double FlatSlope = 1e-6;
		private const double FlatLotDownhillChance = 0.5;

		// Ground storey and main floor.
		private const double MainFloorClearance = 0.6;
		private const double FoundationBelowGrade = 0.6;
		private const double EntryPlinthBelowGrade = 0.05;
		private const double StoopClearance = 0.03;

		// Massing tiles.
		private const double StripFoundationDepth = 0.3;
		private const double MaxStripWidth = 2.0;
		private const double MinTileSize = 1e-4;
		private const double ParapetHalfThickness = 0.15;

		// Windows.
		private const double BasementPairMinWidth = 3.6;
		private const double BasementPairOffset = 0.9;
		private const double WindowHalfWidth = 0.55;
		private const double WindowFrameBelowSill = 0.055;
		private const double WindowGroundClearance = 0.15;
		private const double PairedWindowMinWidth = 2.6;
		private const double PairedWindowOffset = 0.7;
		private const double BaySideOffsetX = 1.5;
		private const double BaySideOffsetZ = 0.5;

		// Fire escapes.
		private const double FireEscapeRaise = 0.05;
		private const double FireEscapeOffsetZ = 0.53;

		// Cornice and belt course.
		private const double CorniceDropPerScale = 0.35;
		private const double BeltCourseDrop = 0.2;
		private const double BeltCourseScale = 0.8;
		private const double MinDentilRun = 0.3;
		private const double Sqrt2 = 1.4142135623730951;

		private readonly List<int> _allowedArchetypes = new();
		private readonly List<int> _fittingVariants = new();
		private readonly List<double> _cuts = new();
		private readonly List<double> _stripEdges = new();
		private readonly List<FacadeRect> _tiles = new();
		private readonly List<double> _bayXs = new();
		private readonly List<double> _flatRuns = new();
		private double[] _weights = new double[16];
		private double[] _gaps = new double[8];
		private HouseRandom _rng;

		/// <param name="style">Grammar parameters; validated here and not copied, so do not change it afterwards.</param>
		public HouseGenerator(HouseStyle style)
		{
			ArgumentNullException.ThrowIfNull(style);
			style.Validate();
			Style = style;
		}

		public HouseStyle Style { get; }

		/// <summary>
		/// Clears <paramref name="result"/> and fills it with the house for
		/// <paramref name="lot"/> and <paramref name="seed"/>.
		/// </summary>
		/// <exception cref="ArgumentOutOfRangeException">The lot's width, depth or grade is out of range.</exception>
		/// <exception cref="ArgumentException">No allowed archetype has a facade variant that fits the lot width; <paramref name="result"/> is left cleared.</exception>
		public void Generate(in LotSpec lot, uint seed, HouseBlueprint result)
		{
			ArgumentNullException.ThrowIfNull(result);
			lot.Validate();
			result.Clear();
			_rng = new HouseRandom(seed);
			double width = lot.Width;
			List<FacadeColumn> columns = result.ColumnList;
			List<GroundModule> ground = result.GroundModuleList;
			List<FacadeRect> openings = result.OpeningList;
			List<PiecePlacement> pieces = result.PieceList;
			List<BoxCollider> colliders = result.ColliderList;

			// 1. Archetype: weighted among the allowed archetypes with at least one
			// fitting facade variant.
			IReadOnlyList<ArchetypeStyle> archetypes = Style.Archetypes;
			_allowedArchetypes.Clear();
			for (int i = 0; i < archetypes.Count; i++)
			{
				ArchetypeStyle candidate = archetypes[i];
				if (!lot.Archetypes.Allows(candidate.Archetype) || (width > candidate.MaxWidth))
				{
					continue;
				}

				if (CollectFittingVariants(candidate, width) > 0)
				{
					_allowedArchetypes.Add(i);
				}
			}

			if (_allowedArchetypes.Count == 0)
			{
				// Without a parameter name, which .NET would append to the message that BuildingLot
				// and ChunkBuildings show as a configuration warning.
				throw new ArgumentException($"No allowed archetype has a facade variant that fits a lot {width} m wide.");
			}

			EnsureCapacity(ref _weights, _allowedArchetypes.Count);
			for (int i = 0; i < _allowedArchetypes.Count; i++)
			{
				_weights[i] = archetypes[_allowedArchetypes[i]].Weight;
			}

			ArchetypeStyle archetype = archetypes[_allowedArchetypes[_rng.WeightedIndex(new ReadOnlySpan<double>(_weights, 0, _allowedArchetypes.Count))]];

			// 2. Columns from the downhill end; flat lots start from a random end.
			double slope = lot.Slope;
			int downhillSign = slope > FlatSlope ? -1 : (slope < -FlatSlope ? 1 : (_rng.Chance(FlatLotDownhillChance) ? -1 : 1));
			CollectFittingVariants(archetype, width);
			int variantIndex = _fittingVariants[_rng.Index(_fittingVariants.Count)];
			IReadOnlyList<ColumnKind> kinds = archetype.Variants[variantIndex];
			double slack = width - Style.VariantMinWidth(kinds);
			int gapCount = kinds.Count + 1;
			EnsureCapacity(ref _gaps, gapCount);
			for (int i = 0; i < gapCount; i++)
			{
				_gaps[i] = _rng.Range(Style.MinPierShare, Style.MaxPierShare);
			}

			double shareSum = 0.0;
			for (int i = 0; i < gapCount; i++)
			{
				shareSum += _gaps[i];
			}

			for (int i = 0; i < gapCount; i++)
			{
				_gaps[i] = slack * _gaps[i] / shareSum;
			}

			double cursor = _gaps[0];
			for (int i = 0; i < kinds.Count; i++)
			{
				double columnWidth = Style.ColumnWidth(kinds[i]);
				double along = cursor + (columnWidth / 2);
				double x = downhillSign < 0 ? (-width / 2) + along : (width / 2) - along;
				columns.Add(new FacadeColumn(kinds[i], x, columnWidth));
				cursor += columnWidth + _gaps[i + 1];
			}

			// 3. House parameters.
			int upper = _rng.RangeInt(archetype.MinUpperStoreys, archetype.MaxUpperStoreys);
			double parapet = _rng.Chance(Style.NoParapetChance) ? 0.0 : _rng.Range(archetype.MinParapet, archetype.MaxParapet);
			double depth = lot.Depth;
			int paintIndex = DrawPaintScheme();
			double corniceScale = Style.CorniceScales[_rng.Index(Style.CorniceScales.Count)];
			PieceId cornicePiece = _rng.Chance(Style.SmallDentilChance) ? PieceId.DentilSmall : PieceId.Dentil;
			bool beltCourse = _rng.Chance(Style.BeltCourseChance);
			bool pairedWindows = _rng.Chance(Style.PairedWindowsChance);

			// 4. Ground storey modules. On a grade only the downhill-most bay column
			// may hold a garage; on a flat lot every bay column may.
			bool flat = Math.Abs(slope) < FlatSlope;
			bool firstBayDone = false;
			double mainFloor = double.NegativeInfinity;
			for (int i = 0; i < columns.Count; i++)
			{
				FacadeColumn column = columns[i];
				double groundA = lot.GroundAt(column.X - (column.Width / 2));
				double groundB = lot.GroundAt(column.X + (column.Width / 2));
				double groundLow = Math.Min(groundA, groundB);
				double groundHigh = Math.Max(groundA, groundB);
				GroundModule module;
				if (column.Kind == ColumnKind.Bay)
				{
					bool garageAllowed = lot.AllowGarage && (flat || !firstBayDone);
					firstBayDone = true;
					if (garageAllowed && _rng.Chance(archetype.GarageChance))
					{
						double groundCenter = lot.GroundAt(column.X);
						module = new GroundModule(GroundModuleKind.Garage, i, column.X, groundCenter, groundCenter + HouseModules.GarageHeight, groundLow, groundHigh);
					}
					else
					{
						module = new GroundModule(GroundModuleKind.Basement, i, column.X, groundHigh, groundHigh, groundLow, groundHigh);
					}
				}
				else if (column.Kind == ColumnKind.Entry)
				{
					// Plinth bottom below the column's lowest grade, so the stair never floats.
					double plinth = groundLow - EntryPlinthBelowGrade;
					module = new GroundModule(GroundModuleKind.Entry, i, column.X, plinth, plinth + HouseModules.DoorBelow + HouseModules.DoorHeight, groundLow, groundHigh);
				}
				else
				{
					module = new GroundModule(GroundModuleKind.Basement, i, column.X, groundHigh, groundHigh, groundLow, groundHigh);
				}

				ground.Add(module);
				mainFloor = Math.Max(mainFloor, module.Top);
			}

			double facadeA = lot.GroundAt(-width / 2);
			double facadeB = lot.GroundAt(width / 2);
			double facadeLow = Math.Min(facadeA, facadeB);
			double facadeHigh = Math.Max(facadeA, facadeB);
			mainFloor = Math.Max(mainFloor, facadeHigh + MainFloorClearance);
			double roofLine = mainFloor + (upper * HouseModules.Storey);

			// 5. Massing tiles around the garage and door openings, one collision
			// box for the whole massing, and the parapet.
			for (int i = 0; i < ground.Count; i++)
			{
				GroundModule module = ground[i];
				if (module.Kind == GroundModuleKind.Garage)
				{
					openings.Add(new FacadeRect(module.X - (HouseModules.GarageWidth / 2), module.X + (HouseModules.GarageWidth / 2), module.Base, module.Base + HouseModules.GarageHeight));
				}
				else if (module.Kind == GroundModuleKind.Entry)
				{
					double threshold = module.Base + HouseModules.DoorBelow;
					openings.Add(new FacadeRect(module.X - (HouseModules.DoorWidth / 2), module.X + (HouseModules.DoorWidth / 2), threshold, threshold + HouseModules.DoorHeight));
				}
			}

			TileMassing(lot, -width / 2, width / 2, roofLine, openings, _tiles);
			for (int i = 0; i < _tiles.Count; i++)
			{
				FacadeRect tile = _tiles[i];
				pieces.Add(new PiecePlacement(PieceId.Cube, PieceRole.Massing, (tile.X0 + tile.X1) / 2, (tile.Y0 + tile.Y1) / 2, -depth / 2, 0.0, (tile.X1 - tile.X0) / 2, (tile.Y1 - tile.Y0) / 2, depth / 2));
			}

			double bottom = facadeLow - FoundationBelowGrade;
			colliders.Add(new BoxCollider(ColliderKind.Massing, 0.0, (bottom + roofLine) / 2, -depth / 2, width, roofLine - bottom, depth));
			if (parapet > 0.0)
			{
				pieces.Add(new PiecePlacement(PieceId.Cube, PieceRole.Parapet, 0.0, roofLine + (parapet / 2), -ParapetHalfThickness, 0.0, width / 2, parapet / 2, ParapetHalfThickness));
			}

			// 6. Ground storey pieces.
			for (int i = 0; i < ground.Count; i++)
			{
				GroundModule module = ground[i];
				double x = module.X;
				if (module.Kind == GroundModuleKind.Garage)
				{
					AddDetail(pieces, PieceId.Garage, x, module.Base, 0.0, 0.0);
				}
				else if (module.Kind == GroundModuleKind.Entry)
				{
					AddDetail(pieces, PieceId.Door, x, module.Base + HouseModules.DoorBelow, 0.0, 0.0);
					colliders.Add(new BoxCollider(ColliderKind.Stoop, x, module.Base + ((HouseModules.DoorBelow + StoopClearance) / 2), HouseModules.DoorProjection / 2, HouseModules.DoorWidth, HouseModules.DoorBelow + StoopClearance, HouseModules.DoorProjection));
				}
				else
				{
					// Windows in the storey below F1 where the frame clears the grade.
					double sill = mainFloor - HouseModules.Storey + HouseModules.WindowSill;
					if (columns[module.Column].Width >= BasementPairMinWidth)
					{
						AddBasementWindow(lot, pieces, x - BasementPairOffset, sill);
						AddBasementWindow(lot, pieces, x + BasementPairOffset, sill);
					}
					else
					{
						AddBasementWindow(lot, pieces, x, sill);
					}
				}
			}

			// 7. Upper storeys. One collision box per bay stack, from F1 to the roof line.
			for (int i = 0; i < columns.Count; i++)
			{
				if (columns[i].Kind == ColumnKind.Bay)
				{
					colliders.Add(new BoxCollider(ColliderKind.BayStack, columns[i].X, (mainFloor + roofLine) / 2, HouseModules.BayDepth / 2, HouseModules.BayWidth, roofLine - mainFloor, HouseModules.BayDepth));
				}
			}

			for (int storey = 0; storey < upper; storey++)
			{
				double floor = mainFloor + (storey * HouseModules.Storey);
				double windowY = floor + HouseModules.WindowSill;
				for (int i = 0; i < columns.Count; i++)
				{
					FacadeColumn column = columns[i];
					if (column.Kind == ColumnKind.Bay)
					{
						// Bay, front window, then the two 45 degree side windows.
						AddDetail(pieces, PieceId.Bay, column.X, floor, 0.0, 0.0);
						AddDetail(pieces, PieceId.Window, column.X, windowY, HouseModules.BayDepth, 0.0);
						AddDetail(pieces, PieceId.Window, column.X - BaySideOffsetX, windowY, BaySideOffsetZ, -Math.PI / 4);
						AddDetail(pieces, PieceId.Window, column.X + BaySideOffsetX, windowY, BaySideOffsetZ, Math.PI / 4);
					}
					else if (((column.Kind == ColumnKind.Fire) || pairedWindows) && (column.Width >= PairedWindowMinWidth))
					{
						AddDetail(pieces, PieceId.Window, column.X - PairedWindowOffset, windowY, 0.0, 0.0);
						AddDetail(pieces, PieceId.Window, column.X + PairedWindowOffset, windowY, 0.0, 0.0);
					}
					else
					{
						AddDetail(pieces, PieceId.Window, column.X, windowY, 0.0, 0.0);
					}
				}

				for (int i = 0; i < columns.Count; i++)
				{
					if (columns[i].Kind == ColumnKind.Fire)
					{
						PieceId fireEscape = storey == 0 ? PieceId.FireEscapeTop : PieceId.FireEscape;
						AddDetail(pieces, fireEscape, columns[i].X, floor - HouseModules.FireEscapePlatform + FireEscapeRaise, FireEscapeOffsetZ, 0.0);
					}
				}
			}

			// 8. Cornice across the flat facade runs between bays and around each
			// bay; belt course across the flat runs.
			double corniceY = roofLine - (CorniceDropPerScale * corniceScale);
			_bayXs.Clear();
			for (int i = 0; i < columns.Count; i++)
			{
				if (columns[i].Kind == ColumnKind.Bay)
				{
					_bayXs.Add(columns[i].X);
				}
			}

			_bayXs.Sort();
			_flatRuns.Clear();
			double runStart = -width / 2;
			for (int i = 0; i < _bayXs.Count; i++)
			{
				_flatRuns.Add(runStart);
				_flatRuns.Add(_bayXs[i] - (HouseModules.BayWidth / 2));
				runStart = _bayXs[i] + (HouseModules.BayWidth / 2);
			}

			_flatRuns.Add(runStart);
			_flatRuns.Add(width / 2);
			for (int i = 0; i < _flatRuns.Count; i += 2)
			{
				AddDentilRun(pieces, cornicePiece, _flatRuns[i], _flatRuns[i + 1], corniceY, 0.0, corniceScale);
			}

			for (int i = 0; i < _bayXs.Count; i++)
			{
				double x = _bayXs[i];
				AddDentilRun(pieces, cornicePiece, x - (HouseModules.BayFront / 2), x + (HouseModules.BayFront / 2), corniceY, HouseModules.BayDepth, corniceScale);
				AddDentilSegment(pieces, cornicePiece, x - BaySideOffsetX, corniceY, BaySideOffsetZ, -Math.PI / 4, Sqrt2, corniceScale);
				AddDentilSegment(pieces, cornicePiece, x + BaySideOffsetX, corniceY, BaySideOffsetZ, Math.PI / 4, Sqrt2, corniceScale);
			}

			if (beltCourse)
			{
				double beltY = mainFloor - BeltCourseDrop;
				for (int i = 0; i < _flatRuns.Count; i += 2)
				{
					AddDentilRun(pieces, PieceId.Dentil, _flatRuns[i], _flatRuns[i + 1], beltY, 0.0, BeltCourseScale);
				}
			}

			result.Seed = seed;
			result.Archetype = archetype.Archetype;
			result.VariantIndex = variantIndex;
			result.DownhillSign = downhillSign;
			result.UpperStoreys = upper;
			result.Parapet = parapet;
			result.Depth = depth;
			result.PaintSchemeIndex = paintIndex;
			result.Paint = Style.PaintSchemes[paintIndex];
			result.CorniceScale = corniceScale;
			result.CornicePiece = cornicePiece;
			result.HasBeltCourse = beltCourse;
			result.HasPairedWindows = pairedWindows;
			result.MainFloor = mainFloor;
			result.RoofLine = roofLine;
			result.Top = roofLine + parapet;
			result.Bottom = bottom;
		}

		/// <summary>
		/// Tiles the facade between the grade and <paramref name="y1"/> over
		/// [<paramref name="x0"/>, <paramref name="x1"/>] with rectangles, leaving
		/// the non-overlapping <paramref name="openings"/> free. Strips are cut at
		/// the opening edges and are at most 2.0 m wide; each starts 0.3 m below the
		/// lowest grade under it. A strip under an opening gets a rectangle below
		/// and one above it. Prototype: <c>tileMassing</c>.
		/// </summary>
		internal void TileMassing(in LotSpec lot, double x0, double x1, double y1, List<FacadeRect> openings, List<FacadeRect> tiles)
		{
			tiles.Clear();
			_cuts.Clear();
			AddCut(x0, x0, x1);
			AddCut(x1, x0, x1);
			for (int i = 0; i < openings.Count; i++)
			{
				AddCut(openings[i].X0, x0, x1);
				AddCut(openings[i].X1, x0, x1);
			}

			_cuts.Sort();
			_stripEdges.Clear();
			for (int i = 0; i < _cuts.Count; i++)
			{
				if (i > 0)
				{
					double a = _cuts[i - 1];
					double b = _cuts[i];
					int n = (int)Math.Ceiling(((b - a) / MaxStripWidth) - 1e-9);
					for (int k = 1; k < n; k++)
					{
						_stripEdges.Add(a + ((b - a) * k / n));
					}
				}

				_stripEdges.Add(_cuts[i]);
			}

			for (int i = 0; (i + 1) < _stripEdges.Count; i++)
			{
				double a = _stripEdges[i];
				double b = _stripEdges[i + 1];
				if ((b - a) < MinTileSize)
				{
					continue;
				}

				double y0 = Math.Min(lot.GroundAt(a), lot.GroundAt(b)) - StripFoundationDepth;
				double mid = (a + b) / 2;
				int opening = FindOpening(openings, mid);
				if (opening < 0)
				{
					tiles.Add(new FacadeRect(a, b, y0, y1));
					continue;
				}

				FacadeRect o = openings[opening];
				if ((o.Y0 - y0) > MinTileSize)
				{
					tiles.Add(new FacadeRect(a, b, y0, o.Y0));
				}

				if ((y1 - o.Y1) > MinTileSize)
				{
					tiles.Add(new FacadeRect(a, b, o.Y1, y1));
				}
			}
		}

		private static int FindOpening(List<FacadeRect> openings, double x)
		{
			for (int i = 0; i < openings.Count; i++)
			{
				if ((x > openings[i].X0) && (x < openings[i].X1))
				{
					return i;
				}
			}

			return -1;
		}

		private static void AddDetail(List<PiecePlacement> pieces, PieceId piece, double x, double y, double z, double yaw)
		{
			pieces.Add(new PiecePlacement(piece, PieceRole.Detail, x, y, z, yaw, 1.0, 1.0, 1.0));
		}

		private static void AddBasementWindow(in LotSpec lot, List<PiecePlacement> pieces, double x, double sill)
		{
			double groundHere = Math.Max(lot.GroundAt(x - WindowHalfWidth), lot.GroundAt(x + WindowHalfWidth));
			if ((sill - WindowFrameBelowSill) >= (groundHere + WindowGroundClearance))
			{
				AddDetail(pieces, PieceId.Window, x, sill, 0.0, 0.0);
			}
		}

		/// <summary>Segments of equal length, about 2.0 m each, across [x0, x1]; runs under 0.3 m get none.</summary>
		private static void AddDentilRun(List<PiecePlacement> pieces, PieceId piece, double x0, double x1, double y, double z, double scaleY)
		{
			double run = x1 - x0;
			if (run < MinDentilRun)
			{
				return;
			}

			// The prototype's Math.round rounds halves up; the run is positive, so away from zero is the same.
			int n = Math.Max(1, (int)Math.Round(run / HouseModules.DentilLength, MidpointRounding.AwayFromZero));
			double length = run / n;
			for (int i = 0; i < n; i++)
			{
				AddDentilSegment(pieces, piece, x0 + (length * (i + 0.5)), y, z, 0.0, length, scaleY);
			}
		}

		private static void AddDentilSegment(List<PiecePlacement> pieces, PieceId piece, double centerX, double y, double z, double yaw, double length, double scaleY)
		{
			pieces.Add(new PiecePlacement(piece, PieceRole.Detail, centerX, y, z, yaw, length / HouseModules.DentilLength, scaleY, 1.0));
		}

		private static void EnsureCapacity(ref double[] buffer, int count)
		{
			if (buffer.Length < count)
			{
				Array.Resize(ref buffer, Math.Max(count, buffer.Length * 2));
			}
		}

		private void AddCut(double x, double x0, double x1)
		{
			if ((x >= (x0 - 1e-6)) && (x <= (x1 + 1e-6)))
			{
				_cuts.Add(x);
			}
		}

		/// <summary>Fills the fitting variant indices of <paramref name="archetype"/> and returns their count.</summary>
		private int CollectFittingVariants(ArchetypeStyle archetype, double width)
		{
			_fittingVariants.Clear();
			for (int v = 0; v < archetype.Variants.Count; v++)
			{
				if (Style.VariantMinWidth(archetype.Variants[v]) <= (width + WidthTolerance))
				{
					_fittingVariants.Add(v);
				}
			}

			return _fittingVariants.Count;
		}

		private int DrawPaintScheme()
		{
			IReadOnlyList<PaintScheme> schemes = Style.PaintSchemes;
			EnsureCapacity(ref _weights, schemes.Count);
			for (int i = 0; i < schemes.Count; i++)
			{
				_weights[i] = schemes[i].Weight;
			}

			return _rng.WeightedIndex(new ReadOnlySpan<double>(_weights, 0, schemes.Count));
		}
	}
}

using System.Collections.Generic;

namespace HillBomb3d.Buildings.Generation
{
	/// <summary>
	/// One placed piece in lot space. The piece's transform is
	/// T(X, Y, Z) · R_y(Yaw) · S(ScaleX, ScaleY, ScaleZ) · Adapter(Piece)
	/// (adapters: <c>docs/procedural-houses-design.md</c>, "Piece Catalog").
	/// </summary>
	public readonly struct PiecePlacement
	{
		public PiecePlacement(PieceId piece, PieceRole role, double x, double y, double z, double yaw, double scaleX, double scaleY, double scaleZ)
		{
			Piece = piece;
			Role = role;
			X = x;
			Y = y;
			Z = z;
			Yaw = yaw;
			ScaleX = scaleX;
			ScaleY = scaleY;
			ScaleZ = scaleZ;
		}

		public PieceId Piece { get; }

		public PieceRole Role { get; }

		public double X { get; }

		public double Y { get; }

		public double Z { get; }

		/// <summary>Rotation about +Y in radians.</summary>
		public double Yaw { get; }

		public double ScaleX { get; }

		public double ScaleY { get; }

		public double ScaleZ { get; }
	}

	/// <summary>Axis-aligned collision box in lot space.</summary>
	public readonly struct BoxCollider
	{
		public BoxCollider(ColliderKind kind, double centerX, double centerY, double centerZ, double sizeX, double sizeY, double sizeZ)
		{
			Kind = kind;
			CenterX = centerX;
			CenterY = centerY;
			CenterZ = centerZ;
			SizeX = sizeX;
			SizeY = sizeY;
			SizeZ = sizeZ;
		}

		public ColliderKind Kind { get; }

		public double CenterX { get; }

		public double CenterY { get; }

		public double CenterZ { get; }

		public double SizeX { get; }

		public double SizeY { get; }

		public double SizeZ { get; }
	}

	/// <summary>Rectangle in the facade plane (z = 0): X along the street, Y up.</summary>
	public readonly struct FacadeRect
	{
		public FacadeRect(double x0, double x1, double y0, double y1)
		{
			X0 = x0;
			X1 = x1;
			Y0 = y0;
			Y1 = y1;
		}

		public double X0 { get; }

		public double X1 { get; }

		public double Y0 { get; }

		public double Y1 { get; }

		/// <summary>True when the point lies strictly inside the rectangle.</summary>
		public bool Contains(double x, double y)
		{
			return (x > X0) && (x < X1) && (y > Y0) && (y < Y1);
		}
	}

	/// <summary>A facade column: its kind, centre and minimum width.</summary>
	public readonly struct FacadeColumn
	{
		public FacadeColumn(ColumnKind kind, double x, double width)
		{
			Kind = kind;
			X = x;
			Width = width;
		}

		public ColumnKind Kind { get; }

		/// <summary>Column centre along the street.</summary>
		public double X { get; }

		public double Width { get; }
	}

	/// <summary>Ground storey module of one column.</summary>
	public readonly struct GroundModule
	{
		public GroundModule(GroundModuleKind kind, int column, double x, double baseY, double top, double groundLow, double groundHigh)
		{
			Kind = kind;
			Column = column;
			X = x;
			Base = baseY;
			Top = top;
			GroundLow = groundLow;
			GroundHigh = groundHigh;
		}

		public GroundModuleKind Kind { get; }

		/// <summary>Index of the column in <see cref="HouseBlueprint.Columns"/>.</summary>
		public int Column { get; }

		public double X { get; }

		/// <summary>Garage: floor height. Entry: plinth bottom. Basement: highest grade under the column.</summary>
		public double Base { get; }

		/// <summary>Height the module needs below the main floor.</summary>
		public double Top { get; }

		/// <summary>Lowest grade under the column.</summary>
		public double GroundLow { get; }

		/// <summary>Highest grade under the column.</summary>
		public double GroundHigh { get; }
	}

	/// <summary>
	/// Output of <see cref="HouseGenerator.Generate"/>. Reusable: each generation
	/// clears and refills the lists, so a blueprint stops allocating once its
	/// lists have grown to the largest house generated into it.
	/// </summary>
	public sealed class HouseBlueprint
	{
		public uint Seed { get; internal set; }

		public HouseArchetype Archetype { get; internal set; }

		/// <summary>Index of the facade variant in the archetype's <see cref="ArchetypeStyle.Variants"/>.</summary>
		public int VariantIndex { get; internal set; }

		/// <summary>−1 when the columns start at the −X end of the lot (its downhill end), +1 for the +X end.</summary>
		public int DownhillSign { get; internal set; }

		public int UpperStoreys { get; internal set; }

		/// <summary>Parapet height above the roof line; 0 for none.</summary>
		public double Parapet { get; internal set; }

		public double Depth { get; internal set; }

		/// <summary>Index of <see cref="Paint"/> in <see cref="HouseStyle.PaintSchemes"/>.</summary>
		public int PaintSchemeIndex { get; internal set; }

		public PaintScheme Paint { get; internal set; }

		/// <summary>Vertical scale of the cornice molding.</summary>
		public double CorniceScale { get; internal set; }

		/// <summary><see cref="PieceId.Dentil"/> or <see cref="PieceId.DentilSmall"/>.</summary>
		public PieceId CornicePiece { get; internal set; }

		public bool HasBeltCourse { get; internal set; }

		/// <summary>Whether entry columns at least 2.6 m wide get window pairs.</summary>
		public bool HasPairedWindows { get; internal set; }

		/// <summary>Main floor height F1: floor of the first upper storey.</summary>
		public double MainFloor { get; internal set; }

		public double RoofLine { get; internal set; }

		/// <summary>Roof line plus parapet.</summary>
		public double Top { get; internal set; }

		/// <summary>Bottom of the massing collider, below the lowest facade grade.</summary>
		public double Bottom { get; internal set; }

		/// <summary>Columns in layout order, from the downhill end.</summary>
		public IReadOnlyList<FacadeColumn> Columns => ColumnList;

		/// <summary>One module per column, in column order.</summary>
		public IReadOnlyList<GroundModule> GroundModules => GroundModuleList;

		/// <summary>Garage and door openings that the massing tiles leave free.</summary>
		public IReadOnlyList<FacadeRect> Openings => OpeningList;

		public IReadOnlyList<PiecePlacement> Pieces => PieceList;

		public IReadOnlyList<BoxCollider> Colliders => ColliderList;

		internal List<FacadeColumn> ColumnList { get; } = new();

		internal List<GroundModule> GroundModuleList { get; } = new();

		internal List<FacadeRect> OpeningList { get; } = new();

		internal List<PiecePlacement> PieceList { get; } = new();

		internal List<BoxCollider> ColliderList { get; } = new();

		/// <summary>Number of placed pieces of the given id.</summary>
		public int CountPieces(PieceId piece)
		{
			int count = 0;
			for (int i = 0; i < PieceList.Count; i++)
			{
				if (PieceList[i].Piece == piece)
				{
					count++;
				}
			}

			return count;
		}

		internal void Clear()
		{
			ColumnList.Clear();
			GroundModuleList.Clear();
			OpeningList.Clear();
			PieceList.Clear();
			ColliderList.Clear();
			Seed = 0;
			Archetype = default;
			VariantIndex = 0;
			DownhillSign = 0;
			UpperStoreys = 0;
			Parapet = 0.0;
			Depth = 0.0;
			PaintSchemeIndex = 0;
			Paint = null;
			CorniceScale = 0.0;
			CornicePiece = default;
			HasBeltCourse = false;
			HasPairedWindows = false;
			MainFloor = 0.0;
			RoofLine = 0.0;
			Top = 0.0;
			Bottom = 0.0;
		}
	}
}

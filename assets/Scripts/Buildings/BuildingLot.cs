using System;
using System.Collections.Generic;
using Godot;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Buildings
{
	/// <summary>
	/// Designated building node: one house site. The lot frame has its origin at the centre of
	/// the front lot line, at sidewalk grade; +Z points to the street, +X runs along the street
	/// and +Y is up. In the editor the node draws its outline and a preview of the house for
	/// <see cref="PreviewSeed"/>. See docs/procedural-houses-design.md, "Building Lots".
	/// </summary>
	[Tool]
	[GlobalClass]
	public partial class BuildingLot : Marker3D
	{
		private const float OutlineFacadeHeight = 3f * (float)HouseModules.Storey;

		// Offsets that keep the outline off the ground and the facade, so the depth test does
		// not hide it there.
		private const float OutlineLift = 0.03f;
		private const float OutlineFacadeOffset = 0.05f;
		private const string PreviewNodeName = "HousePreview";
		private const string OutlineNodeName = "LotOutline";

		private static readonly Color _lotColor = new(1f, 0.8f, 0.2f);
		private static readonly Color _gradeColor = new(1f, 0.3f, 0.2f);
		private static readonly Color _facadeColor = new(0.3f, 0.8f, 1f);

		private static StandardMaterial3D _outlineMaterial;

		private float _lotWidth = 8f;
		private float _lotDepth = 10f;
		private float _gradeDegrees;
		private ArchetypeMask _archetypes = ArchetypeMask.All;
		private bool _allowGarage = true;
		private int _previewSeed = 1;
		private bool _showPreview = true;
		private bool _showOutline = true;
		private bool _previewInGame;
		private HousePieceCatalog _catalog;
		private HouseStyleResource _style;

		private HousePieceCatalog _watchedCatalog;
		private HouseStyleResource _watchedStyle;
		private HouseBlueprint _blueprint;
		private Node3D _previewRoot;
		private HousePartBatches _batches;
		private MeshInstance3D _outline;
		private ImmediateMesh _outlineMesh;
		private string _previewError;
		private bool _previewQueued;

		/// <summary>Facade width (m), measured horizontally.</summary>
		[Export(PropertyHint.Range, "4,40,0.1,or_greater,suffix:m")]
		public float LotWidth
		{
			get => _lotWidth;
			set
			{
				_lotWidth = value;
				QueuePreview();
			}
		}

		/// <summary>Massing depth behind the facade (m).</summary>
		[Export(PropertyHint.Range, "1,40,0.1,or_greater,suffix:m")]
		public float LotDepth
		{
			get => _lotDepth;
			set
			{
				_lotDepth = value;
				QueuePreview();
			}
		}

		/// <summary>Sidewalk grade along +X; positive means the sidewalk rises toward +X.</summary>
		[Export(PropertyHint.Range, "-59,59,0.1,degrees")]
		public float GradeDegrees
		{
			get => _gradeDegrees;
			set
			{
				_gradeDegrees = value;
				QueuePreview();
			}
		}

		/// <summary>Archetypes allowed on this lot.</summary>
		[Export(PropertyHint.Flags, "Row House:1,Two-Bay Flats:2,Apartment:4")]
		public ArchetypeMask Archetypes
		{
			get => _archetypes;
			set
			{
				_archetypes = value;
				QueuePreview();
			}
		}

		[Export]
		public bool AllowGarage
		{
			get => _allowGarage;
			set
			{
				_allowGarage = value;
				QueuePreview();
			}
		}

		/// <summary>Mixed into the lot seed; changes this lot only.</summary>
		[Export]
		public int SeedSalt { get; set; }

		/// <summary>Uses <see cref="PreviewSeed"/> at runtime, for a fixed landmark house.</summary>
		[Export]
		public bool LockSeed { get; set; }

		/// <summary>Seed of the preview; also the runtime seed when <see cref="LockSeed"/> is set.</summary>
		[Export]
		public int PreviewSeed
		{
			get => _previewSeed;
			set
			{
				_previewSeed = value;
				QueuePreview();
			}
		}

		[ExportGroup("Preview")]
		[Export]
		public bool ShowPreview
		{
			get => _showPreview;
			set
			{
				_showPreview = value;
				QueuePreview();
			}
		}

		/// <summary>Draws the lot outline, grade line and facade plane wherever the node previews.</summary>
		[Export]
		public bool ShowOutline
		{
			get => _showOutline;
			set
			{
				_showOutline = value;
				QueuePreview();
			}
		}

		/// <summary>Also builds the preview and outline when the game runs, for debug scenes.</summary>
		[Export]
		public bool PreviewInGame
		{
			get => _previewInGame;
			set
			{
				_previewInGame = value;
				QueuePreview();
			}
		}

		/// <summary>Catalog of the preview; <see cref="HousePieceCatalog.DefaultPath"/> when empty.</summary>
		[Export]
		public HousePieceCatalog Catalog
		{
			get => _catalog;
			set
			{
				_catalog = value;
				QueuePreview();
			}
		}

		/// <summary>
		/// Style of the preview; <see cref="HouseStyleResource.DefaultPath"/> when empty. Below a
		/// <see cref="ChunkBuildings"/> node the chunk's style applies.
		/// </summary>
		[Export]
		public HouseStyleResource Style
		{
			get => _style;
			set
			{
				_style = value;
				QueuePreview();
			}
		}

		private static StandardMaterial3D OutlineMaterial => _outlineMaterial ??= new StandardMaterial3D
		{
			ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
			VertexColorUseAsAlbedo = true,
		};

		private bool IsPreviewEnabled => Engine.IsEditorHint() ? _showPreview : _previewInGame;

		// The chunk whose houses include this lot's, if any.
		private ChunkBuildings Chunk => GetParent() as ChunkBuildings;

		private bool IsOutlineEnabled => _showOutline && (Engine.IsEditorHint() || _previewInGame);

		/// <summary>The lot as the generator reads it.</summary>
		public LotSpec ToLotSpec() => new(_lotWidth, _lotDepth, _gradeDegrees, _archetypes, _allowGarage);

		/// <summary>
		/// Seed of this lot's house: <see cref="PreviewSeed"/> when <see cref="LockSeed"/> is set,
		/// else <c>HouseHash.Combine(chunkSeed, lotIndex, SeedSalt)</c>.
		/// </summary>
		public uint ResolveSeed(uint chunkSeed, int lotIndex)
		{
			return LockSeed
				? unchecked((uint)_previewSeed)
				: HouseHash.Combine(chunkSeed, unchecked((uint)lotIndex), unchecked((uint)SeedSalt));
		}

		public override void _EnterTree()
		{
			if (Engine.IsEditorHint())
			{
				SetNotifyLocalTransform(true);
			}

			// Also after a reparent: the rebuild watches the catalog again.
			QueuePreview();
		}

		public override void _ExitTree()
		{
			Watch(null, null);

			// The chunk drops this lot from its preview.
			Chunk?.QueuePreview();
		}

		public override void _Notification(int what)
		{
			if (what == NotificationLocalTransformChanged)
			{
				UpdateConfigurationWarnings();
				Chunk?.QueuePreview();
			}
		}

		public override string[] _GetConfigurationWarnings()
		{
			List<string> warnings = [];
			if (!Scale.IsEqualApprox(Vector3.One))
			{
				warnings.Add("Scale must be 1: LotWidth and LotDepth give the lot size.");
			}

			// A C# assembly reload restores a null string as an empty one.
			if (!string.IsNullOrEmpty(_previewError))
			{
				warnings.Add(_previewError);
			}

			return warnings.ToArray();
		}

		// Rebuilds the preview when the catalog or the style in use changes.
		private void Watch(HousePieceCatalog catalog, HouseStyleResource style)
		{
			Callable queuePreview = new(this, MethodName.QueuePreview);
			_watchedCatalog = ChangedSignal.Rewatch(_watchedCatalog, catalog, queuePreview);
			_watchedStyle = ChangedSignal.Rewatch(_watchedStyle, style, queuePreview);
		}

		private void QueuePreview()
		{
			if (_previewQueued || !IsInsideTree())
			{
				return;
			}

			_previewQueued = true;
			Callable.From(RebuildPreview).CallDeferred();
		}

		private void RebuildPreview()
		{
			_previewQueued = false;
			if (!IsInsideTree())
			{
				return;
			}

			if ((_previewRoot == null) || (_outline == null))
			{
				FreeStalePreviewNodes();
			}

			UpdateOutline();
			ChunkBuildings chunk = Chunk;
			if (chunk != null)
			{
				// The chunk builds, draws and reports the house of every lot below it.
				HideHouse();
				Watch(null, null);
				chunk.QueuePreview();
				return;
			}

			string error = null;
			if (IsPreviewEnabled)
			{
				error = BuildHouse();
			}
			else
			{
				HideHouse();
			}

			SetHouseError(error);
		}

		/// <summary>
		/// Records why the lot has no house, or null when it has one: shown as a configuration
		/// warning, and printed as a warning when it changes.
		/// </summary>
		internal void SetHouseError(string error)
		{
			if (error == _previewError)
			{
				return;
			}

			_previewError = error;
			UpdateConfigurationWarnings();
			if (error != null)
			{
				GD.PushWarning($"{Name}: {error}");
			}
		}

		// Returns an error message, or null when the house was built.
		private string BuildHouse()
		{
			HousePieceCatalog catalog = HousePieceCatalog.OrDefault(_catalog);
			HouseStyleResource style = HouseStyleResource.OrDefault(_style);
			Watch(catalog, style);
			if (catalog == null)
			{
				HideHouse();
				return $"No house piece catalog: set Catalog or provide {HousePieceCatalog.DefaultPath}.";
			}

			HouseGenerator generator = HouseStyleResource.GeneratorFor(style, out string styleError);
			if (generator == null)
			{
				HideHouse();
				return styleError;
			}

			HousePartSet parts;
			try
			{
				parts = catalog.GetPartSet();
			}
			catch (InvalidOperationException e)
			{
				HideHouse();
				return e.Message;
			}

			_blueprint ??= new HouseBlueprint();
			try
			{
				generator.Generate(ToLotSpec(), unchecked((uint)_previewSeed), _blueprint);
			}
			catch (ArgumentException e)
			{
				HideHouse();
				return e.Message;
			}

			if (_batches?.Parts != parts)
			{
				if (_previewRoot == null)
				{
					_previewRoot = new Node3D { Name = PreviewNodeName };
					AddChild(_previewRoot, false, InternalMode.Back);
				}
				else
				{
					// Frees the nodes of the previous batches. A C# assembly reload restores
					// _previewRoot, a Godot object, but not _batches, so they are found through
					// the tree rather than through _batches.
					FreeChildren(_previewRoot);
				}

				_batches = new HousePartBatches(parts, _previewRoot);
			}

			_previewRoot.Visible = true;
			_batches.Clear();
			_batches.AddHouse(_blueprint, Transform3D.Identity);
			_batches.Commit();
			return null;
		}

		// Preview nodes that this instance does not reference, left by an earlier instance of
		// the script whose fields were not restored. They have no owner, so they are never
		// saved with the scene.
		private void FreeStalePreviewNodes()
		{
			foreach (Node child in GetChildren(true))
			{
				bool previewNode = (child.Name == PreviewNodeName) || (child.Name == OutlineNodeName);
				if (previewNode && (child.Owner == null) && (child != _previewRoot) && (child != _outline))
				{
					RemoveChild(child);
					child.QueueFree();
				}
			}
		}

		private static void FreeChildren(Node node)
		{
			foreach (Node child in node.GetChildren(true))
			{
				node.RemoveChild(child);
				child.QueueFree();
			}
		}

		private void HideHouse()
		{
			if (_previewRoot != null)
			{
				_previewRoot.Visible = false;
			}
		}

		private void UpdateOutline()
		{
			if (!IsOutlineEnabled)
			{
				if (_outline != null)
				{
					_outline.Visible = false;
				}

				return;
			}

			if (_outline == null)
			{
				_outlineMesh = new ImmediateMesh();
				_outline = new MeshInstance3D
				{
					Name = OutlineNodeName,
					Mesh = _outlineMesh,
					CastShadow = GeometryInstance3D.ShadowCastingSetting.Off,
				};
				AddChild(_outline, false, InternalMode.Back);
			}

			_outline.Visible = true;
			_outlineMesh.ClearSurfaces();
			bool drawable = float.IsFinite(_lotWidth) && float.IsFinite(_lotDepth) && (_lotWidth > 0f) && (_lotDepth > 0f)
				&& (Mathf.Abs(_gradeDegrees) < 60f);
			if (!drawable)
			{
				return;
			}

			float halfWidth = 0.5f * _lotWidth;
			float slope = Mathf.Tan(Mathf.DegToRad(_gradeDegrees));
			Vector3 frontLeft = new(-halfWidth, (-halfWidth * slope) + OutlineLift, OutlineFacadeOffset);
			Vector3 frontRight = new(halfWidth, (halfWidth * slope) + OutlineLift, OutlineFacadeOffset);
			Vector3 back = new(0f, 0f, -_lotDepth - (2f * OutlineFacadeOffset));
			Vector3 up = new(0f, OutlineFacadeHeight, 0f);

			_outlineMesh.SurfaceBegin(Mesh.PrimitiveType.Lines, OutlineMaterial);

			// Lot outline at sidewalk grade.
			AddLine(frontLeft + back, frontRight + back, _lotColor);
			AddLine(frontLeft, frontLeft + back, _lotColor);
			AddLine(frontRight, frontRight + back, _lotColor);

			// Grade line: the front lot line, at sidewalk height.
			AddLine(frontLeft, frontRight, _gradeColor);

			// Facade plane, three storeys high.
			AddLine(frontLeft, frontLeft + up, _facadeColor);
			AddLine(frontRight, frontRight + up, _facadeColor);
			AddLine(frontLeft + up, frontRight + up, _facadeColor);

			_outlineMesh.SurfaceEnd();
		}

		private void AddLine(Vector3 from, Vector3 to, Color color)
		{
			_outlineMesh.SurfaceSetColor(color);
			_outlineMesh.SurfaceAddVertex(from);
			_outlineMesh.SurfaceSetColor(color);
			_outlineMesh.SurfaceAddVertex(to);
		}
	}
}

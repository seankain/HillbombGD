using System;
using Godot;
using Godot.Collections;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Buildings
{
	/// <summary>
	/// The grammar parameters of <see cref="HouseStyle"/> as a resource, for tuning in the
	/// inspector. A new resource has the scalar values of <see cref="HouseStyle"/> and no
	/// archetypes or paint schemes. Archetype and paint scheme order matters: weighted draws walk
	/// the lists in order. See docs/procedural-houses-design.md, "Style resource".
	/// </summary>
	[Tool]
	[GlobalClass]
	public partial class HouseStyleResource : Resource
	{
		/// <summary>The style used when a node names none.</summary>
		public const string DefaultPath = "res://assets/models/Environment/Buildings/house_style.tres";

		private static readonly HouseStyle _scalarDefaults = new();
		private static HouseGenerator _builtInGenerator;

		// Field initializers, not constructor assignments: the editor reads them as the property
		// defaults, and leaves a value that equals its default out of the saved file.
		private Array<ArchetypeStyleResource> _archetypes = [];
		private double _bayColumnWidth = _scalarDefaults.BayColumnWidth;
		private double _entryColumnWidth = _scalarDefaults.EntryColumnWidth;
		private double _fireColumnWidth = _scalarDefaults.FireColumnWidth;
		private double _minPierShare = _scalarDefaults.MinPierShare;
		private double _maxPierShare = _scalarDefaults.MaxPierShare;
		private double _noParapetChance = _scalarDefaults.NoParapetChance;
		private double _smallDentilChance = _scalarDefaults.SmallDentilChance;
		private double _beltCourseChance = _scalarDefaults.BeltCourseChance;
		private double _pairedWindowsChance = _scalarDefaults.PairedWindowsChance;
		private double[] _corniceScales = [.. _scalarDefaults.CorniceScales];
		private Array<PaintSchemeResource> _paintSchemes = [];

		private HouseGenerator _generator;

		[Export]
		public Array<ArchetypeStyleResource> Archetypes
		{
			get => _archetypes;
			set
			{
				Watch(_archetypes, false);
				_archetypes = value ?? [];
				Watch(_archetypes, true);
				OnContentChanged();
			}
		}

		[ExportGroup("Columns")]
		[Export(PropertyHint.Range, "0.5,10,0.01,or_greater,suffix:m")]
		public double BayColumnWidth
		{
			get => _bayColumnWidth;
			set
			{
				_bayColumnWidth = value;
				OnContentChanged();
			}
		}

		[Export(PropertyHint.Range, "0.5,10,0.01,or_greater,suffix:m")]
		public double EntryColumnWidth
		{
			get => _entryColumnWidth;
			set
			{
				_entryColumnWidth = value;
				OnContentChanged();
			}
		}

		[Export(PropertyHint.Range, "0.5,10,0.01,or_greater,suffix:m")]
		public double FireColumnWidth
		{
			get => _fireColumnWidth;
			set
			{
				_fireColumnWidth = value;
				OnContentChanged();
			}
		}

		/// <summary>Range of the random shares that split the slack width into piers.</summary>
		[Export(PropertyHint.Range, "0.01,5,0.01,or_greater")]
		public double MinPierShare
		{
			get => _minPierShare;
			set
			{
				_minPierShare = value;
				OnContentChanged();
			}
		}

		[Export(PropertyHint.Range, "0.01,5,0.01,or_greater")]
		public double MaxPierShare
		{
			get => _maxPierShare;
			set
			{
				_maxPierShare = value;
				OnContentChanged();
			}
		}

		[ExportGroup("Details")]
		[Export(PropertyHint.Range, "0,1,0.001")]
		public double NoParapetChance
		{
			get => _noParapetChance;
			set
			{
				_noParapetChance = value;
				OnContentChanged();
			}
		}

		/// <summary>Chance of dentil_molding_small instead of dentil_molding for the cornice.</summary>
		[Export(PropertyHint.Range, "0,1,0.001")]
		public double SmallDentilChance
		{
			get => _smallDentilChance;
			set
			{
				_smallDentilChance = value;
				OnContentChanged();
			}
		}

		[Export(PropertyHint.Range, "0,1,0.001")]
		public double BeltCourseChance
		{
			get => _beltCourseChance;
			set
			{
				_beltCourseChance = value;
				OnContentChanged();
			}
		}

		/// <summary>Chance of window pairs in entry columns that are wide enough.</summary>
		[Export(PropertyHint.Range, "0,1,0.001")]
		public double PairedWindowsChance
		{
			get => _pairedWindowsChance;
			set
			{
				_pairedWindowsChance = value;
				OnContentChanged();
			}
		}

		/// <summary>Vertical cornice scales, drawn uniformly.</summary>
		[Export]
		public double[] CorniceScales
		{
			get => _corniceScales;
			set
			{
				_corniceScales = value ?? [];
				OnContentChanged();
			}
		}

		[ExportGroup("Paint")]
		[Export]
		public Array<PaintSchemeResource> PaintSchemes
		{
			get => _paintSchemes;
			set
			{
				Watch(_paintSchemes, false);
				_paintSchemes = value ?? [];
				Watch(_paintSchemes, true);
				OnContentChanged();
			}
		}

		/// <summary>
		/// <paramref name="style"/>, or the style at <see cref="DefaultPath"/> when it is null;
		/// null when neither exists.
		/// </summary>
		public static HouseStyleResource OrDefault(HouseStyleResource style)
		{
			if ((style == null) && ResourceLoader.Exists(DefaultPath))
			{
				style = ResourceLoader.Load<HouseStyleResource>(DefaultPath);
			}

			return style;
		}

		/// <summary>
		/// The generator of <paramref name="style"/>, or of <see cref="HouseStyle.CreateDefault"/>
		/// when it is null. Null, with the reason in <paramref name="error"/>, when the style cannot
		/// drive the generator. Call from the main thread: the generators hold scratch buffers.
		/// </summary>
		public static HouseGenerator GeneratorFor(HouseStyleResource style, out string error)
		{
			if (style == null)
			{
				error = null;
				return _builtInGenerator ??= new HouseGenerator(HouseStyle.CreateDefault());
			}

			HouseGenerator generator = style.GetGenerator(out string styleError);
			error = null;
			if (styleError != null)
			{
				error = string.IsNullOrEmpty(style.ResourcePath)
					? $"House style: {styleError}"
					: $"House style {style.ResourcePath}: {styleError}";
			}

			return generator;
		}

		/// <summary>
		/// The style as the generator reads it, built from the current values. A new object on
		/// every call; <see cref="HouseStyle.Validate"/> checks its values.
		/// </summary>
		/// <exception cref="ArgumentException">An entry is empty, or a variant names an unknown column.</exception>
		public HouseStyle ToStyle()
		{
			var archetypes = new ArchetypeStyle[_archetypes.Count];
			for (int i = 0; i < archetypes.Length; i++)
			{
				ArchetypeStyleResource archetype = _archetypes[i] ?? throw new ArgumentException($"Archetype {i} is empty.");
				archetypes[i] = archetype.ToArchetypeStyle();
			}

			var paintSchemes = new PaintScheme[_paintSchemes.Count];
			for (int i = 0; i < paintSchemes.Length; i++)
			{
				PaintSchemeResource paintScheme = _paintSchemes[i] ?? throw new ArgumentException($"Paint scheme {i} is empty.");
				paintSchemes[i] = paintScheme.ToPaintScheme();
			}

			return new HouseStyle
			{
				Archetypes = archetypes,
				BayColumnWidth = _bayColumnWidth,
				EntryColumnWidth = _entryColumnWidth,
				FireColumnWidth = _fireColumnWidth,
				MinPierShare = _minPierShare,
				MaxPierShare = _maxPierShare,
				NoParapetChance = _noParapetChance,
				SmallDentilChance = _smallDentilChance,
				BeltCourseChance = _beltCourseChance,
				PairedWindowsChance = _pairedWindowsChance,
				CorniceScales = (double[])_corniceScales.Clone(),
				PaintSchemes = paintSchemes,
			};
		}

		/// <summary>
		/// The generator of this style, or null with the reason in <paramref name="error"/>. Created
		/// on first use and again after the style or one of its entries emits changed; an unusable
		/// style is checked again on every call.
		/// </summary>
		public HouseGenerator GetGenerator(out string error)
		{
			// Only the generator is cached: a C# assembly reload drops it, while a cached error
			// message would come back as an empty string.
			error = null;
			if (_generator == null)
			{
				try
				{
					_generator = new HouseGenerator(ToStyle());
				}
				catch (ArgumentException e)
				{
					error = e.Message;
				}
			}

			return _generator;
		}

		/// <summary>Takes the values of <paramref name="style"/>, with new archetype and paint scheme entries.</summary>
		public void CopyFrom(HouseStyle style)
		{
			ArgumentNullException.ThrowIfNull(style);
			CopyScalars(style);
			Array<ArchetypeStyleResource> archetypes = [];
			foreach (ArchetypeStyle archetype in style.Archetypes)
			{
				var entry = new ArchetypeStyleResource();
				entry.CopyFrom(archetype);
				archetypes.Add(entry);
			}

			Array<PaintSchemeResource> paintSchemes = [];
			foreach (PaintScheme paintScheme in style.PaintSchemes)
			{
				var entry = new PaintSchemeResource();
				entry.CopyFrom(paintScheme);
				paintSchemes.Add(entry);
			}

			// The setters emit changed.
			Archetypes = archetypes;
			PaintSchemes = paintSchemes;
		}

		/// <summary>Takes the values of <see cref="HouseStyle.CreateDefault"/>, the grammar prototype's.</summary>
		public void ResetToDefault()
		{
			CopyFrom(HouseStyle.CreateDefault());
		}

		private void CopyScalars(HouseStyle style)
		{
			_bayColumnWidth = style.BayColumnWidth;
			_entryColumnWidth = style.EntryColumnWidth;
			_fireColumnWidth = style.FireColumnWidth;
			_minPierShare = style.MinPierShare;
			_maxPierShare = style.MaxPierShare;
			_noParapetChance = style.NoParapetChance;
			_smallDentilChance = style.SmallDentilChance;
			_beltCourseChance = style.BeltCourseChance;
			_pairedWindowsChance = style.PairedWindowsChance;
			_corniceScales = [.. style.CorniceScales];
		}

		private void OnContentChanged()
		{
			_generator = null;
			EmitChanged();
		}

		// Forwards the entries' changed signals.
		private void Watch(Array<ArchetypeStyleResource> entries, bool connect)
		{
			ChangedSignal.WatchAll(entries, new Callable(this, MethodName.OnContentChanged), connect);
		}

		private void Watch(Array<PaintSchemeResource> entries, bool connect)
		{
			ChangedSignal.WatchAll(entries, new Callable(this, MethodName.OnContentChanged), connect);
		}
	}
}

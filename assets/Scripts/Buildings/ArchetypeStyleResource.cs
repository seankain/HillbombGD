using System;
using System.Collections.Generic;
using Godot;
using HillBomb3d.Buildings.Generation;

namespace HillBomb3d.Buildings
{
	/// <summary>
	/// One archetype of a <see cref="HouseStyleResource"/>: its facade variants and parameter
	/// ranges, as <see cref="ArchetypeStyle"/> holds them for the generator.
	/// </summary>
	[Tool]
	[GlobalClass]
	public partial class ArchetypeStyleResource : Resource
	{
		private HouseArchetype _archetype;
		private double _maxWidth = 9.5;
		private int _minUpperStoreys = 2;
		private int _maxUpperStoreys = 3;
		private string[] _variants = [];
		private double _garageChance;
		private double _minParapet;
		private double _maxParapet;
		private double _weight = 1.0;

		[Export]
		public HouseArchetype Archetype
		{
			get => _archetype;
			set
			{
				_archetype = value;
				EmitChanged();
			}
		}

		/// <summary>Widest lot this archetype is drawn for (m).</summary>
		[Export(PropertyHint.Range, "1,40,0.01,or_greater,suffix:m")]
		public double MaxWidth
		{
			get => _maxWidth;
			set
			{
				_maxWidth = value;
				EmitChanged();
			}
		}

		[Export(PropertyHint.Range, "1,10,1,or_greater")]
		public int MinUpperStoreys
		{
			get => _minUpperStoreys;
			set
			{
				_minUpperStoreys = value;
				EmitChanged();
			}
		}

		[Export(PropertyHint.Range, "1,10,1,or_greater")]
		public int MaxUpperStoreys
		{
			get => _maxUpperStoreys;
			set
			{
				_maxUpperStoreys = value;
				EmitChanged();
			}
		}

		/// <summary>
		/// Facade variants, each a list of columns from the downhill end of the lot, such as
		/// "Bay, Entry" (see <see cref="HouseStyle.ParseColumns"/>).
		/// </summary>
		[Export]
		public string[] Variants
		{
			get => _variants;
			set
			{
				_variants = value ?? [];
				EmitChanged();
			}
		}

		/// <summary>Chance that an eligible bay column gets a garage.</summary>
		[Export(PropertyHint.Range, "0,1,0.001")]
		public double GarageChance
		{
			get => _garageChance;
			set
			{
				_garageChance = value;
				EmitChanged();
			}
		}

		[Export(PropertyHint.Range, "0,5,0.01,or_greater,suffix:m")]
		public double MinParapet
		{
			get => _minParapet;
			set
			{
				_minParapet = value;
				EmitChanged();
			}
		}

		[Export(PropertyHint.Range, "0,5,0.01,or_greater,suffix:m")]
		public double MaxParapet
		{
			get => _maxParapet;
			set
			{
				_maxParapet = value;
				EmitChanged();
			}
		}

		/// <summary>Weight of the archetype among those that fit a lot.</summary>
		[Export(PropertyHint.Range, "0,10,0.01,or_greater")]
		public double Weight
		{
			get => _weight;
			set
			{
				_weight = value;
				EmitChanged();
			}
		}

		/// <summary>The archetype as the generator reads it; <see cref="HouseStyle.Validate"/> checks its values.</summary>
		/// <exception cref="ArgumentException">A variant names no column, or an unknown one.</exception>
		public ArchetypeStyle ToArchetypeStyle()
		{
			var variants = new IReadOnlyList<ColumnKind>[_variants.Length];
			for (int i = 0; i < _variants.Length; i++)
			{
				try
				{
					variants[i] = HouseStyle.ParseColumns(_variants[i]);
				}
				catch (ArgumentException e)
				{
					throw new ArgumentException($"{_archetype}, variant {i}: {e.Message}", e);
				}
			}

			return new ArchetypeStyle
			{
				Archetype = _archetype,
				MaxWidth = _maxWidth,
				MinUpperStoreys = _minUpperStoreys,
				MaxUpperStoreys = _maxUpperStoreys,
				Variants = variants,
				GarageChance = _garageChance,
				MinParapet = _minParapet,
				MaxParapet = _maxParapet,
				Weight = _weight,
			};
		}

		/// <summary>Takes the values of <paramref name="style"/>; emits changed once.</summary>
		public void CopyFrom(ArchetypeStyle style)
		{
			ArgumentNullException.ThrowIfNull(style);
			_archetype = style.Archetype;
			_maxWidth = style.MaxWidth;
			_minUpperStoreys = style.MinUpperStoreys;
			_maxUpperStoreys = style.MaxUpperStoreys;
			_variants = new string[style.Variants.Count];
			for (int i = 0; i < _variants.Length; i++)
			{
				_variants[i] = HouseStyle.FormatColumns(style.Variants[i]);
			}

			_garageChance = style.GarageChance;
			_minParapet = style.MinParapet;
			_maxParapet = style.MaxParapet;
			_weight = style.Weight;
			EmitChanged();
		}
	}
}

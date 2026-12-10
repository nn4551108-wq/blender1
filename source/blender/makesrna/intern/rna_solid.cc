/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup RNA
 */

#include "DNA_solid_types.h"

#include "RNA_define.hh"
#include "RNA_enum_types.hh"

#include "rna_internal.hh"

#include "BLT_translation.hh"

#ifdef RNA_RUNTIME
#  include "DEG_depsgraph.hh"
#  include "WM_api.hh"
#  include "WM_types.hh"
#endif

namespace blender {

const EnumPropertyItem rna_enum_analytic_primitive_items[] = {
    {ANALYTIC_SOLID_PLANE, "PLANE", 0, "Plane", "Exact plane"},
    {ANALYTIC_SOLID_CYLINDER, "CYLINDER", 0, "Cylinder", "Exact cylinder"},
    {ANALYTIC_SOLID_SPHERE, "SPHERE", 0, "Sphere", "Exact sphere"},
    {ANALYTIC_SOLID_TORUS, "TORUS", 0, "Torus", "Exact torus"},
    {0, nullptr, 0, nullptr, nullptr},
};

const EnumPropertyItem rna_enum_analytic_feature_type_items[] = {
    {ANALYTIC_FEATURE_SHELL, "SHELL", 0, "Shell", "Hollow the solid by a wall thickness"},
    {ANALYTIC_FEATURE_DRAFT, "DRAFT", 0, "Draft", "Taper the solid by an angle"},
    {ANALYTIC_FEATURE_HOLE, "HOLE", 0, "Hole", "Cylindrical hole"},
    {ANALYTIC_FEATURE_PATTERN, "PATTERN", 0, "Pattern", "Linear copy pattern"},
    {0, nullptr, 0, nullptr, nullptr},
};

#ifdef RNA_RUNTIME

static void rna_AnalyticSolid_update(Main * /*bmain*/, Scene * /*scene*/, PointerRNA *ptr)
{
  DEG_id_tag_update(ptr->owner_id, ID_RECALC_GEOMETRY);
  WM_main_add_notifier(NC_OBJECT | ND_DRAW, nullptr);
  WM_main_add_notifier(NC_GEOM | ND_DATA, ptr->owner_id);
}

#else

static void rna_def_analytic_feature(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "AnalyticFeature", nullptr);
  RNA_def_struct_sdna(srna, "AnalyticFeature");
  RNA_def_struct_ui_text(srna, "Analytic Feature", "Stored shell, draft, hole, or pattern");

  prop = RNA_def_property(srna, "type", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_items(prop, rna_enum_analytic_feature_type_items);
  RNA_def_property_ui_text(prop, "Type", "Feature applied when the display mesh is rebuilt");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "thickness", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_ui_text(prop, "Thickness", "Shell wall thickness");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "angle", PROP_FLOAT, PROP_ANGLE);
  RNA_def_property_ui_text(prop, "Angle", "Draft angle");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "radius", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_ui_text(prop, "Radius", "Hole radius");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "depth", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_ui_text(prop, "Depth", "Hole length");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "count", PROP_INT, PROP_NONE);
  RNA_def_property_range(prop, 1, 64);
  RNA_def_property_ui_text(prop, "Count", "Pattern copies, including the original");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "spacing", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_ui_text(prop, "Spacing", "Distance between pattern copies");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "axis", PROP_FLOAT, PROP_DIRECTION);
  RNA_def_property_ui_text(prop, "Axis", "Hole or pattern direction");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "center", PROP_FLOAT, PROP_TRANSLATION);
  RNA_def_property_ui_text(prop, "Center", "Hole center");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");
}

static void rna_def_analytic_solid(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "AnalyticSolid", "ID");
  RNA_def_struct_ui_text(
      srna, "Analytic Solid", "Exact solid with stored shell, draft, hole, and pattern features");
  RNA_def_struct_ui_icon(srna, ICON_MESH_DATA);

  prop = RNA_def_property(srna, "primitive", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_items(prop, rna_enum_analytic_primitive_items);
  RNA_def_property_ui_text(prop, "Primitive", "Exact analytic type");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "radius", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_ui_text(prop, "Radius", "Cylinder, sphere, or torus major radius");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "radius_minor", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_ui_text(prop, "Minor Radius", "Torus tube radius");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "height", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_ui_text(prop, "Height", "Cylinder height");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "width", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_ui_text(prop, "Width", "Plane width");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "depth", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_ui_text(prop, "Depth", "Plane depth");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "tess_u", PROP_INT, PROP_NONE);
  RNA_def_property_range(prop, 1, 128);
  RNA_def_property_ui_text(prop, "Resolution U", "Display tessellation around the primitive");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "tess_v", PROP_INT, PROP_NONE);
  RNA_def_property_range(prop, 1, 128);
  RNA_def_property_ui_text(prop, "Resolution V", "Display tessellation along the primitive");
  RNA_def_property_update(prop, 0, "rna_AnalyticSolid_update");

  prop = RNA_def_property(srna, "features", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_struct_type(prop, "AnalyticFeature");
  RNA_def_property_ui_text(
      prop, "Features", "Shell, draft, hole, and pattern steps rebuilt into the display mesh");
}

void RNA_def_solid(BlenderRNA *brna)
{
  rna_def_analytic_feature(brna);
  rna_def_analytic_solid(brna);
}

#endif

}  // namespace blender

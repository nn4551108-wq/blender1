/*
 * ***** BEGIN GPL LICENSE BLOCK *****
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version. 
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software Foundation,
 * Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301, USA.
 *
 * The Original Code is Copyright (C) 2007 Blender Foundation.
 * All rights reserved.
 *
 * 
 * Contributor(s): Blender Foundation
 *
 * ***** END GPL LICENSE BLOCK *****
 */

#ifndef __IO_RHINO_IMPORT_H__
#define __IO_RHINO_IMPORT_H__

#include "BKE_context.hh"

class ON_Curve;
class ON_Surface;
class ON_Brep;
class ON_BrepLoop;
class ON_BrepFace;
class ON_Interval;
class ON_3dmObjectAttributes;
class ONX_Model;

namespace blender {

struct wmOperatorType;
struct wmOperator;
struct Object;
struct Nurb;
struct ReportList;
struct RhinoImport;

Object *import_nurbs_curve(bContext *C, ReportList *reports, const ON_Curve *curve, const char *name);
Object *import_nurbs_surface(bContext *C,
                             ReportList *reports,
                             const ON_Surface *surface,
                             const ON_Brep *brep,
                             const ON_BrepFace *face,
                             const char *name);
void add_loop_trim(ReportList *reports,
                   const char *name,
                   Nurb *nu,
                   const ON_BrepLoop &loop,
                   const ON_Interval &dom_u,
                   const ON_Interval &dom_v,
                   bool write_closure_outer);
int import_brep(RhinoImport &importer,
                const ON_Brep &brep,
                const char *name,
                const ON_3dmObjectAttributes *attr,
                bool from_extrusion);

RhinoImport *rhino_import_session_begin(bContext *C, ReportList *reports, const ONX_Model *model);
void rhino_import_session_end(RhinoImport *importer);
void rhino_import_build_layers(RhinoImport *importer);
void rhino_import_adopt(RhinoImport *importer,
                        Object *ob,
                        const ON_3dmObjectAttributes *attr,
                        const char *geometry);

void WM_OT_rhino_import(wmOperatorType *ot);
int rhino_import(bContext *C, wmOperator *op);

void WM_OT_step_import(wmOperatorType *ot);
void WM_OT_step_export(wmOperatorType *ot);

}  // namespace blender

#endif

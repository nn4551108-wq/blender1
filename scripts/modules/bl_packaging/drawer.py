# SPDX-License-Identifier: GPL-2.0-or-later
"""Two independent v0.1 documents with explicit, fail-closed fit references.

Only display transforms depend on the drawer control. JSON, sketches and UVs do
not depend on it. Whole folded components translate; this is not a folding solver.
"""
from copy import deepcopy
import hashlib
import json
import math
from uuid import uuid4

from . import finite_crease, folding, structures
from .document import Diagnostic

SCHEMA='DRAWER_TWO_COMPONENT_FIT_V1'
KEY='fit_assembly'


def source_hash(document):
    data=document.to_dict()
    data['extensions'].pop(KEY,None)
    data.pop('diagnostics',None)
    return hashlib.sha256(json.dumps(data,sort_keys=True,separators=(',',':')).encode('utf8')).hexdigest()


def related(document):
    return document.extensions.get(KEY) is not None


def roots(document):
    import bpy
    from . import blender as adapter
    link=document.extensions.get(KEY)
    if (not isinstance(link,dict) or link.get('schema')!=SCHEMA or
            set(link)!={'schema','assembly_id','role','sleeve_id','tray_id','sources'} or
            link['role'] not in ('SLEEVE','TRAY') or not isinstance(link['assembly_id'],str)):
        raise ValueError('DRAWER_LINK_INVALID')
    result={}
    for role in ('SLEEVE','TRAY'):
        object_id=link[role.lower()+'_id']
        candidates=[o for o in bpy.context.scene.objects if adapter.DOCUMENT_KEY in o and
                    o.get(adapter.OBJECT_ID_KEY)==object_id]
        if len(candidates)!=1:
            raise ValueError('DRAWER_COMPONENT_MISSING_OR_AMBIGUOUS: '+role)
        result[role]=candidates[0]
    return result


def validate_links(document):
    if not related(document):
        return []
    from . import blender as adapter
    from .validation import validate
    try:
        components=roots(document)
        link=document.extensions[KEY]
        docs={role:adapter.load(root) for role,root in components.items()}
        for role,doc in docs.items():
            row=doc.extensions.get(KEY,{})
            expected=dict(link,role=role)
            if row!=expected or source_hash(doc)!=link['sources'].get(doc.object_id):
                raise ValueError('DRAWER_SOURCE_CHANGED: '+role)
            if any(d.severity=='ERROR' for d in validate(doc)+adapter.validate_references(doc,adapter.owners(components[role],doc))):
                raise ValueError('DRAWER_COMPONENT_REFERENCE_INVALID: '+role)
        if docs['SLEEVE'].template_id!=structures.SLEEVE or docs['TRAY'].template_id!=structures.TRAY:
            raise ValueError('DRAWER_COMPONENT_TEMPLATE_INVALID')
        for source,target in (('ITEM_WIDTH','OUTER_WIDTH'),('ITEM_LENGTH','OUTER_LENGTH'),('ITEM_HEIGHT','OUTER_HEIGHT')):
            if abs(docs['SLEEVE'].parameters[source].value-docs['TRAY'].parameters[target].value)>.0001:
                raise ValueError('DRAWER_FIT_DIMENSION_DRIFT')
        if document.object_id!=docs[link['role']].object_id:
            raise ValueError('DRAWER_SELF_REFERENCE_INVALID')
        return []
    except (ValueError,KeyError,TypeError) as error:
        return [Diagnostic('DRAWER_REFERENCE_INVALID','ERROR',str(error),source='REFERENCE')]


def link(sleeve_root,tray_root,*,assembly_id=None):
    from . import blender as adapter
    docs=[adapter.check(root,persist=False) for root in (sleeve_root,tray_root)]
    if any(d.severity=='ERROR' for doc in docs for d in doc.diagnostics):
        raise ValueError('DRAWER_SOURCE_INVALID')
    if related(docs[0]) or related(docs[1]):
        raise ValueError('DRAWER_ALREADY_LINKED')
    s,t=docs
    if s.template_id!=structures.SLEEVE or t.template_id!=structures.TRAY:
        raise ValueError('DRAWER_COMPONENT_TEMPLATE_INVALID')
    for a,b in (('ITEM_WIDTH','OUTER_WIDTH'),('ITEM_LENGTH','OUTER_LENGTH'),('ITEM_HEIGHT','OUTER_HEIGHT')):
        if abs(s.parameters[a].value-t.parameters[b].value)>.0001:
            raise ValueError('DRAWER_FIT_DIMENSION_DRIFT')
    common={'schema':SCHEMA,'assembly_id':assembly_id or uuid4().hex,'sleeve_id':s.object_id,'tray_id':t.object_id,
            'sources':{doc.object_id:source_hash(doc) for doc in docs}}
    for root,doc,role in zip((sleeve_root,tray_root),docs,('SLEEVE','TRAY')):
        doc.extensions[KEY]=dict(common,role=role)
        adapter.attach(root,doc)
    return s,t


def recalculate_pair(context,root,*,tray_parameters=None,clearance=None,sleeve_length=None):
    """Atomic source update with explicit reference refresh; never relink a broken source."""
    import bpy
    from . import blender as adapter, preview
    doc=preview.valid_document(root)
    components=roots(doc)
    docs={role:adapter.load(obj) for role,obj in components.items()}
    copies={role:obj.data.copy() for role,obj in components.items()}
    original_json={role:obj[adapter.DOCUMENT_KEY] for role,obj in components.items()}
    enabled={role:obj.get(preview.ENABLED,False) for role,obj in components.items()}
    shown={role:preview.find(obj) for role,obj in components.items()}
    meshes={role:obj.data.copy() for role,obj in shown.items() if obj is not None}
    matrices={role:obj.matrix_world.copy() for role,obj in shown.items() if obj is not None}
    states={obj.as_pointer():deepcopy(preview.STATES.get(obj.as_pointer(),{})) for obj in components.values()}
    try:
        with preview.suspended():
            for role,obj in components.items():
                detached=deepcopy(docs[role])
                detached.extensions.pop(KEY)
                adapter.attach(obj,detached)
                obj[preview.ENABLED]=False
            tray=adapter.recalculate(context,components['TRAY'],tray_parameters)
            p=tray.parameters
            values={a:p[b].value for a,b in (('ITEM_WIDTH','OUTER_WIDTH'),('ITEM_LENGTH','OUTER_LENGTH'),
                ('ITEM_HEIGHT','OUTER_HEIGHT'),('THICKNESS','THICKNESS'),
                ('COMPRESSED_CALIPER','COMPRESSED_CALIPER'),('BEND_WIDTH','BEND_WIDTH'))}
            if clearance is not None:
                values['SLIDE_CLEARANCE']=clearance
            if sleeve_length is not None:
                values['AXIAL_LENGTH']=sleeve_length
            adapter.recalculate(context,components['SLEEVE'],values)
            linked=link(components['SLEEVE'],components['TRAY'],assembly_id=doc.extensions[KEY]['assembly_id'])
            # Build the full geometry audit before publishing either derived mesh.
            if not verify_translation(*linked)['continuous_translation_passed']:
                raise ValueError('DRAWER_FIT_ASSEMBLY_FAILED')
            for role,updated in zip(('SLEEVE','TRAY'),linked):
                components[role][preview.ENABLED]=enabled[role]
                if enabled[role]:
                    preview.ensure(components[role],updated)
            position(linked[0])
            return linked
    except Exception:
        with preview.suspended():
            for role,obj in components.items():
                failed=obj.data
                obj.data=copies.pop(role)
                if not failed.users:
                    bpy.data.curves.remove(failed)
                obj[adapter.DOCUMENT_KEY]=original_json[role]
                obj[preview.ENABLED]=enabled[role]
                if role in meshes:
                    failed_mesh=shown[role].data
                    shown[role].data=meshes.pop(role)
                    shown[role].matrix_world=matrices[role]
                    if not failed_mesh.users:
                        bpy.data.meshes.remove(failed_mesh)
                preview.STATES[obj.as_pointer()]=states[obj.as_pointer()]
        raise
    finally:
        for data in copies.values():
            if not data.users:
                bpy.data.curves.remove(data)
        for mesh in meshes.values():
            if not mesh.users:
                bpy.data.meshes.remove(mesh)


def create(context, *, tray_parameters=None, clearance=.6, sleeve_length=120.):
    from . import blender as adapter, preview
    created=[]
    with preview.suspended():
        try:
            tray,tdoc=adapter.create(context,structures.TRAY,tray_parameters,make_preview=False)
            created.append(tray)
            p=tdoc.parameters
            values={a:p[b].value for a,b in (('ITEM_WIDTH','OUTER_WIDTH'),('ITEM_LENGTH','OUTER_LENGTH'),
                ('ITEM_HEIGHT','OUTER_HEIGHT'),('THICKNESS','THICKNESS'),
                ('COMPRESSED_CALIPER','COMPRESSED_CALIPER'),('BEND_WIDTH','BEND_WIDTH'))}
            values.update(SLIDE_CLEARANCE=clearance,AXIAL_LENGTH=sleeve_length)
            sleeve,sdoc=adapter.create(context,structures.SLEEVE,values,make_preview=False)
            created.append(sleeve)
            docs=link(sleeve,tray)
            # The two source sketches remain separate, editable planar objects.
            tray.location.y=-(p['OUTER_HEIGHT'].value*2+p['OUTER_LENGTH'].value+40)*tray.scale.y
            for root,doc in zip((sleeve,tray),docs):
                root.packaging_fold_t=1.
                root.packaging_use_thickness=True
                preview.ensure(root,doc)
            position(docs[0],0.)
            context.view_layer.objects.active=sleeve
            return sleeve,tray
        except Exception:
            import bpy
            ids={root.get(adapter.OBJECT_ID_KEY) for root in created}
            for obj in list(context.scene.objects):
                if obj.get(adapter.OBJECT_ID_KEY) in ids:
                    data=obj.data
                    bpy.data.objects.remove(obj,do_unlink=True)
                    if data and not data.users:
                        (bpy.data.curves if isinstance(data,bpy.types.Curve) else bpy.data.meshes).remove(data)
            raise


def state(sleeve_document,tray_document,u=0.):
    if isinstance(u,bool) or not isinstance(u,(float,int)) or not math.isfinite(u) or not 0<=u<=1:
        raise ValueError('DRAWER_TRAVEL_RANGE')
    sleeve=structures.evaluate(sleeve_document,1.)
    tray=structures.evaluate(tray_document,1.)
    item=structures.item_envelope(sleeve_document,sleeve)
    vertices=[p for solid in tray['solids'].values() for p in solid['vertices']]
    low=[min(p[i] for p in vertices) for i in range(3)]
    high=[max(p[i] for p in vertices) for i in range(3)]
    offset=[item['origin_mm'][i]-low[i] for i in range(3)]
    stroke=item['origin_mm'][1]+(high[1]-low[1])+sleeve_document.parameters['SLIDE_CLEARANCE'].value
    offset[1]-=u*stroke
    moved={}
    for key,solid in tray['solids'].items():
        moved[key]=dict(solid,vertices=[tuple(p[i]+offset[i] for i in range(3)) for p in solid['vertices']])
    fixed=list(sleeve['solids'].values())
    moving=list(moved.values())
    hits=folding._native.contacts(fixed+moving,.0001)
    cross=[row for row in hits if row[0]<len(fixed)<=row[1] and row[2]['kind']=='PENETRATION']
    return {'sleeve':sleeve,'tray':tray,'moving_solids':moved,'offset_mm':offset,'stroke_mm':stroke,
            'cross_object_penetrations':cross,'component_assemblies_passed':
            sleeve['collision']['assembly']['passed'] and tray['collision']['assembly']['passed'],
            'passed':not cross and sleeve['collision']['assembly']['passed'] and tray['collision']['assembly']['passed']}


def verify_translation(sleeve_document,tray_document):
    start=state(sleeve_document,tray_document,0.)
    fixed=list(start['sleeve']['solids'].values())
    moving=list(start['moving_solids'].values())
    forward=folding._native.translation_sweep(fixed,moving,(0.,-start['stroke_mm'],0.),.0001)
    end=state(sleeve_document,tray_document,1.)
    backward=folding._native.translation_sweep(fixed,list(end['moving_solids'].values()),
                                               (0.,start['stroke_mm'],0.),.0001)
    return {'method':'CPP_FIXED_ORIENTATION_TRANSLATION_SAT_V1','scope':'FOLDED_COMPONENTS_SLIDE_ONLY',
            'checked_cross_pairs':len(fixed)*len(moving),'stroke_mm':start['stroke_mm'],
            'forward_penetration_intervals':forward,'backward_penetration_intervals':backward,
            'continuous_translation_passed':start['passed'] and end['passed'] and not forward and not backward,
            'rotation_path_proven':False,'smooth_shell_proven':False,'calibration':'UNCALIBRATED',
            'sources':[finite_crease.fingerprint(sleeve_document),finite_crease.fingerprint(tray_document)]}


def position(document,u=None):
    from . import blender as adapter, preview
    from mathutils import Matrix
    components=roots(document)
    failures=validate_links(document)
    if failures:
        raise ValueError('DRAWER_REFERENCE_INVALID: '+failures[0].message)
    s,t=(adapter.load(components[role]) for role in ('SLEEVE','TRAY'))
    u=float(components['SLEEVE'].packaging_slide_u) if u is None else u
    value=state(s,t,u)
    sleeve_preview,shown=(preview.find(components[role]) for role in ('SLEEVE','TRAY'))
    if shown is not None and sleeve_preview is not None:
        import bpy
        bpy.context.view_layer.update()
        if all(float(root.packaging_fold_t)==1. for root in components.values()):
            shown.matrix_world=sleeve_preview.matrix_world@Matrix.Translation(value['offset_mm'])
        else:
            xs=[p[0] for b in t.boundaries.values() for p in (b.start_mm,b.end_mm)]
            shown.matrix_world=components['TRAY'].matrix_world@Matrix.Translation((max(xs)-min(xs)+30.,0.,0.))
        shown['packaging_slide_u_displayed']=u
        shown['packaging_slide_stroke_mm']=value['stroke_mm']
        shown['packaging_slide_cross_penetrations']=len(value['cross_object_penetrations'])
    return value

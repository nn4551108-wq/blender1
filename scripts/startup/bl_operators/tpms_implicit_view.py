# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""GPU display adapter for the C++ generated conservative implicit-field program."""

import hashlib
import json
import time

import bpy
import gpu
import numpy as np
from gpu_extras.batch import batch_for_shader
from mathutils import Matrix

HANDLE = None
PROGRAMS = {}
TEXTURES = {}

FRAGMENT = r'''
float material_value(vec3 p) {
  float value = field_value(p);
  if (field_view.options.z > 0.5) value = max(value, field_box(p,
      (field_view.bounds_min.xyz+field_view.bounds_max.xyz)*0.5,
      (field_view.bounds_max.xyz-field_view.bounds_min.xyz)*0.5));
  if (field_view.options.w > 0.5) value=max(value,dot(p,field_view.plane.xyz)-field_view.plane.w);
  return value;
}
void main() {
  vec4 a=field_view.inv_viewproj*vec4(screen_uv*2.0-1.0,-1.0,1.0);
  vec4 b=field_view.inv_viewproj*vec4(screen_uv*2.0-1.0,1.0,1.0);
  vec3 ro=(field_view.world_to_local*vec4(a.xyz/a.w,1.0)).xyz;
  vec3 rf=(field_view.world_to_local*vec4(b.xyz/b.w,1.0)).xyz;
  vec3 rd=normalize(rf-ro);
  vec3 safe_rd=vec3(abs(rd.x)<1e-12 ? 1e-12 : rd.x,abs(rd.y)<1e-12 ? 1e-12 : rd.y,abs(rd.z)<1e-12 ? 1e-12 : rd.z);
  vec3 t0=(field_view.bounds_min.xyz-ro)/safe_rd, t1=(field_view.bounds_max.xyz-ro)/safe_rd;
  vec3 low=min(t0,t1), high=max(t0,t1);
  float t=max(0.0,max(low.x,max(low.y,low.z)));
  float end=min(high.x,min(high.y,high.z));
  if(t>end) discard;
  float eps=field_view.options.x, bound=max(field_view.options.y,1.0);
  vec3 p=ro+rd*t;
  bool outside=any(lessThan(ro,field_view.bounds_min.xyz)) || any(greaterThan(ro,field_view.bounds_max.xyz));
  bool hit=outside && field_view.options.z>0.5 && field_value(p+rd*eps*0.25)<=0.0 &&
           (field_view.options.w<0.5 || dot(p,field_view.plane.xyz)<=field_view.plane.w);
  float previous_t=t, previous_value=material_value(p);
  for(int i=0;i<1024 && !hit;i++) {
    p=ro+rd*t;
    float f=material_value(p);
    if(f==0.0) { hit=true; break; }
    if(i>0 && (f<0.0)!=(previous_value<0.0)) {
      float low_t=previous_t, high_t=t;
      for(int j=0;j<8;j++) {
        float mid_t=(low_t+high_t)*0.5;
        if((material_value(ro+rd*mid_t)<0.0)==(previous_value<0.0)) low_t=mid_t;
        else high_t=mid_t;
      }
      t=(low_t+high_t)*0.5;
      p=ro+rd*t;
      hit=true; break;
    }
    previous_value=f; previous_t=t;
    t+=max(abs(f)/bound*0.9,eps*0.2);
    if(t>end) break;
  }
  if(!hit) discard;
  vec3 n=vec3(material_value(p+vec3(eps,0,0))-material_value(p-vec3(eps,0,0)),
              material_value(p+vec3(0,eps,0))-material_value(p-vec3(0,eps,0)),
              material_value(p+vec3(0,0,eps))-material_value(p-vec3(0,0,eps)));
  n=normalize(mat3(field_view.local_to_world)*n);
  float light=0.30+0.55*abs(dot(n,normalize(vec3(0.5,-0.4,0.8))))+0.15*abs(dot(n,normalize(vec3(-0.7,0.2,0.4))));
  vec3 color=field_view.color.xyz;
  if(field_view.color.w>1.5) {
    float hint=field_material_hint(p);
    if(hint>0.5) color=hint>1.5?vec3(0.95,0.18,0.12):vec3(0.25,0.88,0.4);
  }
  if(field_view.options.w>0.5 && abs(dot(p,field_view.plane.xyz)-field_view.plane.w)<eps*bound*2.0)
    color=vec3(0.95,0.55,0.12);
  fragColor=vec4(color*light,1.0);
  vec4 clip=field_view.viewproj*field_view.local_to_world*vec4(p,1.0);
  gl_FragDepth=clip.z/clip.w*0.5+0.5;
}
'''


def prepare(program, previous=None):
    key = hashlib.sha256(program['source'].encode()).hexdigest()
    cached = PROGRAMS.get(key)
    if cached is None:
        info = gpu.types.GPUShaderCreateInfo()
        info.typedef_source('struct FieldParams { vec4 data[768]; }; '
                            'struct FieldView { mat4 inv_viewproj; mat4 world_to_local; mat4 local_to_world; '
                            'mat4 viewproj; vec4 bounds_min; vec4 bounds_max; vec4 options; vec4 plane; vec4 color; };')
        info.uniform_buf(0, 'FieldParams', 'field_params')
        info.uniform_buf(1, 'FieldView', 'field_view')
        interface = gpu.types.GPUStageInterfaceInfo('implicit_screen_interface')
        interface.smooth('VEC2', 'screen_uv')
        info.vertex_in(0, 'VEC2', 'position')
        info.vertex_out(interface)
        info.fragment_out(0, 'VEC4', 'fragColor')
        info.depth_write('ANY')
        for i in range(len(program['grids'])):
            info.sampler(i, 'FLOAT_3D', 'field_grid%d' % i)
        info.vertex_source('void main() { screen_uv=position*0.5+0.5; gl_Position=vec4(position,0.0,1.0); }')
        info.fragment_source(program['source'] + FRAGMENT)
        shader = gpu.shader.create_from_info(info)
        batch = batch_for_shader(shader, 'TRIS', {'position': [(-1, -1), (1, -1), (1, 1),
                                                              (-1, -1), (1, 1), (-1, 1)]})
        cached = (shader, batch)
        if len(PROGRAMS) > 12:
            PROGRAMS.clear()
        PROGRAMS[key] = cached
    textures = []
    for resource in program['grids']:
        texture = TEXTURES.get(resource['key'])
        if texture is None:
            data = np.frombuffer(resource['values'], dtype=np.float32)
            texture = gpu.types.GPUTexture(size=resource['size'], format='R32F',
                                           data=gpu.types.Buffer('FLOAT', len(data), data))
            texture.filter_mode(True)
            texture.extend_mode('REPEAT' if resource['periodic'] else 'EXTEND')
            if len(TEXTURES) > 16:
                TEXTURES.clear()
            TEXTURES[resource['key']] = texture
        textures.append(texture)
    params = np.frombuffer(program['parameters'], dtype=np.float32)
    parameters = gpu.types.GPUUniformBuf(gpu.types.Buffer('FLOAT', len(params), params))
    return dict(shader=cached[0], batch=cached[1], parameters=parameters, textures=textures,
                key=key, frames=0, last_frame_time=0.0, generation_draws=[])


def matrix_data(matrix):
    return np.asarray(matrix, dtype=np.float32).T.ravel()


def draw():
    from . import tpms_implicit as design
    context = bpy.context
    if not context.region_data or context.space_data.type != 'VIEW_3D':
        return
    projection = context.region_data.perspective_matrix
    for obj in context.visible_objects:
        if not design.is_design(obj):
            continue
        state = design.RUNTIMES.get(design.runtime_key(obj), {})
        display = state.get('display')
        if display is None:
            continue
        try:
            if obj.get('tpms_implicit_status') == 'SOURCE_INVALID':
                continue
            design.metric_check(obj, design.read_graph(obj))
            graph = json.loads(state['compiled_graph'])
            stats = design.native.statistics(state['graph'])
            m = obj.matrix_world
            minimum, maximum = graph['minimum'], graph['maximum']
            active = context.active_object == obj
            stale = state.get('compiled_graph') != obj[design.GRAPH_KEY] or obj.get('tpms_implicit_status') in {
                'SOURCE_STALE', 'FAILED_PREVIOUS_RETAINED', 'CANCELLED_PREVIOUS_RETAINED', 'STALE_RESULT_DISCARDED'}
            color = (0.95, 0.58, 0.2) if stale else (0.12, 0.66, 0.83) if active else (0.40, 0.62, 0.75)
            scalars = np.asarray([*minimum, 0, *maximum, 0,
                                  obj.get('tpms_implicit_display_tolerance_mm', 0.004) / graph['millimeters_per_unit'], max(stats['lipschitz'], 1.0), float(graph.get('clip', True)),
                                  float(obj.get('tpms_implicit_section', False)),
                                  0, 0, 1, obj.get('tpms_implicit_section_offset', 0.0), *color,
                                  2 if obj.get('tpms_material_preview_regions', False) else 1], dtype=np.float32)
            data = np.concatenate((matrix_data(projection.inverted()), matrix_data(m.inverted()),
                                   matrix_data(m), matrix_data(projection), scalars))
            view = gpu.types.GPUUniformBuf(gpu.types.Buffer('FLOAT', len(data), data))
            shader = display['shader']
            shader.bind()
            shader.uniform_block('field_params', display['parameters'])
            shader.uniform_block('field_view', view)
            for i, texture in enumerate(display['textures']):
                shader.uniform_sampler('field_grid%d' % i, texture)
            gpu.state.depth_test_set('LESS_EQUAL')
            gpu.state.depth_mask_set(True)
            display['batch'].draw(shader)
            gpu.state.depth_mask_set(False)
            gpu.state.depth_test_set('NONE')
            display['frames'] += 1
            display['last_frame_time'] = time.perf_counter()
            if display.get('last_drawn_revision') != state['display_revision']:
                display['last_drawn_revision'] = state['display_revision']
                display['generation_draws'].append((state['display_revision'], time.perf_counter()))
                state['visible_seconds'] = time.perf_counter() - state['request_time']
        except Exception as exc:
            state['draw_error'] = str(exc)
            obj['tpms_implicit_error'] = str(exc)


def ensure_draw():
    global HANDLE
    if not bpy.app.background and HANDLE is None:
        HANDLE = bpy.types.SpaceView3D.draw_handler_add(draw, (), 'WINDOW', 'POST_VIEW')


def remove_draw():
    global HANDLE
    if HANDLE is not None:
        bpy.types.SpaceView3D.draw_handler_remove(HANDLE, 'WINDOW')
        HANDLE = None
    PROGRAMS.clear()
    TEXTURES.clear()


classes = ()

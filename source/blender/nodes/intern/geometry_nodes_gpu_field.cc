/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 */

#include <atomic>
#include <condition_variable>
#include <memory>
#include <shared_mutex>
#include <sstream>

#include <xxhash.h>

#include "BLI_array.hh"
#include "BLI_color_types.hh"
#include "BLI_generic_array.hh"
#include "BLI_implicit_sharing.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_base_c.hh"
#include "BLI_mutex.hh"
#include "BLI_resource_scope.hh"
#include "BLI_task.hh"
#include "BLI_threads.hh"
#include "BLI_unique_hash.hh"

#include "DNA_customdata_types.h"

#include "BKE_anonymous_attribute_id.hh"
#include "BKE_attribute_storage.hh"
#include "BKE_curves.hh"
#include "BKE_deform.hh"
#include "BKE_geometry_fields.hh"
#include "BKE_geometry_set.hh"
#include "BKE_list.hh"
#include "BKE_mesh.hh"
#include "BKE_pointcloud.hh"
#include "BKE_type_conversions.hh"

#include "DEG_depsgraph.hh"

#include "FN_field_evaluation.hh"

#include "GPU_capabilities.hh"
#include "GPU_compute.hh"
#include "GPU_context.hh"
#include "GPU_material.hh"
#include "GPU_shader.hh"
#include "GPU_state.hh"
#include "GPU_storage_buffer.hh"
#include "GPU_thread_context.hh"
#include "GPU_uniform_buffer.hh"
#include "GPU_vertex_buffer.hh"

#include "gpu_shader_create_info.hh"
#include "gpu_shader_geometry_field_defines.hh"

#include "IMB_colormanagement.hh"

#include "CLG_log.h"

#include "NOD_geometry_nodes_gpu_field.hh"
#include "NOD_multi_function_gpu.hh"

namespace blender::nodes::gpu_field {

static CLG_LogRef LOG = {"nodes.gpu_field"};

static std::atomic<bool> gpu_evaluation_forced = false;

void set_forced(const bool forced)
{
  gpu_evaluation_forced = forced;
}

bool is_forced()
{
  return gpu_evaluation_forced;
}

/* -------------------------------------------------------------------- */
/** \name Supported Types
 * \{ */

/** How values of a type are represented in the shader and in GPU buffers. */
struct GPUTypeInfo {
  GPUType gpu_type;
  /** The values are stored as this many 32-bit components in the buffers. */
  int components;
  bool is_int;
  /** Material library function that passes a value of this type through. */
  const char *set_function;
  /** Function of `gpu_shader_geometry_field_lib.bsl.hh` that stores the result. */
  const char *store_function;
  /** Function of `gpu_shader_geometry_field_lib.bsl.hh` that loads an input. */
  const char *load_function;
  const char *glsl_type;
  gpu::VertAttrType vert_attr_type;
};

static std::optional<GPUTypeInfo> get_gpu_type_info(const CPPType &type)
{
  if (type.is<float>()) {
    return GPUTypeInfo{GPU_FLOAT,
                       1,
                       false,
                       "set_value",
                       "node_geometry_field_store_float",
                       "geometry_field_input_float",
                       "float",
                       gpu::VertAttrType::SFLOAT_32};
  }
  if (type.is<float3>()) {
    return GPUTypeInfo{GPU_VEC3,
                       3,
                       false,
                       "set_rgb",
                       "node_geometry_field_store_float3",
                       "geometry_field_input_float3",
                       "float3",
                       gpu::VertAttrType::SFLOAT_32_32_32};
  }
  if (type.is<ColorGeometry4f>()) {
    return GPUTypeInfo{GPU_VEC4,
                       4,
                       false,
                       "set_rgba",
                       "node_geometry_field_store_float4",
                       "geometry_field_input_float4",
                       "float4",
                       gpu::VertAttrType::SFLOAT_32_32_32_32};
  }
  if (type.is<int>()) {
    return GPUTypeInfo{GPU_INT,
                       1,
                       true,
                       "set_int",
                       "node_geometry_field_store_int",
                       "geometry_field_input_int",
                       "int",
                       gpu::VertAttrType::SINT_32};
  }
  if (type.is<bool>()) {
    return GPUTypeInfo{GPU_BOOL,
                       1,
                       true,
                       "set_bool",
                       "node_geometry_field_store_bool",
                       "geometry_field_input_bool",
                       "bool",
                       gpu::VertAttrType::SINT_32};
  }
  return std::nullopt;
}

static int64_t gpu_element_size_in_bytes(const GPUTypeInfo &type_info)
{
  return int64_t(type_info.components) * int64_t(sizeof(int32_t));
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Field Inputs
 * \{ */

static const bke::AttributeStorage *get_attribute_storage(const bke::GeometryComponent &component)
{
  switch (component.type()) {
    case bke::GeometryComponent::Type::Mesh:
      if (const Mesh *mesh = static_cast<const bke::MeshComponent &>(component).get()) {
        return &mesh->attribute_storage.wrap();
      }
      return nullptr;
    case bke::GeometryComponent::Type::PointCloud:
      if (const PointCloud *pointcloud =
              static_cast<const bke::PointCloudComponent &>(component).get())
      {
        return &pointcloud->attribute_storage.wrap();
      }
      return nullptr;
    case bke::GeometryComponent::Type::Curve:
      if (const Curves *curves = static_cast<const bke::CurveComponent &>(component).get()) {
        return &curves->geometry.attribute_storage.wrap();
      }
      return nullptr;
    default:
      return nullptr;
  }
}

/** Like the attribute accessors, find vertex groups before attributes with the same name. */
static bool has_vertex_group(const bke::GeometryComponent &component, const StringRef name)
{
  switch (component.type()) {
    case bke::GeometryComponent::Type::Mesh:
      if (const Mesh *mesh = static_cast<const bke::MeshComponent &>(component).get()) {
        return BKE_defgroup_name_index(&mesh->vertex_group_names, name) != -1;
      }
      return false;
    case bke::GeometryComponent::Type::Curve:
      if (const Curves *curves = static_cast<const bke::CurveComponent &>(component).get()) {
        return BKE_defgroup_name_index(&curves->geometry.vertex_group_names, name) != -1;
      }
      return false;
    default:
      return false;
  }
}

/**
 * Get the storage of an attribute that can be used for the input without interpolation or
 * conversion, either GPU storage or an array.
 */
static const bke::GList::DataVariant *find_plain_attribute(const bke::GeometryComponent &component,
                                                           const StringRef name,
                                                           const bke::AttrDomain domain,
                                                           const int domain_size,
                                                           const CPPType &type)
{
  const bke::AttributeStorage *storage = get_attribute_storage(component);
  if (!storage || has_vertex_group(component, name)) {
    return nullptr;
  }
  const bke::Attribute *attribute = storage->lookup(name);
  if (!attribute || attribute->domain() != domain || attribute->data().cpp_type() != type ||
      attribute->data().size() != domain_size)
  {
    return nullptr;
  }
  return &attribute->data().data();
}

/**
 * Whether #bke::IDAttributeFieldInput resolves to the `"id"` attribute instead of the element
 * index on this component and domain.
 */
static bool has_id_attribute(const bke::GeometryComponent &component, const bke::AttrDomain domain)
{
  if (!ELEM(domain, bke::AttrDomain::Point, bke::AttrDomain::Instance)) {
    return false;
  }
  const std::optional<bke::AttributeAccessor> attributes = component.attributes();
  if (!attributes) {
    return false;
  }
  const std::optional<bke::AttributeMetaData> meta_data = attributes->lookup_meta_data("id");
  if (!meta_data) {
    return false;
  }
  const CPPType &src_type = bke::attribute_type_to_cpp_type(meta_data->data_type);
  const CPPType &dst_type = CPPType::get<int>();
  return src_type == dst_type ||
         bke::get_implicit_type_conversions().is_convertible(src_type, dst_type);
}

/** An attribute input of the shader, which is loaded from a buffer. */
struct ShaderInput {
  const fn::FieldInput *field_input = nullptr;
  /** Name of the GPU material attribute that represents the input. */
  std::string attribute_name;
  GPUTypeInfo type_info;
  /** The buffer of a GPU attribute, the owner keeps it alive. */
  const gpu::VertBuf *gpu_buffer = nullptr;
  ImplicitSharingPtr<bke::GList::GPUArrayOwner> gpu_buffer_owner;
  /** Values on the CPU, they are uploaded to the GPU. */
  GSpan cpu_values;
  /** Owns #cpu_values when they were evaluated for the input. */
  std::optional<GArray<>> evaluated_values;
  /**
   * Shares #cpu_values when they are the array of an attribute, so that a buffer uploaded before
   * can be reused, see #InputBufferCache.
   */
  const ImplicitSharingInfo *cpu_sharing_info = nullptr;
};

/**
 * Maximum number of field outputs evaluated in a single GPU dispatch.
 */
static int max_outputs_num()
{
  return std::min(GEOMETRY_FIELD_OUTPUT_LEN, GPU_max_compute_shader_storage_blocks());
}

/**
 * Number of attribute inputs that a field shader can read on the GPU. Outputs use bindings
 * `0..GEOMETRY_FIELD_OUTPUT_LEN - 1` and inputs start at `GEOMETRY_FIELD_OUTPUT_LEN`, see
 * #geometry_field::KernelGlobals. Negative when there are not enough storage buffers.
 */
static int max_inputs_num()
{
  return std::min(GEOMETRY_FIELD_INPUT_LEN,
                  GPU_max_compute_shader_storage_blocks() - GEOMETRY_FIELD_OUTPUT_LEN);
}

/**
 * Check that the output and attribute input buffers of a field fit in storage buffers. The shader
 * also indexes them with 32-bit unsigned integers in 4-byte units.
 */
static bool buffers_fit(const int domain_size,
                        const CPPType &output_type,
                        const Set<const fn::FieldInput *> &attribute_inputs)
{
  const int64_t max_size = std::min<int64_t>(GPU_max_storage_buffer_size(), int64_t(4) << 32);
  const std::optional<GPUTypeInfo> output_info = get_gpu_type_info(output_type);
  if (!output_info) {
    return false;
  }
  int64_t type_size = gpu_element_size_in_bytes(*output_info);
  for (const fn::FieldInput *input : attribute_inputs) {
    const std::optional<GPUTypeInfo> input_info = get_gpu_type_info(input->cpp_type());
    if (!input_info) {
      return false;
    }
    type_size = std::max<int64_t>(type_size, gpu_element_size_in_bytes(*input_info));
  }
  return int64_t(domain_size) * type_size <= max_size;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Shader Building
 * \{ */

struct ShaderConstant {
  GPUTypeInfo type_info;
  const void *value = nullptr;
  size_t size = 0;
};

static size_t max_runtime_ubo_size()
{
  /* `vkCmdUpdateBuffer` (used by `VKUniformBuffer::update`) is capped at 64 KiB. */
  constexpr size_t vk_update_buffer_max_size = 65536;
  return std::min<size_t>(size_t(GPU_max_uniform_buffer_size()) & ~size_t(15),
                          vk_update_buffer_max_size);
}

static size_t ubo_slot_byte_size(const GPUType type)
{
  switch (type) {
    case GPU_FLOAT:
    case GPU_INT:
    case GPU_BOOL:
      return 4;
    case GPU_VEC3:
      return 12;
    case GPU_VEC4:
      return 16;
    default:
      return 0;
  }
}

/**
 * Builds the GPU material graph that evaluates a field, and generates the compute shader around
 * it. The structure is similar to the compositor's #ShaderOperation.
 */
class FieldShaderBuilder {
 private:
  const bke::GeometryComponent &component_;
  const bke::AttrDomain domain_;
  const int domain_size_;
  const bool use_id_attribute_;
  const Span<fn::GField> fields_;
  const Span<GPUTypeInfo> output_types_;

  GPUMaterial *material_ = nullptr;
  std::shared_ptr<GPUMaterial> material_owner_;
  bool failed_ = false;

  /** The link of every output of the compiled operations. */
  Map<const fn::FieldOperation *, Array<GPUNodeLink *>> operation_links_;
  Map<const fn::FieldInput *, GPUNodeLink *> input_links_;
  Vector<std::unique_ptr<ShaderInput>> inputs_;
  Vector<ShaderConstant> constants_;

 public:
  FieldShaderBuilder(const bke::GeometryComponent &component,
                     const bke::AttrDomain domain,
                     const int domain_size,
                     const bool use_id_attribute,
                     const Span<fn::GField> fields,
                     const Span<GPUTypeInfo> output_types)
      : component_(component),
        domain_(domain),
        domain_size_(domain_size),
        use_id_attribute_(use_id_attribute),
        fields_(fields),
        output_types_(output_types)
  {
    BLI_assert(fields_.size() == output_types_.size());
    BLI_assert(!fields_.is_empty() && fields_.size() <= GEOMETRY_FIELD_OUTPUT_LEN);
  }

  /**
   * Check if the field can be evaluated on the GPU, without using the GPU, so that unsupported
   * fields don't cost anything.
   */
  static bool is_supported(const fn::GField &field,
                           const bool use_id_attribute,
                           Set<const void *> &checked,
                           Set<const fn::FieldInput *> &attribute_inputs)
  {
    const fn::GField &field_ref = field.deref_field_ref();
    if (!get_gpu_type_info(field_ref.cpp_type())) {
      CLOG_DEBUG(&LOG, "Unsupported type: %s", field_ref.cpp_type().name().c_str());
      return false;
    }
    if (field_ref.get_if_constant()) {
      return true;
    }
    if (const auto *input = std::get_if<fn::GField::Input>(&field_ref.variant())) {
      const fn::FieldInput &field_input = *input->node;
      if (dynamic_cast<const fn::IndexFieldInput *>(&field_input)) {
        return true;
      }
      if (dynamic_cast<const bke::IDAttributeFieldInput *>(&field_input)) {
        if (!use_id_attribute) {
          return true;
        }
        attribute_inputs.add(&field_input);
        if (attribute_inputs.size() > max_inputs_num()) {
          CLOG_DEBUG(&LOG, "Too many attribute inputs for the storage buffers of the GPU");
          return false;
        }
        return true;
      }
      if (dynamic_cast<const bke::AttributeFieldInput *>(&field_input)) {
        attribute_inputs.add(&field_input);
        if (attribute_inputs.size() > max_inputs_num()) {
          CLOG_DEBUG(&LOG, "Too many attribute inputs for the storage buffers of the GPU");
          return false;
        }
        return true;
      }
      CLOG_DEBUG(&LOG, "Unsupported field input: %s", field_input.debug_name().c_str());
      return false;
    }
    const auto *multi_fn = std::get_if<fn::GField::MultiFn>(&field_ref.variant());
    if (!multi_fn) {
      return false;
    }
    const fn::FieldOperation &operation = *multi_fn->node;
    if (!checked.add(&operation)) {
      return true;
    }
    if (!has_gpu_implementation(operation.multi_function())) {
      CLOG_DEBUG(
          &LOG, "Unsupported function: %s", operation.multi_function().debug_name().c_str());
      return false;
    }
    for (const fn::GField &input : operation.inputs()) {
      if (!is_supported(input, use_id_attribute, checked, attribute_inputs)) {
        return false;
      }
    }
    return true;
  }

  /** Create the GPU material, which compiles the shader or finds it in the shader cache. */
  bool build()
  {
    material_ = GPU_material_from_callbacks(
        GPU_MAT_GEOMETRY_NODES, &construct_material_cb, &generate_code_cb, this, 0);
    if (!material_) {
      return false;
    }
    material_owner_ = std::shared_ptr<GPUMaterial>(material_, GPU_material_free_single);
    if (failed_) {
      return false;
    }
    /* GPU functions may use features that are not provided here, like textures or attributes of
     * a mesh batch. */
    if (!GPU_material_textures(material_).is_empty()) {
      return false;
    }
    return this->has_all_inputs() && GPU_material_get_shader(material_) != nullptr;
  }

  /**
   * Use a material that was built for an equal field structure before, see #material_cache_key.
   * Inputs and runtime constants are collected in the same order as when building the material.
   */
  bool use_material(std::shared_ptr<GPUMaterial> material)
  {
    material_owner_ = std::move(material);
    material_ = material_owner_.get();
    Set<const fn::FieldOperation *> visited;
    for (const fn::GField &field : fields_) {
      if (!this->collect_inputs_and_constants(field, visited)) {
        return false;
      }
    }
    return this->has_all_inputs() && this->uniform_layout_matches();
  }

  bool uniform_layout_matches() const
  {
    const GPUMaterialUniformLayout *layout = GPU_material_uniform_layout_get(material_);
    if (!layout) {
      return constants_.is_empty();
    }
    if (layout->ubo_size > max_runtime_ubo_size()) {
      return false;
    }
    for (const GPUMaterialUniformSlot &slot : layout->slots) {
      if (slot.constant_index < 0 || slot.constant_index >= constants_.size()) {
        return false;
      }
      const ShaderConstant &constant = constants_[slot.constant_index];
      const size_t slot_bytes = ubo_slot_byte_size(slot.type);
      if (slot.type != constant.type_info.gpu_type || slot_bytes == 0 ||
          size_t(slot.offset) + slot_bytes > layout->ubo_size)
      {
        return false;
      }
    }
    return true;
  }

  /**
   * Populate `r_ubo_data` with this evaluation's constant values using the cached material's
   * immutable UBO layout. Returns true if the bytes differ from the material's default UBO and a
   * runtime UBO must be updated and bound.
   */
  bool build_runtime_ubo_data(Vector<std::byte, 256> &r_ubo_data) const
  {
    const GPUMaterialUniformLayout *layout = GPU_material_uniform_layout_get(material_);
    if (!layout || layout->ubo_size == 0 || layout->slots.is_empty()) {
      return false;
    }
    r_ubo_data.resize(layout->ubo_size);
    memcpy(r_ubo_data.data(), layout->initial_data.data(), layout->ubo_size);
    for (const GPUMaterialUniformSlot &slot : layout->slots) {
      const ShaderConstant &constant = constants_[slot.constant_index];
      std::byte *dst = r_ubo_data.data() + slot.offset;
      if (slot.type == GPU_BOOL) {
        const uint32_t value = *static_cast<const bool *>(constant.value) ? 1u : 0u;
        memcpy(dst, &value, sizeof(value));
      }
      else {
        memcpy(dst, constant.value, constant.size);
      }
    }
    return memcmp(r_ubo_data.data(), layout->initial_data.data(), layout->ubo_size) != 0;
  }

  GPUMaterial *material() const
  {
    return material_;
  }

  const std::shared_ptr<GPUMaterial> &material_owner() const
  {
    return material_owner_;
  }

  const ShaderInput *find_input(const StringRef attribute_name) const
  {
    for (const std::unique_ptr<ShaderInput> &input : inputs_) {
      if (input->attribute_name == attribute_name) {
        return input.get();
      }
    }
    return nullptr;
  }

  /** Inputs that are loaded from buffers, in the order of their binding slots. */
  Vector<const ShaderInput *> buffer_inputs() const
  {
    Vector<const ShaderInput *> result;
    for (const GPUMaterialAttribute &attribute : GPU_material_attributes(material_)) {
      result.append(this->find_input(attribute.name));
    }
    return result;
  }

 private:
  bool has_all_inputs() const
  {
    for (const GPUMaterialAttribute &attribute : GPU_material_attributes(material_)) {
      if (!this->find_input(attribute.name)) {
        return false;
      }
    }
    return true;
  }

  /** Collect the inputs and constants of the field in the order in which #link_field visits them.
   */
  bool collect_inputs_and_constants(const fn::GField &field,
                                    Set<const fn::FieldOperation *> &visited)
  {
    const fn::GField &field_ref = field.deref_field_ref();
    if (const void *value = field_ref.get_if_constant()) {
      const std::optional<GPUTypeInfo> type_info = get_gpu_type_info(field_ref.cpp_type());
      if (!type_info) {
        return false;
      }
      constants_.append({*type_info, value, size_t(field_ref.cpp_type().size)});
      return true;
    }
    if (const auto *input = std::get_if<fn::GField::Input>(&field_ref.variant())) {
      const fn::FieldInput &field_input = *input->node;
      if (dynamic_cast<const fn::IndexFieldInput *>(&field_input) ||
          (!use_id_attribute_ && dynamic_cast<const bke::IDAttributeFieldInput *>(&field_input)))
      {
        return true;
      }
      for (const std::unique_ptr<ShaderInput> &shader_input : inputs_) {
        if (shader_input->field_input == &field_input) {
          return true;
        }
      }
      const std::optional<GPUTypeInfo> type_info = get_gpu_type_info(field_ref.cpp_type());
      return type_info && this->add_input(field_input, *type_info);
    }
    if (const auto *multi_fn = std::get_if<fn::GField::MultiFn>(&field_ref.variant())) {
      if (!visited.add(multi_fn->node.get())) {
        return true;
      }
      for (const fn::GField &input : multi_fn->node->inputs()) {
        if (!this->collect_inputs_and_constants(input, visited)) {
          return false;
        }
      }
    }
    return true;
  }

  static GPUNodeLink *zero_constant_for_gpu_type(const GPUType type)
  {
    switch (type) {
      case GPU_FLOAT:
        return GPU_constant(0.0f);
      case GPU_VEC2:
        return GPU_constant(float2(0.0f));
      case GPU_VEC3:
        return GPU_constant(float3(0.0f));
      case GPU_VEC4:
        return GPU_constant(float4(0.0f));
      case GPU_INT:
        return GPU_constant(0);
      case GPU_BOOL:
        return GPU_constant(false);
      default:
        BLI_assert_unreachable();
        return GPU_constant(0.0f);
    }
  }

  static void construct_material_cb(void *thunk, GPUMaterial *material)
  {
    FieldShaderBuilder &builder = *static_cast<FieldShaderBuilder *>(thunk);
    builder.material_ = material;
    GPUNodeGraph &graph = GPU_material_node_graph(*material);
    for (const int k : builder.fields_.index_range()) {
      GPUNodeLink *link = builder.link_field(builder.fields_[k]);
      if (!link) {
        builder.failed_ = true;
        /* Still create a valid graph, it is just never used. */
        link = zero_constant_for_gpu_type(builder.output_types_[k].gpu_type);
      }
      GPUNodeLink *store_link = nullptr;
      if (!GPU_node_graph_link(graph,
                               builder.output_types_[k].store_function,
                               {link, GPU_constant(float(k)), GPU_shading_data()},
                               {&store_link}))
      {
        builder.failed_ = true;
        continue;
      }
      GPU_node_graph_add_output_composite(graph, store_link);
    }
  }

  GPUNodeLink *link_field(const fn::GField &field)
  {
    const fn::GField &field_ref = field.deref_field_ref();
    const std::optional<GPUTypeInfo> type_info = get_gpu_type_info(field_ref.cpp_type());
    if (!type_info) {
      return nullptr;
    }
    if (const void *value = field_ref.get_if_constant()) {
      /* Constants are uniforms, so that changing them reuses the cached material and shader. */
      const int32_t constant_index = int32_t(constants_.size());
      constants_.append({*type_info, value, size_t(field_ref.cpp_type().size)});
      GPUNodeLink *uniform = nullptr;
      switch (type_info->gpu_type) {
        case GPU_INT:
          uniform = GPU_uniform(static_cast<const int *>(value));
          break;
        case GPU_BOOL:
          uniform = GPU_uniform(static_cast<const bool *>(value));
          break;
        default:
          uniform = GPU_uniform(static_cast<const float *>(value));
          break;
      }
      GPUNodeGraph &graph = GPU_material_node_graph(*material_);
      GPU_uniform_set_index(uniform, constant_index);
      GPUNodeLink *link = nullptr;
      if (!GPU_node_graph_link(graph, type_info->set_function, {uniform}, {&link})) {
        return nullptr;
      }
      return link;
    }
    if (const auto *input = std::get_if<fn::GField::Input>(&field_ref.variant())) {
      return this->link_field_input(*input->node, *type_info);
    }
    if (const auto *multi_fn = std::get_if<fn::GField::MultiFn>(&field_ref.variant())) {
      const Array<GPUNodeLink *> *links = this->ensure_operation(*multi_fn->node);
      if (!links) {
        return nullptr;
      }
      return (*links)[multi_fn->output_i];
    }
    return nullptr;
  }

  GPUNodeLink *link_field_input(const fn::FieldInput &field_input, const GPUTypeInfo &type_info)
  {
    if (GPUNodeLink *const *link = input_links_.lookup_ptr(&field_input)) {
      return *link;
    }
    GPUNodeGraph &graph = GPU_material_node_graph(*material_);
    if (dynamic_cast<const fn::IndexFieldInput *>(&field_input) ||
        (!use_id_attribute_ && dynamic_cast<const bke::IDAttributeFieldInput *>(&field_input)))
    {
      GPUNodeLink *link = nullptr;
      if (!GPU_node_graph_link(graph, "node_geometry_field_index", {GPU_shading_data()}, {&link}))
      {
        return nullptr;
      }
      input_links_.add(&field_input, link);
      return link;
    }
    const ShaderInput *input = this->add_input(field_input, type_info);
    if (!input) {
      return nullptr;
    }
    GPUNodeLink *link = nullptr;
    if (!GPU_node_graph_link(
            graph,
            type_info.set_function,
            {GPU_node_graph_attribute(graph, CD_AUTO_FROM_NAME, input->attribute_name.c_str())},
            {&link}))
    {
      return nullptr;
    }
    input_links_.add(&field_input, link);
    return link;
  }

  /** Add an input that is loaded from a buffer, and find its values. */
  const ShaderInput *add_input(const fn::FieldInput &field_input, const GPUTypeInfo &type_info)
  {
    if (inputs_.size() >= max_inputs_num()) {
      /* There are no more input buffers. */
      return nullptr;
    }
    auto input = std::make_unique<ShaderInput>();
    input->field_input = &field_input;
    input->type_info = type_info;
    std::optional<StringRef> attribute_name;
    if (const auto *attribute_input = dynamic_cast<const bke::AttributeFieldInput *>(&field_input))
    {
      attribute_name = attribute_input->attribute_name();
    }
    else if (use_id_attribute_ && dynamic_cast<const bke::IDAttributeFieldInput *>(&field_input)) {
      attribute_name = StringRef("id");
    }
    if (attribute_name) {
      input->attribute_name = "geometry_field_input_" + std::to_string(inputs_.size());
      const bke::GList::DataVariant *data = find_plain_attribute(
          component_, *attribute_name, domain_, domain_size_, field_input.cpp_type());
      const auto *gpu_data = data ? std::get_if<bke::GList::GPUData>(data) : nullptr;
      const auto *array_data = data ? std::get_if<bke::GList::ArrayData>(data) : nullptr;
      if (gpu_data) {
        /* The values are on the GPU already, no transfer is necessary. */
        input->gpu_buffer = gpu_data->buffer;
        input->gpu_buffer_owner = gpu_data->sharing_info;
      }
      else if (array_data) {
        /* Upload the values of the attribute without copying them first. */
        input->cpu_values = GSpan(field_input.cpp_type(), array_data->data, domain_size_);
        input->cpu_sharing_info = array_data->sharing_info.get();
      }
      else {
        /* Get the values on the CPU like the CPU evaluation, including domain interpolation and
         * type conversion. */
        const bke::GeometryFieldContext field_context(component_, domain_);
        ResourceScope scope;
        const IndexMask mask(domain_size_);
        GVArray varray = std::get<GVArray>(
            field_input.get_values_for_context({field_context, mask, scope}));
        if (!varray) {
          /* A missing attribute has the default value, like in the CPU evaluation of fields. */
          varray = GVArray::from_single_default(field_input.cpp_type(), domain_size_);
        }
        GArray<> values(field_input.cpp_type(), domain_size_, NoInitialization());
        varray.materialize_to_uninitialized(values.data());
        input->cpu_values = values.as_span();
        input->evaluated_values = std::move(values);
      }
    }
    else {
      return nullptr;
    }
    inputs_.append(std::move(input));
    return inputs_.last().get();
  }

  /** Get the link of every output of the operation, adding its nodes to the graph if necessary. */
  const Array<GPUNodeLink *> *ensure_operation(const fn::FieldOperation &operation)
  {
    if (const Array<GPUNodeLink *> *links = operation_links_.lookup_ptr(&operation)) {
      return links;
    }
    const mf::MultiFunction &fn = operation.multi_function();
    Array<GPUNodeLink *> input_links(operation.inputs().size());
    for (const int i : operation.inputs().index_range()) {
      input_links[i] = this->link_field(operation.inputs()[i]);
      if (!input_links[i]) {
        return nullptr;
      }
    }
    Array<GPUNodeLink *> output_links(fn.param_amount() - input_links.size(), nullptr);
    MultiFunctionGPULinkParams params{
        GPU_material_node_graph(*material_), input_links, output_links};
    if (!link_gpu(fn, params) || output_links.as_span().contains(nullptr)) {
      return nullptr;
    }
    return &operation_links_.lookup_or_add(&operation, std::move(output_links));
  }

  static void generate_code_cb(void *thunk, GPUMaterial *material, GPUCodegenOutput *codegen)
  {
    static_cast<FieldShaderBuilder *>(thunk)->generate_code(material, *codegen);
  }

  /**
   * Generate the code of the field for the compute shader of
   * `gpu_shader_geometry_field_eval.bsl.hh`, and set the compilation constants of its resource
   * table #geometry_field::KernelGlobals. This is only called when the shader is not cached yet.
   * The generated code must only depend on what the cache uses to find the shader: the code of the
   * graph and the names of the attributes.
   */
  void generate_code(GPUMaterial *material, GPUCodegenOutput &codegen)
  {
    using namespace gpu::shader;
    ShaderCreateInfo &info = *reinterpret_cast<ShaderCreateInfo *>(codegen.create_info);

    info.compute_source("gpu_shader_geometry_field_eval.bsl.hh");
    info.compute_function("geometry_field_evaluate");
    info.additional_info("geometry_field_evaluate_infos_");

    /* The uniform buffer of the GPU material is declared by #geometry_field::NodeTreeRes. */
    for (auto &resource : info.batch_resources_) {
      if (resource.bind_type == ShaderCreateInfo::Resource::BindType::UNIFORM_BUFFER &&
          resource.uniformbuf.name == GPU_UBO_BLOCK_NAME)
      {
        info.batch_resources_.remove_first_occurrence_and_reorder(resource);
        break;
      }
    }
    /* The attributes are loaded from the buffers of #geometry_field::Inputs, not from vertex
     * inputs. */
    info.vertex_inputs_.clear();
    info.vertex_out_interfaces_.clear();

    static constexpr const char *output_type_names[GEOMETRY_FIELD_OUTPUT_LEN] = {
        "output_type_0", "output_type_1", "output_type_2", "output_type_3"};
    static constexpr const char *output_component_names[GEOMETRY_FIELD_OUTPUT_LEN] = {
        "output_components_0",
        "output_components_1",
        "output_components_2",
        "output_components_3"};
    for (const int k : IndexRange(GEOMETRY_FIELD_OUTPUT_LEN)) {
      if (k < output_types_.size()) {
        const GPUTypeInfo &output_type = output_types_[k];
        info.compilation_constant(Type::int_t,
                                  output_type_names[k],
                                  output_type.is_int ? GEOMETRY_FIELD_TYPE_INT :
                                                       GEOMETRY_FIELD_TYPE_FLOAT);
        info.compilation_constant(Type::int_t, output_component_names[k], output_type.components);
      }
      else {
        info.compilation_constant(Type::int_t, output_type_names[k], GEOMETRY_FIELD_TYPE_NONE);
        info.compilation_constant(Type::int_t, output_component_names[k], 0);
      }
    }

    /* The code generator refers to the attributes as members of `var_attrs`. */
    std::stringstream declare_attributes;
    std::stringstream load_code;
    int buffer_index = 0;
    for (const GPUMaterialAttribute &attribute : GPU_material_attributes(material)) {
      const ShaderInput *input = this->find_input(attribute.name);
      if (!input || buffer_index >= max_inputs_num()) {
        failed_ = true;
        break;
      }
      const GPUTypeInfo &type_info = input->type_info;
      declare_attributes << "    " << type_info.glsl_type << " v" << attribute.id << ";\n";
      load_code << "  var_attrs.v" << attribute.id << " = " << type_info.load_function << "(kg, "
                << buffer_index << ", sd.index);\n";
      buffer_index++;
    }
    info.compilation_constant(Type::int_t, "input_len", buffer_index);

    /* Like the shader sources processed at build time, the generated code uses the lowered names,
     * #geometry_field::KernelGlobals is `geometry_field_KernelGlobals`. The signature matches the
     * placeholder in `gpu_shader_geometry_field_nodetree_lib.bsl.hh`. The uniforms are accessed
     * as `node_tree.u<id>` by the code generator, like in EEVEE. */
    std::stringstream eval_code;
    eval_code
        << "void nodetree_field(geometry_field_KernelGlobals kg, _ref(ShadingData, sd))\n{\n";
    if (buffer_index > 0) {
      eval_code << "  struct {\n" << declare_attributes.str() << "  } var_attrs;\n";
      eval_code << load_code.str();
    }
    eval_code << codegen.composite.serialized;
    eval_code << "}\n";

    Vector<StringRefNull> dependencies = codegen.composite.dependencies;
    dependencies.prepend("gpu_shader_geometry_field_lib.bsl.hh");

    info.generated_sources.append(
        {"gpu_shader_geometry_field_nodetree_type.bsl.hh", {}, info.typedef_source_generated});
    info.generated_sources.append(
        {"gpu_shader_geometry_field_nodetree_lib.bsl.hh", dependencies, eval_code.str()});
  }
};

/** \} */

/* -------------------------------------------------------------------- */
/** \name Evaluation
 * \{ */

/**
 * Shaders of the cache are shared between threads, and their uniforms are stored in the shader.
 * Binding resources also changes them on some back-ends. So only one thread records commands that
 * use these shaders and resources at a time. Shaders are compiled outside of the lock.
 */
static Mutex dispatch_mutex;

/** Pack 1-byte CPU booleans into 32-bit integers matching the GPU `SINT_32` buffer layout. */
static Array<int32_t> pack_bool_values_for_gpu(const Span<bool> values)
{
  Array<int32_t> packed(values.size(), NoInitialization());
  for (const int64_t i : values.index_range()) {
    packed[i] = values[i] ? 1 : 0;
  }
  return packed;
}

/** Create a device-only buffer with the values. Returns null on failure. */
static std::shared_ptr<gpu::VertBuf> upload_values(const GSpan values,
                                                   const GPUTypeInfo &type_info)
{
  const int64_t buffer_size_in_bytes = values.size() * gpu_element_size_in_bytes(type_info);
  /* The subrange update uses 32-bit byte offsets and lengths. */
  if (buffer_size_in_bytes > UINT_MAX) {
    return nullptr;
  }
  const GPUVertFormat format = GPU_vertformat_from_attribute("value", type_info.vert_attr_type);
  gpu::VertBufPtr buffer(GPU_vertbuf_create_on_device(format, values.size()));
  if (!GPU_vertbuf_use(buffer.get())) {
    return nullptr;
  }
  if (values.type().is<bool>()) {
    const Array<int32_t> packed = pack_bool_values_for_gpu(values.typed<bool>());
    if (!GPU_vertbuf_update_sub(buffer.get(), 0, buffer_size_in_bytes, packed.data())) {
      return nullptr;
    }
  }
  else if (!GPU_vertbuf_update_sub(buffer.get(), 0, buffer_size_in_bytes, values.data())) {
    return nullptr;
  }
  return buffer;
}

/**
 * Number of field evaluations currently executing on the GPU across worker threads. Used to avoid
 * spawning nested parallel hash tasks when multiple objects are already evaluating concurrently.
 */
static std::atomic<int> active_gpu_evals = 0;

/**
 * Deterministic 128-bit content hash for input attribute buffers. Buffers >= 4 MiB use fixed 1 MiB
 * chunks hashed into a combined digest so serial and parallel evaluation produce identical hashes,
 * and parallelization is only enabled when a single GPU field evaluation is active.
 */
static XXH128_hash_t hash_input_values(const void *data, const size_t size_in_bytes)
{
  constexpr size_t parallel_threshold = size_t(4) << 20;
  constexpr size_t chunk_size = size_t(1) << 20;
  if (size_in_bytes < parallel_threshold) {
    return XXH3_128bits(data, size_in_bytes);
  }
  const int64_t chunk_num = int64_t((size_in_bytes + chunk_size - 1) / chunk_size);
  Array<XXH128_hash_t> chunk_hashes(chunk_num, NoInitialization());
  const auto *bytes = static_cast<const std::byte *>(data);
  auto hash_chunk = [&](const int64_t i) {
    const size_t offset = size_t(i) * chunk_size;
    const size_t len = std::min(chunk_size, size_in_bytes - offset);
    chunk_hashes[i] = XXH3_128bits(bytes + offset, len);
  };
  if (active_gpu_evals.load(std::memory_order_relaxed) <= 1) {
    threading::parallel_for(IndexRange(chunk_num), 1, [&](const IndexRange range) {
      for (const int64_t i : range) {
        hash_chunk(i);
      }
    });
  }
  else {
    for (const int64_t i : IndexRange(chunk_num)) {
      hash_chunk(i);
    }
  }
  return XXH3_128bits(chunk_hashes.data(), chunk_hashes.as_span().size_in_bytes());
}

/**
 * GPU copies of attribute arrays that were uploaded as inputs, so that arrays that don't change
 * between evaluations (like the positions of a mesh that isn't deformed) are only uploaded once,
 * also when several objects use them.
 *
 * Arrays are identified by their implicit sharing info, which is kept alive with a weak user so
 * that it isn't reused for other data. A content hash verifies whether values changed across
 * separate depsgraph evaluations (since legacy RNA pointers can mutate values in place without
 * incrementing the sharing info version). Within a single active depsgraph evaluation epoch, an
 * unchanged sharing info version guarantees immutable contents and avoids redundant rehashing
 * across shared meshes and multi-stage modifiers. Private unshared arrays (`strong_users == 1`,
 * e.g. per-frame deformed geometry) skip speculative hashing on initial upload.
 *
 * Buffers of freed arrays are removed on misses/insertions, and the least recently used ones when
 * the cache gets too large. Uploads run outside the cache lock with per-key in-flight
 * deduplication so distinct objects upload concurrently while shared inputs upload only once.
 *
 * The buffers are used by the contexts of all threads, so the upload is handed to the back-end
 * before a buffer is added. Commands of other contexts that use it are ordered after the upload
 * like for #bke::GList::GPUArrayOwner. Only used with Vulkan.
 */
class InputBufferCache {
 private:
  struct Key {
    const ImplicitSharingInfo *sharing_info;
    const void *data;
    const CPPType *type;
    int64_t size;

    uint64_t hash() const
    {
      return get_default_hash(sharing_info, data, type, size);
    }

    friend bool operator==(const Key &a, const Key &b) = default;
  };

  struct Entry {
    std::shared_ptr<gpu::VertBuf> buffer;
    XXH128_hash_t values_hash = {};
    bool has_hash = false;
    int64_t sharing_version = -1;
    std::atomic<uint64_t> verified_eval_epoch = 0;
    std::atomic<uint64_t> last_use = 0;
    int64_t buffer_size_in_bytes = 0;
  };

  /** Larger arrays are uploaded every time they are used. */
  static constexpr int64_t max_size_in_bytes = int64_t(512) << 20;

  std::shared_mutex mutex_;
  std::condition_variable_any in_flight_cv_;
  Set<Key> in_flight_;
  Map<Key, std::unique_ptr<Entry>> entries_;
  int64_t size_in_bytes_ = 0;
  std::atomic<uint64_t> use_count_ = 0;

 public:
  /**
   * Get a buffer with the values, uploading them when they changed or weren't uploaded before.
   * Returns null when the upload failed.
   */
  std::shared_ptr<gpu::VertBuf> lookup_or_upload(const GSpan values,
                                                 const ImplicitSharingInfo &sharing_info,
                                                 const GPUTypeInfo &type_info)
  {
    const int64_t buffer_size_in_bytes = values.size() * gpu_element_size_in_bytes(type_info);
    if (buffer_size_in_bytes > max_size_in_bytes) {
      return upload_values(values, type_info);
    }
    const Key key{&sharing_info, values.data(), &values.type(), values.size()};
    const uint64_t eval_epoch = DEG_get_active_eval_epoch();
    const int64_t sharing_version = sharing_info.version();

    bool have_values_hash = false;
    XXH128_hash_t values_hash = {};

    while (true) {
      /* Phase 1: Fast read-only lookup under shared lock. */
      bool key_exists = false;
      bool entry_has_hash = false;
      XXH128_hash_t entry_hash = {};
      std::shared_ptr<gpu::VertBuf> candidate_buffer;
      {
        std::shared_lock lock(mutex_);
        if (const std::unique_ptr<Entry> *entry_ptr = entries_.lookup_ptr(key)) {
          Entry &entry = **entry_ptr;
          if (eval_epoch != 0 &&
              entry.verified_eval_epoch.load(std::memory_order_acquire) == eval_epoch &&
              entry.sharing_version == sharing_version)
          {
            entry.last_use.store(use_count_.fetch_add(1, std::memory_order_relaxed) + 1,
                                 std::memory_order_relaxed);
            CLOG_DEBUG(&LOG, "Reusing %d uploaded values", int(values.size()));
            return entry.buffer;
          }
          key_exists = true;
          entry_has_hash = entry.has_hash;
          entry_hash = entry.values_hash;
          candidate_buffer = entry.buffer;
        }
      }

      /* Phase 2: Verify existing hashed entry outside the lock. */
      if (key_exists && entry_has_hash) {
        if (!have_values_hash) {
          values_hash = hash_input_values(values.data(), size_t(values.size_in_bytes()));
          have_values_hash = true;
        }
        if (XXH128_isEqual(entry_hash, values_hash)) {
          std::shared_lock lock(mutex_);
          if (const std::unique_ptr<Entry> *entry_ptr = entries_.lookup_ptr(key)) {
            Entry &entry = **entry_ptr;
            if (entry.buffer == candidate_buffer) {
              if (eval_epoch != 0 && entry.sharing_version == sharing_version &&
                  DEG_get_active_eval_epoch() == eval_epoch)
              {
                entry.verified_eval_epoch.store(eval_epoch, std::memory_order_release);
              }
              entry.last_use.store(use_count_.fetch_add(1, std::memory_order_relaxed) + 1,
                                   std::memory_order_relaxed);
              CLOG_DEBUG(&LOG, "Reusing %d uploaded values", int(values.size()));
              return entry.buffer;
            }
          }
          continue;
        }
      }

      /* Phase 3: Claim exclusive upload ownership for this key before hashing on a cold miss, so
       * concurrent misses on the same key wait and reuse the result while distinct keys upload in
       * parallel. */
      {
        std::unique_lock lock(mutex_);
        if (in_flight_.contains(key)) {
          in_flight_cv_.wait(lock, [&]() { return !in_flight_.contains(key); });
          continue;
        }
        if (const std::unique_ptr<Entry> *entry_ptr = entries_.lookup_ptr(key)) {
          Entry &entry = **entry_ptr;
          if (eval_epoch != 0 &&
              entry.verified_eval_epoch.load(std::memory_order_acquire) == eval_epoch &&
              entry.sharing_version == sharing_version)
          {
            entry.last_use.store(use_count_.fetch_add(1, std::memory_order_relaxed) + 1,
                                 std::memory_order_relaxed);
            CLOG_DEBUG(&LOG, "Reusing %d uploaded values", int(values.size()));
            return entry.buffer;
          }
          if (entry.has_hash && have_values_hash && XXH128_isEqual(entry.values_hash, values_hash))
          {
            entry.sharing_version = sharing_version;
            if (eval_epoch != 0 && DEG_get_active_eval_epoch() == eval_epoch) {
              entry.verified_eval_epoch.store(eval_epoch, std::memory_order_release);
            }
            entry.last_use.store(use_count_.fetch_add(1, std::memory_order_relaxed) + 1,
                                 std::memory_order_relaxed);
            CLOG_DEBUG(&LOG, "Reusing %d uploaded values", int(values.size()));
            return entry.buffer;
          }
          key_exists = true;
        }
        else {
          key_exists = false;
        }
        in_flight_.add_new(key);
      }

      struct InFlightGuard {
        InputBufferCache &cache;
        const Key &key;
        bool active = true;

        void release_locked()
        {
          if (active) {
            cache.in_flight_.remove(key);
            cache.in_flight_cv_.notify_all();
            active = false;
          }
        }

        ~InFlightGuard()
        {
          if (active) {
            std::unique_lock lock(cache.mutex_);
            cache.in_flight_.remove(key);
            cache.in_flight_cv_.notify_all();
          }
        }
      };
      InFlightGuard in_flight_guard{*this, key};

      /* Hash (if needed) and upload outside the lock so other worker contexts can read and upload
       * concurrently. */
      const bool need_hash_for_insert = key_exists || eval_epoch == 0 ||
                                        sharing_info.strong_users() > 1;
      if (need_hash_for_insert && !have_values_hash) {
        values_hash = hash_input_values(values.data(), size_t(values.size_in_bytes()));
        have_values_hash = true;
      }

      std::shared_ptr<gpu::VertBuf> buffer = upload_values(values, type_info);
      if (buffer) {
        GPU_flush();
      }

      Vector<std::shared_ptr<gpu::VertBuf>> evicted;
      {
        std::unique_lock lock(mutex_);
        in_flight_guard.release_locked();
        if (!buffer) {
          return nullptr;
        }
        if (entries_.contains(key)) {
          this->remove_locked(key, evicted);
        }
        sharing_info.add_weak_user();
        auto entry = std::make_unique<Entry>();
        entry->buffer = buffer;
        entry->values_hash = values_hash;
        entry->has_hash = have_values_hash;
        entry->sharing_version = sharing_version;
        const uint64_t stamped_epoch = (eval_epoch != 0 &&
                                        DEG_get_active_eval_epoch() == eval_epoch) ?
                                           eval_epoch :
                                           0;
        entry->verified_eval_epoch.store(stamped_epoch, std::memory_order_relaxed);
        entry->last_use.store(use_count_.fetch_add(1, std::memory_order_relaxed) + 1,
                              std::memory_order_relaxed);
        entry->buffer_size_in_bytes = buffer_size_in_bytes;
        entries_.add_new(key, std::move(entry));
        size_in_bytes_ += buffer_size_in_bytes;
        /* Free unused buffers after allocating the new one, which lets the allocator reuse memory
         * blocks instead of releasing and allocating them again. */
        this->remove_expired_locked(evicted);
        this->remove_least_recently_used_locked(key, evicted);
      }
      evicted.clear();
      return buffer;
    }
  }

  /** Free all buffers, while a GPU context is active. */
  void clear()
  {
    Vector<std::shared_ptr<gpu::VertBuf>> to_free;
    {
      std::unique_lock lock(mutex_);
      for (const auto item : entries_.items()) {
        item.key.sharing_info->remove_weak_user_and_delete_if_last();
        to_free.append(std::move(item.value->buffer));
      }
      entries_.clear();
      size_in_bytes_ = 0;
    }
    to_free.clear();
  }

 private:
  void remove_locked(const Key &key, Vector<std::shared_ptr<gpu::VertBuf>> &r_evicted)
  {
    const std::unique_ptr<Entry> entry = entries_.pop(key);
    size_in_bytes_ -= entry->buffer_size_in_bytes;
    r_evicted.append(std::move(entry->buffer));
    key.sharing_info->remove_weak_user_and_delete_if_last();
  }

  void remove_expired_locked(Vector<std::shared_ptr<gpu::VertBuf>> &r_evicted)
  {
    entries_.remove_if([&](const auto item) {
      if (!item.key.sharing_info->is_expired()) {
        return false;
      }
      size_in_bytes_ -= item.value->buffer_size_in_bytes;
      r_evicted.append(std::move(item.value->buffer));
      item.key.sharing_info->remove_weak_user_and_delete_if_last();
      return true;
    });
  }

  void remove_least_recently_used_locked(const Key &key_to_keep,
                                         Vector<std::shared_ptr<gpu::VertBuf>> &r_evicted)
  {
    while (size_in_bytes_ > max_size_in_bytes) {
      const Key *oldest = nullptr;
      uint64_t oldest_use = UINT64_MAX;
      for (const auto item : entries_.items()) {
        const uint64_t item_use = item.value->last_use.load(std::memory_order_relaxed);
        if (item.key != key_to_keep && item_use < oldest_use) {
          oldest = &item.key;
          oldest_use = item_use;
        }
      }
      if (!oldest) {
        break;
      }
      this->remove_locked(Key(*oldest), r_evicted);
    }
  }
};

static InputBufferCache &input_buffer_cache()
{
  static InputBufferCache cache;
  return cache;
}

static void add_to_material_cache_key(const fn::GField &field,
                                      const bool use_id_attribute,
                                      UniqueHashBytes &bytes,
                                      Map<const void *, int> &node_ids,
                                      fn::FieldHashDeep &deep_hash_cache)
{
  const fn::GField &field_ref = field.deref_field_ref();
  const CPPType &type = field_ref.cpp_type();
  bytes.add(&type);
  if (field_ref.get_if_constant() != nullptr) {
    /* Constant values are supplied via runtime uniforms; only the type (hashed above) and slot
     * position affect the generated shader and UBO layout. */
    bytes.add(int8_t(0));
    return;
  }
  const auto *input = std::get_if<fn::GField::Input>(&field_ref.variant());
  const auto *multi_fn = std::get_if<fn::GField::MultiFn>(&field_ref.variant());
  const void *node = input ? static_cast<const void *>(input->node.get()) :
                             static_cast<const void *>(multi_fn->node.get());
  if (multi_fn) {
    bytes.add(multi_fn->output_i);
  }
  /* Nodes that are used several times are only added to the graph once. */
  if (const int *id = node_ids.lookup_ptr(node)) {
    bytes.add(int8_t(1));
    bytes.add(*id);
    return;
  }
  node_ids.add_new(node, node_ids.size());
  if (input) {
    bytes.add(int8_t(2));
    const int64_t start = bytes.data.size();
    input->node->hash_unique(bytes, deep_hash_cache);
    if (dynamic_cast<const bke::IDAttributeFieldInput *>(input->node.get())) {
      bytes.add(int8_t(use_id_attribute ? 1 : 0));
    }
    bytes.add(bytes.data.size() - start);
    return;
  }
  bytes.add(int8_t(3));
  multi_fn->node->multi_function().hash_unique(bytes);
  for (const fn::GField &input_field : multi_fn->node->inputs()) {
    add_to_material_cache_key(input_field, use_id_attribute, bytes, node_ids, deep_hash_cache);
  }
}

/**
 * Identifies the GPU material of a batch of supported fields, which only depends on what is hashed
 * here: the output count and order, the multi-functions (see #MultiFunctionWithGPU), the
 * constants, the inputs, and which nodes are shared across outputs, like in #FieldShaderBuilder.
 */
static UniqueHash material_cache_key(const Span<fn::GField> fields, const bool use_id_attribute)
{
  UniqueHashBytes bytes;
  Map<const void *, int> node_ids;
  fn::FieldHashDeep deep_hash_cache;
  bytes.add(int(fields.size()));
  for (const fn::GField &field : fields) {
    add_to_material_cache_key(field, use_id_attribute, bytes, node_ids, deep_hash_cache);
  }
  /* Read when linking the conversion of colors to floats. */
  float3 luminance_coefficients;
  IMB_colormanagement_get_luminance_coefficients(luminance_coefficients);
  bytes.add(luminance_coefficients);
  const XXH128_hash_t hash = XXH3_128bits(bytes.data.data(), bytes.data.size());
  return UniqueHash{hash.low64, hash.high64};
}

/**
 * GPU materials of fields that were evaluated before, so that their graph doesn't have to be built
 * and their code doesn't have to be generated again for every evaluation. Like for
 * #InputBufferCache, materials are only added after they were used, so that the upload of their
 * uniforms is ordered before commands of other contexts.
 */
class MaterialCache {
 private:
  struct Entry {
    std::shared_ptr<GPUMaterial> material;
    uint64_t last_use;
  };

  static constexpr int max_entries = 256;

  std::mutex mutex_;
  std::condition_variable in_flight_cv_;
  Set<UniqueHash> in_flight_;
  Map<UniqueHash, Entry> entries_;
  uint64_t use_count_ = 0;
  uint64_t generation_ = 0;

 public:
  /**
   * Look up a cached material for `key`. If another thread is currently compiling `key`, wait
   * until it completes and retry the lookup. Otherwise claim exclusive build ownership for `key`
   * (setting `r_claimed = true` and `r_generation`) and return null; the caller must release the
   * claim via #finish_claim.
   */
  std::shared_ptr<GPUMaterial> lookup_or_claim(const UniqueHash &key,
                                               bool &r_claimed,
                                               uint64_t &r_generation)
  {
    r_claimed = false;
    r_generation = 0;
    std::unique_lock lock(mutex_);
    while (true) {
      if (Entry *entry = entries_.lookup_ptr(key)) {
        entry->last_use = ++use_count_;
        return entry->material;
      }
      if (in_flight_.contains(key)) {
        in_flight_cv_.wait(lock, [&]() { return !in_flight_.contains(key); });
        continue;
      }
      in_flight_.add_new(key);
      r_claimed = true;
      r_generation = generation_;
      return nullptr;
    }
  }

  /**
   * Release an in-flight build claim for `key`, optionally publishing `material` into the cache
   * before waking any threads waiting on `key` (unless #clear invalidated the cache generation
   * while the build was in progress).
   */
  void finish_claim(const UniqueHash &key,
                    const uint64_t claim_generation,
                    std::shared_ptr<GPUMaterial> material)
  {
    std::shared_ptr<GPUMaterial> evicted;
    {
      std::unique_lock lock(mutex_);
      if (material && claim_generation == generation_ &&
          entries_.add(key, {std::move(material), ++use_count_}) && entries_.size() > max_entries)
      {
        const UniqueHash *oldest = nullptr;
        uint64_t oldest_use = UINT64_MAX;
        for (const auto item : entries_.items()) {
          if (item.key != key && item.value.last_use < oldest_use) {
            oldest = &item.key;
            oldest_use = item.value.last_use;
          }
        }
        if (oldest) {
          evicted = entries_.pop(*oldest).material;
        }
      }
      in_flight_.remove(key);
      in_flight_cv_.notify_all();
    }
    evicted.reset();
  }

  /** Free all materials, while a GPU context is active. */
  void clear()
  {
    Vector<std::shared_ptr<GPUMaterial>> to_free;
    {
      std::unique_lock lock(mutex_);
      generation_++;
      for (Entry &entry : entries_.values()) {
        to_free.append(std::move(entry.material));
      }
      entries_.clear();
    }
    to_free.clear();
  }
};

static MaterialCache &material_cache()
{
  static MaterialCache cache;
  return cache;
}

/**
 * Bounded per-context pool of reusable uniform buffers for runtime field constants.
 * Keying by active `gpu::Context *` ensures concurrent worker threads never race on the same
 * uniform buffer, while a small ring per power-of-2 size bucket avoids both per-evaluation VMA
 * allocations and WAR pipeline stalls between consecutive dispatches on the same context.
 */
class RuntimeUBOPool {
 private:
  static constexpr int ring_size = 4;
  static constexpr size_t min_bucket_size = 64;
  static constexpr size_t max_total_bytes = size_t(4) << 20;

  struct Key {
    const GPUContext *context;
    size_t bucket_size;

    uint64_t hash() const
    {
      return get_default_hash(context, bucket_size);
    }

    friend bool operator==(const Key &a, const Key &b) = default;
  };

  struct Bucket {
    Vector<std::shared_ptr<gpu::UniformBuf>, ring_size> buffers;
    int next_index = 0;
    uint64_t last_use = 0;
  };

  Mutex mutex_;
  Map<Key, Bucket> buckets_;
  size_t total_bytes_ = 0;
  uint64_t use_count_ = 0;
  std::atomic<uint64_t> alloc_count_ = 0;
  std::atomic<uint64_t> reuse_count_ = 0;

 public:
  std::shared_ptr<gpu::UniformBuf> acquire_and_update(const GPUContext *context,
                                                      const Span<std::byte> data,
                                                      bool &r_allocated)
  {
    r_allocated = false;
    const size_t max_size = max_runtime_ubo_size();
    if (context == nullptr || data.is_empty() || size_t(data.size()) > max_size) {
      return nullptr;
    }
    const size_t pow2_size = size_t(power_of_2_max_u(uint32_t(data.size())));
    const size_t bucket_size = std::min(std::max(min_bucket_size, pow2_size), max_size);
    BLI_assert(bucket_size >= size_t(data.size()) && (bucket_size % 16) == 0);

    alignas(16) std::byte stack_buf[256];
    Vector<std::byte> heap_buf;
    const void *upload_ptr = nullptr;
    if (bucket_size <= sizeof(stack_buf)) {
      memcpy(stack_buf, data.data(), size_t(data.size()));
      if (bucket_size > size_t(data.size())) {
        memset(stack_buf + data.size(), 0, bucket_size - size_t(data.size()));
      }
      upload_ptr = stack_buf;
    }
    else {
      heap_buf.resize(bucket_size, std::byte(0));
      memcpy(heap_buf.data(), data.data(), size_t(data.size()));
      upload_ptr = heap_buf.data();
    }

    const Key key{context, bucket_size};
    std::shared_ptr<gpu::UniformBuf> reused_ubo;
    {
      std::scoped_lock lock(mutex_);
      Bucket &bucket = buckets_.lookup_or_add_default(key);
      bucket.last_use = ++use_count_;
      if (bucket.buffers.size() >= ring_size) {
        reused_ubo = bucket.buffers[bucket.next_index];
        bucket.next_index = (bucket.next_index + 1) % ring_size;
      }
    }

    if (reused_ubo != nullptr) {
      GPU_uniformbuf_update(reused_ubo.get(), upload_ptr);
      reuse_count_.fetch_add(1, std::memory_order_relaxed);
      return reused_ubo;
    }

    gpu::UniformBuf *raw_ubo = GPU_uniformbuf_create_ex(
        bucket_size, upload_ptr, "GeometryFieldRuntimeUBO");
    if (raw_ubo == nullptr) {
      return nullptr;
    }
    std::shared_ptr<gpu::UniformBuf> new_ubo(raw_ubo, GPU_uniformbuf_free);

    Vector<std::shared_ptr<gpu::UniformBuf>> evicted;
    {
      std::scoped_lock lock(mutex_);
      Bucket &bucket = buckets_.lookup_or_add_default(key);
      bucket.last_use = ++use_count_;
      bucket.buffers.append(new_ubo);
      total_bytes_ += bucket_size;
      this->evict_lru_locked(key, evicted);
    }
    evicted.clear();

    r_allocated = true;
    alloc_count_.fetch_add(1, std::memory_order_relaxed);
    return new_ubo;
  }

  uint64_t alloc_count() const
  {
    return alloc_count_.load(std::memory_order_relaxed);
  }

  uint64_t reuse_count() const
  {
    return reuse_count_.load(std::memory_order_relaxed);
  }

  /** Free all pooled uniform buffers, while a GPU context is active. */
  void clear()
  {
    Vector<std::shared_ptr<gpu::UniformBuf>> to_free;
    {
      std::scoped_lock lock(mutex_);
      for (Bucket &bucket : buckets_.values()) {
        to_free.extend(bucket.buffers);
      }
      buckets_.clear();
      total_bytes_ = 0;
    }
    to_free.clear();
  }

 private:
  void evict_lru_locked(const Key &key_to_keep,
                        Vector<std::shared_ptr<gpu::UniformBuf>> &r_evicted)
  {
    while (total_bytes_ > max_total_bytes) {
      const Key *oldest = nullptr;
      uint64_t oldest_use = UINT64_MAX;
      for (const auto item : buckets_.items()) {
        if (item.key != key_to_keep && item.value.last_use < oldest_use) {
          oldest = &item.key;
          oldest_use = item.value.last_use;
        }
      }
      if (!oldest) {
        break;
      }
      const Key oldest_key = *oldest;
      Bucket bucket = buckets_.pop(oldest_key);
      total_bytes_ -= oldest_key.bucket_size * size_t(bucket.buffers.size());
      r_evicted.extend(bucket.buffers);
    }
  }
};

static RuntimeUBOPool &runtime_ubo_pool()
{
  static RuntimeUBOPool pool;
  return pool;
}

void free_gpu_resources()
{
  material_cache().clear();
  runtime_ubo_pool().clear();
  input_buffer_cache().clear();
}

static Vector<bke::GList> evaluate_fields_on_gpu(const bke::GeometryComponent &component,
                                                 const bke::AttrDomain domain,
                                                 const int domain_size,
                                                 const bool use_id_attribute,
                                                 const Span<fn::GField> fields,
                                                 const Span<GPUTypeInfo> output_types)
{
  FieldShaderBuilder builder(
      component, domain, domain_size, use_id_attribute, fields, output_types);
  const UniqueHash material_key = material_cache_key(fields, use_id_attribute);
  bool claimed_material_build = false;
  uint64_t claim_generation = 0;
  const std::shared_ptr<GPUMaterial> cached_material = material_cache().lookup_or_claim(
      material_key, claimed_material_build, claim_generation);
  struct MaterialClaimGuard {
    const UniqueHash &key;
    uint64_t generation;
    bool active;

    void finish(std::shared_ptr<GPUMaterial> material)
    {
      if (active) {
        material_cache().finish_claim(key, generation, std::move(material));
        active = false;
      }
    }

    ~MaterialClaimGuard()
    {
      if (active) {
        material_cache().finish_claim(key, generation, nullptr);
      }
    }
  };
  MaterialClaimGuard material_claim_guard{material_key, claim_generation, claimed_material_build};
  std::shared_ptr<gpu::UniformBuf> runtime_ubo;
  if (cached_material) {
    if (!builder.use_material(cached_material)) {
      CLOG_DEBUG(&LOG, "Inputs of the cached shader not found, evaluating on the CPU");
      return {};
    }
    Vector<std::byte, 256> runtime_ubo_data;
    if (builder.build_runtime_ubo_data(runtime_ubo_data)) {
      bool ubo_allocated = false;
      runtime_ubo = runtime_ubo_pool().acquire_and_update(
          GPU_context_active_get(), runtime_ubo_data.as_span(), ubo_allocated);
      if (!runtime_ubo) {
        CLOG_DEBUG(&LOG, "Runtime UBO update failed, evaluating on the CPU");
        return {};
      }
      CLOG_DEBUG(&LOG,
                 "Material cache hit (runtime UBO %s, pool allocs=%llu, reuses=%llu)",
                 ubo_allocated ? "alloc" : "reuse",
                 static_cast<unsigned long long>(runtime_ubo_pool().alloc_count()),
                 static_cast<unsigned long long>(runtime_ubo_pool().reuse_count()));
    }
    else {
      CLOG_DEBUG(&LOG, "Material cache hit (shared UBO)");
    }
  }
  else if (!builder.build()) {
    CLOG_DEBUG(&LOG, "Building the shader failed, evaluating on the CPU");
    return {};
  }
  else {
    CLOG_DEBUG(&LOG, "Material cache miss (built material)");
  }
  GPUMaterial *material = builder.material();
  gpu::Shader *shader = GPU_material_get_shader(material);

  Vector<gpu::VertBufPtr> outputs;
  outputs.reserve(fields.size());
  for (const int k : fields.index_range()) {
    const GPUVertFormat format = GPU_vertformat_from_attribute("value",
                                                               output_types[k].vert_attr_type);
    gpu::VertBufPtr output(GPU_vertbuf_create_on_device(format, domain_size));
    if (!GPU_vertbuf_use(output.get())) {
      CLOG_DEBUG(&LOG, "Output allocation failed, evaluating on the CPU");
      return {};
    }
    outputs.append(std::move(output));
  }

  const Vector<const ShaderInput *> buffer_inputs = builder.buffer_inputs();
  Array<std::shared_ptr<gpu::VertBuf>> vulkan_inputs(buffer_inputs.size());
  if (GPU_backend_get_type() == GPU_BACKEND_VULKAN) {
    for (const int i : buffer_inputs.index_range()) {
      const ShaderInput &input = *buffer_inputs[i];
      if (input.gpu_buffer) {
        continue;
      }
      vulkan_inputs[i] = input.cpu_sharing_info ?
                             input_buffer_cache().lookup_or_upload(
                                 input.cpu_values, *input.cpu_sharing_info, input.type_info) :
                             upload_values(input.cpu_values, input.type_info);
      if (!vulkan_inputs[i]) {
        CLOG_DEBUG(&LOG, "Input upload failed, evaluating on the CPU");
        return {};
      }
    }
  }
  Vector<gpu::StorageBuf *> uploaded_buffers;
  int uploaded_values = 0;
  {
    std::scoped_lock lock(dispatch_mutex);
    GPU_shader_bind(shader);
    gpu::UniformBuf *ubo = runtime_ubo ? runtime_ubo.get() :
                                         GPU_material_uniform_buffer_get(material);
    if (ubo) {
      GPU_uniformbuf_bind(ubo, GPU_shader_get_ubo_binding(shader, GPU_UBO_BLOCK_NAME));
    }
    for (const int k : outputs.index_range()) {
      GPU_vertbuf_bind_as_ssbo(outputs[k].get(), k);
    }
    for (const int i : buffer_inputs.index_range()) {
      const ShaderInput &input = *buffer_inputs[i];
      const int binding = GEOMETRY_FIELD_OUTPUT_LEN + i;
      if (input.gpu_buffer) {
        /* Binding changes the buffer object (but not its values), which is why it only happens
         * while the mutex is locked. */
        GPU_vertbuf_bind_as_ssbo(const_cast<gpu::VertBuf *>(input.gpu_buffer), binding);
      }
      else if (vulkan_inputs[i]) {
        GPU_vertbuf_bind_as_ssbo(vulkan_inputs[i].get(), binding);
        uploaded_values += input.cpu_values.size();
      }
      else {
        const GSpan values = input.cpu_values;
        gpu::StorageBuf *buffer = nullptr;
        if (values.type().is<bool>()) {
          const Array<int32_t> packed = pack_bool_values_for_gpu(values.typed<bool>());
          buffer = GPU_storagebuf_create_ex(
              packed.as_span().size_in_bytes(), packed.data(), GPU_USAGE_STATIC, __func__);
        }
        else {
          buffer = GPU_storagebuf_create_ex(
              values.size_in_bytes(), values.data(), GPU_USAGE_STATIC, __func__);
        }
        GPU_storagebuf_bind(buffer, binding);
        uploaded_buffers.append(buffer);
        uploaded_values += values.size();
      }
    }
    GPU_shader_uniform_1i(shader, "element_count", domain_size);
    GPU_compute_dispatch(shader, divide_ceil_u(domain_size, GEOMETRY_FIELD_GROUP_SIZE), 1, 1);
    GPU_memory_barrier(GPU_BARRIER_SHADER_STORAGE | GPU_BARRIER_BUFFER_UPDATE);
    for (gpu::StorageBuf *buffer : uploaded_buffers) {
      GPU_storagebuf_unbind(buffer);
    }
    if (ubo) {
      GPU_uniformbuf_unbind(ubo);
    }
    GPU_shader_unbind();
  }
  for (gpu::StorageBuf *buffer : uploaded_buffers) {
    GPU_storagebuf_free(buffer);
  }
  /* Hand the commands to the back-end, so that other contexts that use the result are ordered
   * after them. This is only needed when the scope reused an active context, ending the scope
   * does it otherwise. */
  GPU_flush();
  if (!cached_material) {
    material_claim_guard.finish(builder.uniform_layout_matches() ? builder.material_owner() :
                                                                   nullptr);
  }

  if (fields.size() == 1) {
    CLOG_DEBUG(
        &LOG,
        "Evaluated %s field for %d elements on the GPU (%d input buffers, %d values uploaded, "
        "%s thread)",
        fields[0].cpp_type().name().c_str(),
        domain_size,
        int(buffer_inputs.size()),
        uploaded_values,
        BLI_thread_is_main() ? "main" : "worker");
  }
  else {
    CLOG_DEBUG(
        &LOG,
        "Evaluated %d fields for %d elements on the GPU (%d input buffers, %d values uploaded, "
        "%s thread)",
        int(fields.size()),
        domain_size,
        int(buffer_inputs.size()),
        uploaded_values,
        BLI_thread_is_main() ? "main" : "worker");
  }

  Vector<bke::GList> results;
  results.reserve(fields.size());
  for (const int k : fields.index_range()) {
    const CPPType &type = fields[k].cpp_type();
    auto *owner = MEM_new<bke::GList::GPUArrayOwner>(__func__, std::move(outputs[k]), type);
    bke::GList::GPUData gpu_data{&owner->buffer(), ImplicitSharingPtr(owner)};
    results.append(bke::GList(type, std::move(gpu_data), domain_size));
  }
  return results;
}

Array<bool> try_capture_fields_on_gpu(bke::GeometryComponent &component,
                                      const Span<StringRef> names,
                                      const bke::AttrDomain domain,
                                      const fn::Field<bool> &selection,
                                      const Span<fn::GField> fields)
{
  Array<bool> captured(fields.size(), false);
  CLOG_DEBUG(&LOG, "Trying to capture %d fields on the GPU", int(fields.size()));
  if (!ELEM(GPU_backend_get_type(), GPU_BACKEND_METAL, GPU_BACKEND_VULKAN)) {
    /* Only these backends support the GPU-backed GList readback contract. */
    return captured;
  }
  if (!gpu::GPU_thread_contexts_available()) {
    /* Without the contexts, results stored on the GPU can't be read back on every thread. They are
     * created when the GPU module is initialized, see #WM_init_gpu_backend. */
    CLOG_DEBUG(&LOG, "No GPU worker contexts, evaluating on the CPU");
    return captured;
  }
  if (max_outputs_num() <= 0 || max_inputs_num() < 0) {
    /* Fields without attribute inputs, like the index, still need the output buffer. */
    CLOG_DEBUG(&LOG, "No storage buffer for the output on the GPU, evaluating on the CPU");
    return captured;
  }
  if (!get_attribute_storage(component)) {
    return captured;
  }
  const std::optional<bke::AttributeAccessor> attributes = component.attributes();
  if (!attributes->domain_supported(domain)) {
    return captured;
  }
  const int domain_size = attributes->domain_size(domain);
  if (domain_size == 0) {
    return captured;
  }
  if (divide_ceil_u(domain_size, GEOMETRY_FIELD_GROUP_SIZE) > uint(GPU_max_work_group_count(0))) {
    return captured;
  }

  const bool selection_is_constant = !selection.depends_on_input();
  const bool selection_is_full = selection_is_constant && fn::evaluate_constant_field(selection);
  const bool selection_is_empty = selection_is_constant && !selection_is_full;
  const bool use_id_attribute = has_id_attribute(component, domain);

  Vector<int> field_indices;
  Array<std::optional<fn::GField>> effective_fields(fields.size());
  Array<Set<const fn::FieldInput *>> field_attribute_inputs(fields.size());
  for (const int i : fields.index_range()) {
    if (names[i].is_empty() || attributes->is_builtin(names[i]) ||
        has_vertex_group(component, names[i]) || attributes->lookup_validator(names[i]))
    {
      continue;
    }
    if (selection_is_empty) {
      /* Constant false selection: leave an existing same-domain/type GPU-backed attribute
       * untouched without triggering a GPU dispatch or CPU readback. */
      const bke::GList::DataVariant *existing = find_plain_attribute(
          component, names[i], domain, domain_size, fields[i].cpp_type());
      if (existing && std::holds_alternative<bke::GList::GPUData>(*existing)) {
        captured[i] = true;
      }
      continue;
    }
    if (!get_gpu_type_info(fields[i].cpp_type())) {
      CLOG_DEBUG(&LOG, "Unsupported output type: %s", fields[i].cpp_type().name().c_str());
      continue;
    }

    std::optional<fn::GField> effective_field;
    if (selection_is_full) {
      if (const auto *input = std::get_if<fn::GField::Input>(
              &fields[i].deref_field_ref().variant()))
      {
        if (const auto *attr_input = dynamic_cast<const bke::AttributeFieldInput *>(
                input->node.get()))
        {
          if (find_plain_attribute(component,
                                   attr_input->attribute_name(),
                                   domain,
                                   domain_size,
                                   fields[i].cpp_type()))
          {
            /* Plain same-domain attributes can be shared directly by the CPU capture path without
             * dispatching a copy shader. */
            continue;
          }
        }
      }
      effective_field = fields[i];
    }
    else {
      const mf::MultiFunction *switch_fn = get_switch_gpu_multi_function(fields[i].cpp_type());
      if (!switch_fn) {
        continue;
      }
      fn::GField fallback_field = [&]() {
        if (attributes->contains(names[i])) {
          const bke::GList::DataVariant *plain = find_plain_attribute(
              component, names[i], domain, domain_size, fields[i].cpp_type());
          if (const auto *single_data = plain ? std::get_if<bke::GList::SingleData>(plain) :
                                                nullptr)
          {
            return fn::GField::from_constant(fields[i].cpp_type(), single_data->value);
          }
          return bke::AttributeFieldInput::from(std::string(names[i]), fields[i].cpp_type());
        }
        return fn::GField::from_constant(fields[i].cpp_type(),
                                         fields[i].cpp_type().default_value());
      }();
      effective_field = fn::GField(
          fn::FieldOperation::from(*switch_fn, {selection, std::move(fallback_field), fields[i]}));
    }

    Set<const void *> checked;
    Set<const fn::FieldInput *> attribute_inputs;
    if (!FieldShaderBuilder::is_supported(
            *effective_field, use_id_attribute, checked, attribute_inputs))
    {
      continue;
    }
    if (!effective_field->depends_on_input()) {
      /* Constants are stored as single values on the CPU. */
      continue;
    }
    if (!buffers_fit(domain_size, effective_field->cpp_type(), attribute_inputs)) {
      CLOG_DEBUG(&LOG, "Buffers are too large for the GPU, evaluating on the CPU");
      continue;
    }
    effective_fields[i] = std::move(effective_field);
    field_attribute_inputs[i] = std::move(attribute_inputs);
    field_indices.append(i);
  }
  if (field_indices.is_empty()) {
    return captured;
  }

  /* Group supported fields into multi-output batches of up to #max_outputs_num() outputs whose
   * combined attribute inputs fit within #max_inputs_num(). Shared operations across outputs in
   * the same batch are evaluated once per element in a single GPU compute dispatch. */
  const int batch_max_outputs = max_outputs_num();
  const int batch_max_inputs = max_inputs_num();
  Vector<Vector<int>> batches;
  {
    Vector<int> current_batch;
    Set<const fn::FieldInput *> current_inputs;
    for (const int i : field_indices) {
      if (!current_batch.is_empty()) {
        int new_inputs = 0;
        for (const fn::FieldInput *input : field_attribute_inputs[i]) {
          if (!current_inputs.contains(input)) {
            new_inputs++;
          }
        }
        if (current_batch.size() >= batch_max_outputs ||
            current_inputs.size() + new_inputs > batch_max_inputs)
        {
          batches.append(std::move(current_batch));
          current_batch.clear();
          current_inputs.clear();
        }
      }
      current_batch.append(i);
      for (const fn::FieldInput *input : field_attribute_inputs[i]) {
        current_inputs.add(input);
      }
    }
    if (!current_batch.is_empty()) {
      batches.append(std::move(current_batch));
    }
  }

  Vector<std::optional<bke::GList>> results(fields.size());
  struct ActiveEvalGuard {
    ActiveEvalGuard()
    {
      active_gpu_evals.fetch_add(1, std::memory_order_relaxed);
    }
    ~ActiveEvalGuard()
    {
      active_gpu_evals.fetch_sub(1, std::memory_order_relaxed);
    }
  };
  ActiveEvalGuard active_eval_guard;
  threading::isolate_task([&]() {
    gpu::ThreadContextScope context_scope;
    if (!context_scope.is_active()) {
      CLOG_DEBUG(&LOG, "No GPU context available, evaluating on the CPU");
      return;
    }
    for (const Vector<int> &batch : batches) {
      Vector<fn::GField> batch_fields;
      Vector<GPUTypeInfo> batch_types;
      batch_fields.reserve(batch.size());
      batch_types.reserve(batch.size());
      for (const int i : batch) {
        batch_fields.append(*effective_fields[i]);
        batch_types.append(*get_gpu_type_info(effective_fields[i]->cpp_type()));
      }
      Vector<bke::GList> batch_results = evaluate_fields_on_gpu(
          component, domain, domain_size, use_id_attribute, batch_fields, batch_types);
      if (batch_results.size() == batch.size()) {
        for (const int k : batch.index_range()) {
          results[batch[k]] = std::move(batch_results[k]);
        }
      }
      else if (batch.size() > 1) {
        /* If a multi-output batch fails (e.g. shader resource limit), fall back cleanly to
         * evaluating each field individually. */
        for (const int k : batch.index_range()) {
          Vector<bke::GList> single_result = evaluate_fields_on_gpu(
              component,
              domain,
              domain_size,
              use_id_attribute,
              Span<fn::GField>(&batch_fields[k], 1),
              Span<GPUTypeInfo>(&batch_types[k], 1));
          if (single_result.size() == 1) {
            results[batch[k]] = std::move(single_result[0]);
          }
        }
      }
    }
  });

  std::optional<bke::MutableAttributeAccessor> attributes_for_write;
  for (const int i : field_indices) {
    if (!results[i]) {
      continue;
    }
    if (!attributes_for_write) {
      attributes_for_write = component.attributes_for_write();
    }
    const bke::AttrType data_type = bke::cpp_type_to_attribute_type(fields[i].cpp_type());
    captured[i] = attributes_for_write->add_override(
        names[i], domain, data_type, bke::AttributeInitList(*results[i]));
  }
  return captured;
}

/** \} */

}  // namespace blender::nodes::gpu_field

/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include "CLG_log.h"

#include "BLI_generic_array.hh"
#include "BLI_memory_counter.hh"

#include "BKE_list.hh"

#include "GPU_context.hh"
#include "GPU_thread_context.hh"
#include "GPU_vertex_buffer.hh"

namespace blender::bke {

static CLG_LogRef LOG = {"geom.list"};

/** Create array data that owns the array's buffer. */
static GList::ArrayData array_data_from_garray(GArray<> array)
{
  auto *sharing_info = new ImplicitSharedValue<GArray<>>(std::move(array));
  GList::ArrayData data;
  data.data = sharing_info->data.data();
  data.sharing_info = ImplicitSharingPtr<>(sharing_info);
  return data;
}

GList::ArrayData GList::ArrayData::ForValue(const GPointer &value, const int64_t size)
{
  const CPPType &type = *value.type();
  const void *value_ptr = value.get();

  /* Prefer `calloc` to zeroing after allocation since it is faster. */
  if (type.is_trivial && memory_is_zero(value_ptr, type.size)) {
    void *buffer = MEM_new_array_zeroed_aligned(size, type.size, type.alignment, __func__);
    return array_data_from_garray(GArray<>(type, buffer, size));
  }
  GArray<> array(type, size, NoInitialization());
  type.fill_construct_n(value_ptr, array.data(), size);
  return array_data_from_garray(std::move(array));
}

GList::ArrayData GList::ArrayData::ForDefaultValue(const CPPType &type, const int64_t size)
{
  return ForValue(GPointer(type, type.default_value()), size);
}

GList::ArrayData GList::ArrayData::ForConstructed(const CPPType &type, const int64_t size)
{
  return array_data_from_garray(GArray<>(type, size));
}

GList::ArrayData GList::ArrayData::ForUninitialized(const CPPType &type, const int64_t size)
{
  return array_data_from_garray(GArray<>(type, size, NoInitialization()));
}

GList::SingleData GList::SingleData::ForValue(const GPointer &value)
{
  const CPPType &type = *value.type();
  /* Use an array with a single element to store the value. */
  GArray<> array(type, 1, NoInitialization());
  type.copy_construct(value.get(), array.data());
  auto *sharing_info = new ImplicitSharedValue<GArray<>>(std::move(array));
  GList::SingleData data;
  data.value = sharing_info->data.data();
  data.sharing_info = ImplicitSharingPtr<>(sharing_info);
  return data;
}

GList::SingleData GList::SingleData::ForDefaultValue(const CPPType &type)
{
  return ForValue(GPointer(type, type.default_value()));
}

/**
 * Check the requirements of #GList::GPUArrayOwner for the buffer that can be checked. How the
 * attribute types represent the values can't be checked generically.
 */
static bool gpu_buffer_matches_type(const gpu::VertBuf &buffer, const CPPType &type)
{
  if (buffer.get_usage_type() != GPU_USAGE_DEVICE_ONLY || !type.is_trivial) {
    return false;
  }
  const GPUVertFormat &format = *GPU_vertbuf_get_format(&buffer);
  if (!format.packed || format.deinterleaved) {
    return false;
  }
  if (type.is<bool>()) {
    if (format.attr_len != 1 || format.stride != sizeof(int32_t) ||
        format.attrs[0].type.format != gpu::VertAttrType::SINT_32)
    {
      return false;
    }
  }
  else {
    if (format.stride != type.size) {
      return false;
    }
    int64_t attributes_size = 0;
    for (const int i : IndexRange(format.attr_len)) {
      attributes_size += format.attrs[i].type.size();
    }
    if (attributes_size != format.stride) {
      return false;
    }
  }
  const uint vertex_len = GPU_vertbuf_get_vertex_len(&buffer);
  return vertex_len > 0 && GPU_vertbuf_get_vertex_alloc(&buffer) == vertex_len;
}

GList::GPUArrayOwner::GPUArrayOwner(std::unique_ptr<gpu::VertBuf, gpu::VertBufDeleter> buffer,
                                    const CPPType &type)
    : buffer_(buffer.release()), cpp_type_(&type)
{
  if (buffer_ == nullptr || !gpu_buffer_matches_type(*buffer_, type)) {
    CLOG_FATAL(&LOG, "GPU buffer can't store the values of the list type");
  }
}

GList::GPUArrayOwner::~GPUArrayOwner()
{
  GPU_vertbuf_discard(buffer_);
}

void GList::GPUArrayOwner::delete_self()
{
  MEM_delete(this);
}

const GList::ArrayData &GList::GPUArrayOwner::ensure_cpu_array(
    const FunctionRef<bool(GMutableSpan values)> read_values) const
{
  cpu_array_mutex_.ensure([&]() {
    GArray<> values(*cpp_type_, GPU_vertbuf_get_vertex_len(buffer_), NoInitialization());
    if (!read_values(values)) {
      CLOG_FATAL(&LOG, "Reading GPU list values failed; CPU cache was not published");
    }
    cpu_array_ = array_data_from_garray(std::move(values));
  });
  return cpu_array_;
}

const GList::ArrayData *GList::GPUArrayOwner::cached_cpu_array() const
{
  if (!cpu_array_mutex_.is_cached()) {
    return nullptr;
  }
  return &cpu_array_;
}

/** Read the values of a buffer that is stored as described by #GList::GPUArrayOwner. */
static bool read_gpu_values(const gpu::VertBuf &buffer, const GMutableSpan r_values)
{
  /* OpenGL still maps the currently bound array buffer instead of this one. Failed transfers must
   * never populate the CPU cache. */
  if (!ELEM(GPU_backend_get_type(), GPU_BACKEND_METAL, GPU_BACKEND_VULKAN)) {
    CLOG_FATAL(&LOG,
               "Reading list values from the GPU is not supported by the %s backend",
               GPU_backend_get_name());
    return false;
  }
  /* The whole allocation is copied, so it must not be larger than the values. */
  if (!gpu_buffer_matches_type(buffer, r_values.type()) ||
      GPU_vertbuf_get_vertex_len(&buffer) != r_values.size())
  {
    CLOG_FATAL(&LOG, "GPU buffer layout doesn't match the list values");
    return false;
  }
  /* Waits for a shared context when the thread doesn't have one. GPU storage is only created when
   * the contexts exist, so this is always active. */
  gpu::RequiredThreadContextScope context_scope;
  if (!context_scope.is_active()) {
    CLOG_FATAL(&LOG, "No GPU context available to read list values from the GPU");
    return false;
  }
  if (r_values.type().is<bool>()) {
    Array<int32_t> gpu_values(r_values.size(), NoInitialization());
    if (!GPU_vertbuf_read(&buffer, gpu_values.data())) {
      return false;
    }
    MutableSpan<bool> dst = r_values.typed<bool>();
    for (const int64_t i : dst.index_range()) {
      dst[i] = gpu_values[i] != 0;
    }
  }
  else if (!GPU_vertbuf_read(&buffer, r_values.data())) {
    return false;
  }
  CLOG_DEBUG(&LOG,
             "Read %d %s values from the GPU",
             int(r_values.size()),
             r_values.type().name().c_str());
  return true;
}

static const GList::ArrayData &cpu_array_from_gpu(const GList::GPUData &gpu_data)
{
  return gpu_data.sharing_info->ensure_cpu_array(
      [&](const GMutableSpan values) { return read_gpu_values(*gpu_data.buffer, values); });
}

/** Replace GPU storage with array storage that shares the values read from the GPU. */
static void ensure_cpu_storage(GList::DataVariant &data)
{
  if (const auto *gpu_data = std::get_if<GList::GPUData>(&data)) {
    /* Copy the array data first, because replacing the GPU data can free the owner. */
    GList::ArrayData array_data = cpu_array_from_gpu(*gpu_data);
    data = std::move(array_data);
  }
}

void GList::resize(const int64_t new_size)
{
  ensure_cpu_storage(data_);
  if (const auto *array_data = std::get_if<ArrayData>(&data_)) {
    const CPPType &type = *cpp_type_;
    GArray<> new_array(type, new_size, NoInitialization());
    type.copy_construct_n(array_data->data, new_array.data(), std::min(size_, new_size));
    if (size_ < new_size) {
      type.default_construct_n(new_array[size_], new_size - size_);
    }
    data_ = array_data_from_garray(std::move(new_array));
  }
  size_ = new_size;
}

GSpan GList::ensure_array_storage()
{
  ensure_cpu_storage(data_);
  if (const auto *single_data = std::get_if<SingleData>(&data_)) {
    data_ = ArrayData::ForValue(GPointer(*cpp_type_, single_data->value), size_);
  }
  return {cpp_type_, std::get<ArrayData>(data_).data, size_};
}

GVArray GList::varray() const
{
  if (const auto *array_data = std::get_if<ArrayData>(&data_)) {
    return GVArray::from_span(GSpan(*cpp_type_, array_data->data, size_));
  }
  if (const auto *single_data = std::get_if<SingleData>(&data_)) {
    return GVArray::from_single_ref(*cpp_type_, size_, single_data->value);
  }
  if (const auto *gpu_data = std::get_if<GPUData>(&data_)) {
    return GVArray::from_span(GSpan(*cpp_type_, cpu_array_from_gpu(*gpu_data).data, size_));
  }
  BLI_assert_unreachable();
  return {};
}

const GList::ArrayData *GList::cpu_array() const
{
  if (const auto *array_data = std::get_if<ArrayData>(&data_)) {
    return array_data;
  }
  if (const auto *gpu_data = std::get_if<GPUData>(&data_)) {
    return &cpu_array_from_gpu(*gpu_data);
  }
  return nullptr;
}

void GList::count_memory(MemoryCounter &memory) const
{
  if (const auto *array_data = std::get_if<ArrayData>(&data_)) {
    array_data->count_memory(memory, *cpp_type_, size_);
    return;
  }
  if (const auto *single_data = std::get_if<SingleData>(&data_)) {
    single_data->count_memory(memory, *cpp_type_);
    return;
  }
  if (const auto *gpu_data = std::get_if<GPUData>(&data_)) {
    /* Only CPU memory is counted, GPU memory is tracked by the GPU module. */
    if (const ArrayData *cpu_array = gpu_data->sharing_info->cached_cpu_array()) {
      cpu_array->count_memory(memory, *cpp_type_, size_);
    }
    return;
  }
}

void GList::ArrayData::count_memory(MemoryCounter &memory,
                                    const CPPType &type,
                                    const int64_t size) const
{
  memory.add_shared(this->sharing_info.get(), type.size * size);
}

void GList::SingleData::count_memory(MemoryCounter &memory, const CPPType &type) const
{
  memory.add(type.size);
}

GMutableSpan GList::ArrayData::span_for_write(const CPPType &type, int64_t size)
{
  if (this->sharing_info && !this->sharing_info->is_mutable()) {
    GArray<> new_array(type, size, NoInitialization());
    type.copy_construct_n(this->data, new_array.data(), size);
    *this = array_data_from_garray(std::move(new_array));
  }
  if (this->sharing_info) {
    this->sharing_info->tag_ensured_mutable();
  }
  return {type, const_cast<void *>(this->data), size};
}

GMutablePointer GList::SingleData::value_for_write(const CPPType &type)
{
  if (this->sharing_info && !this->sharing_info->is_mutable()) {
    *this = SingleData::ForValue(GPointer(type, this->value));
  }
  if (this->sharing_info) {
    this->sharing_info->tag_ensured_mutable();
  }
  return GMutablePointer{type, const_cast<void *>(this->value)};
}

std::variant<GSpan, GPointer> GList::values() const
{
  if (const auto *array_data = std::get_if<ArrayData>(&data_)) {
    return GSpan(*cpp_type_, array_data->data, size_);
  }
  if (const auto *single_data = std::get_if<SingleData>(&data_)) {
    return GPointer(*cpp_type_, single_data->value);
  }
  if (const auto *gpu_data = std::get_if<GPUData>(&data_)) {
    return GSpan(*cpp_type_, cpu_array_from_gpu(*gpu_data).data, size_);
  }
  BLI_assert_unreachable();
  return {};
}

std::variant<GMutableSpan, GMutablePointer> GList::values_for_write()
{
  ensure_cpu_storage(data_);
  if (auto *array_data = std::get_if<ArrayData>(&data_)) {
    return array_data->span_for_write(*cpp_type_, size_);
  }
  if (auto *single_data = std::get_if<SingleData>(&data_)) {
    return single_data->value_for_write(*cpp_type_);
  }
  BLI_assert_unreachable();
  return {};
}

GMutableSpan GList::ensure_span_for_write()
{
  this->ensure_array_storage();
  return std::get<ArrayData>(data_).span_for_write(*cpp_type_, size_);
}

GList::GList(const CPPType &type, DataVariant data, const int64_t size)
    : cpp_type_(&type), data_(std::move(data)), size_(size)
{
  if (const auto *gpu_data = std::get_if<GPUData>(&data_)) {
    /* The values are accessed with the size of the list. */
    if (!gpu_data->sharing_info || gpu_data->buffer != &gpu_data->sharing_info->buffer() ||
        &gpu_data->sharing_info->cpp_type() != &type ||
        GPU_vertbuf_get_vertex_len(gpu_data->buffer) != size)
    {
      CLOG_FATAL(&LOG, "GPU data doesn't match the list");
    }
  }
}

GList::GList(GList &&other) noexcept
    : cpp_type_(other.cpp_type_),
      data_(std::exchange(other.data_, {})),
      size_(std::exchange(other.size_, 0))
{
}

GList::GList(GArray<> array) : GList(array.type())
{
  size_ = array.size();
  data_ = array_data_from_garray(std::move(array));
}

GList &GList::operator=(GList &&other) noexcept
{
  return move_assign_container(*this, std::move(other));
}

GListPtr GList::create(const CPPType &type, DataVariant data, const int64_t size)
{
  return GListPtr(GList(type, std::move(data), size));
}

GListPtr GList::from_garray(GArray<> array)
{
  return GListPtr(GList(std::move(array)));
}

GListPtr GList::from_single(const GPointer value, const int64_t size)
{
  const CPPType &type = *value.type();
  return GListPtr{GList(type, SingleData::ForValue(value), size)};
}

}  // namespace blender::bke

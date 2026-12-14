/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#ifdef WITH_METALFX

#  include "integrator/denoiser_mtlfx.h"
#  include "integrator/pass_accessor_gpu.h"

#  include "device/metal/device_impl.h"
#  include "device/metal/queue.h"

#  include <MetalFX/MetalFX.h>
#  include <MetalFX/MTLFXTemporalDenoisedScaler.h>
#  include <simd/simd.h>

CCL_NAMESPACE_BEGIN

MetalFXDenoiser::MetalFXDenoiser(Device *denoiser_device, const DenoiseParams &params)
  : DenoiserGPU(denoiser_device, params)
{
  
}

static PassType get_actual_display_pass_type(const BufferParams &buffer_params)
{
  return buffer_params.get_actual_display_pass(PASS_COMBINED, PassMode::DENOISED)->type;
}

void MetalFXDenoiser::mtlfx_release_resource(void *&resource)
{
  if (resource) {
    [(id) resource release];
    resource = nullptr;
  }
}

void MetalFXDenoiser::mtlfx_reset()
{
  should_reset_history = true;
  mtlfx_release_resource(mtlfx_denoiser);
  
  mtlfx_release_resource(color_texture);
  mtlfx_release_resource(depth_texture);
  mtlfx_release_resource(motion_texture);
  mtlfx_release_resource(normal_texture);
  mtlfx_release_resource(roughness_texture);
  mtlfx_release_resource(diffuse_albedo_texture);
  mtlfx_release_resource(specular_albedo_texture);
  mtlfx_release_resource(specular_hit_distance_texture);
  mtlfx_release_resource(output_texture);
}

void MetalFXDenoiser::set_denoising_camera(const KernelCamera &cam) {
  camera_ = cam;
}

MetalFXDenoiser::~MetalFXDenoiser()
{
  mtlfx_reset();
  
  mtlfx_release_resource(color_pre_pso);
  mtlfx_release_resource(color_post_pso);
  mtlfx_release_resource(guiding_pre_pso);
  mtlfx_release_resource(color_pre_fn);
  mtlfx_release_resource(color_post_fn);
  mtlfx_release_resource(guiding_pre_fn);
}

bool MetalFXDenoiser::is_device_supported(const DeviceInfo &device)
{
  if (device.type != DEVICE_METAL) {
    return false;
  }
  
  auto usable_devices = MetalInfo::get_usable_devices();
  id<MTLDevice> mtlDevice = usable_devices[device.num];

  if (@available(macOS 26.0, *)) {
    if ([MTLFXTemporalDenoisedScalerDescriptor supportsDevice: mtlDevice]) {
      return device.denoisers & DENOISER_MTLFX;
    }
  }
  
  return false;
}

bool MetalFXDenoiser::denoise_create_if_needed(DenoiseContext &context)
{
  const bool recreate_denoiser = last_width != context.denoised_buffer_params.width ||
                                 last_height != context.denoised_buffer_params.height ||
                                 last_upscale_factor != context.denoise_params.upscale_factor ||
                                 last_use_hit_distance != context.denoise_params.use_hit_distance;
  
  if (mtlfx_denoiser != nullptr && !recreate_denoiser) {
    return true;
  }

  if (@available(macOS 26.0, *)) {
    mtlfx_reset();
    
    auto usable_devices = MetalInfo::get_usable_devices();
    id<MTLDevice> device = usable_devices[denoiser_device_->info.num];
    
    MTLFXTemporalDenoisedScalerDescriptor *desc = [[MTLFXTemporalDenoisedScalerDescriptor alloc] init];
    BufferParams buffer_params = context.buffer_params;
    
    desc.reactiveMaskTextureEnabled = false;
    desc.transparencyOverlayTextureEnabled = false;
    desc.denoiseStrengthMaskTextureEnabled = false;
    desc.specularHitDistanceTextureEnabled = context.denoise_params.use_hit_distance;
    desc.inputWidth = buffer_params.width;
    desc.inputHeight = buffer_params.height;
    desc.outputWidth = context.denoised_buffer_params.width;
    desc.outputHeight = context.denoised_buffer_params.height;

    desc.colorTextureFormat = MTLPixelFormatRGBA16Float;
    desc.depthTextureFormat = MTLPixelFormatR32Float;
    desc.motionTextureFormat = MTLPixelFormatRG16Float;
    
    desc.normalTextureFormat = MTLPixelFormatRGBA16Snorm;
    desc.roughnessTextureFormat = MTLPixelFormatR16Float;
    desc.diffuseAlbedoTextureFormat = MTLPixelFormatRGBA16Float;
    desc.specularAlbedoTextureFormat = MTLPixelFormatRGBA16Float;
    desc.specularHitDistanceTextureFormat = MTLPixelFormatR16Float;

    desc.outputTextureFormat = MTLPixelFormatRGBA16Float;
    
    mtlfx_denoiser = [desc newTemporalDenoisedScalerWithDevice: device];
    
    [desc release];
    
    if (!mtlfx_denoiser) {
      return false;
    }
    
    // Create the textures needed for denoising
    MTLTextureDescriptor *tex_desc = [MTLTextureDescriptor
                                      texture2DDescriptorWithPixelFormat: MTLPixelFormatRGBA16Float
                                      width: buffer_params.width
                                      height: buffer_params.height
                                      mipmapped: NO];
    
    tex_desc.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
    tex_desc.storageMode = MTLStorageModePrivate;
    
    color_texture = [device newTextureWithDescriptor: tex_desc];
    
    tex_desc.pixelFormat = MTLPixelFormatR32Float;
    depth_texture = [device newTextureWithDescriptor: tex_desc];
    
    tex_desc.pixelFormat = MTLPixelFormatRG16Float;
    motion_texture = [device newTextureWithDescriptor: tex_desc];
    
    tex_desc.pixelFormat = MTLPixelFormatRGBA16Snorm;
    normal_texture = [device newTextureWithDescriptor: tex_desc];
    
    tex_desc.pixelFormat = MTLPixelFormatR16Float;
    roughness_texture = [device newTextureWithDescriptor: tex_desc];
    
    tex_desc.pixelFormat = MTLPixelFormatRGBA16Float;
    diffuse_albedo_texture = [device newTextureWithDescriptor: tex_desc];
    
    specular_albedo_texture = [device newTextureWithDescriptor: tex_desc];
    
    tex_desc.pixelFormat = MTLPixelFormatR16Float;
    specular_hit_distance_texture = [device newTextureWithDescriptor: tex_desc];
    
    tex_desc.width = context.denoised_buffer_params.width;
    tex_desc.height = context.denoised_buffer_params.height;
  
    tex_desc.pixelFormat = MTLPixelFormatRGBA16Float;
    output_texture = [device newTextureWithDescriptor: tex_desc];
    
    // After textures are created, load the shader libraries for texture processing.
    
    if (!color_pre_pso || !color_post_pso || !guiding_pre_pso) {
      NSError *error = nil;
      id<MTLLibrary> library = [device newLibraryWithSource: @(texture_process_kernels)
                                                    options: nil
                                                      error: &error];
      
      if (!library) {
        NSLog(@"Failed to compile MetalFX kernels: %@", error);
        return false;
      }
            
      color_pre_fn = (id<MTLFunction>) [library newFunctionWithName: @"filter_color_preprocess"];
      guiding_pre_fn = (id<MTLFunction>) [library newFunctionWithName: @"filter_guiding_preprocess"];
      color_post_fn = (id<MTLFunction>) [library newFunctionWithName: @"filter_color_postprocess"];
      
      [library release];
      
      color_pre_pso = [device newComputePipelineStateWithFunction: (id<MTLFunction>) color_pre_fn error: &error];
      guiding_pre_pso = [device newComputePipelineStateWithFunction: (id<MTLFunction>) guiding_pre_fn error: &error];
      color_post_pso = [device newComputePipelineStateWithFunction: (id<MTLFunction>) color_post_fn error: &error];
      
      if (!color_pre_pso || !color_post_pso || !guiding_pre_pso) {
        return false;
      }
    }
    
    last_width = context.denoised_buffer_params.width;
    last_height = context.denoised_buffer_params.height;
    last_upscale_factor = context.denoise_params.upscale_factor;
    last_use_hit_distance = context.denoise_params.use_hit_distance;
    
    return true;
  }
  
  return false;
}

bool MetalFXDenoiser::denoise_configure_if_needed(DenoiseContext & /*context*/)
{
  return true;
}

bool MetalFXDenoiser::denoise_filter_color_preprocess(const DenoiseContext &context, const DenoisePass &pass)
{
  if (pass.type != get_actual_display_pass_type(context.buffer_params)) {
    return DenoiserGPU::denoise_filter_color_preprocess(context, pass);
  }
  
  MetalDeviceQueue *queue = static_cast<MetalDeviceQueue *>(denoiser_queue_.get());
  id<MTLComputeCommandEncoder> encoder = (id<MTLComputeCommandEncoder>) queue->native_compute_encoder();
  
  [encoder setComputePipelineState: (id<MTLComputePipelineState>) color_pre_pso];
  
  BufferParams buffer_params = context.buffer_params;
  
  PreProcessParams params = {
    buffer_params.full_x,
    buffer_params.full_y,
    buffer_params.width,
    buffer_params.height,
    buffer_params.offset,
    buffer_params.stride,
    buffer_params.pass_stride,
    pass.denoised_offset,
    pass.num_components
  };
  
  id<MTLBuffer> render_buffer = (id<MTLBuffer>) denoiser_device_->get_native_buffer(context.render_buffers->buffer.device_pointer);
  
  [encoder setBuffer: render_buffer offset: 0 atIndex: 0];
  [encoder setTexture: (id<MTLTexture>) color_texture atIndex: 0];
  [encoder setBytes: &params length: sizeof(params) atIndex: 1];
  
  MTLSize gridSize = MTLSizeMake(params.width, params.height, 1);
  id<MTLComputePipelineState> pso = (id<MTLComputePipelineState>) color_pre_pso;
  MTLSize threadSize = MTLSizeMake(pso.threadExecutionWidth, pso.maxTotalThreadsPerThreadgroup / pso.threadExecutionWidth, 1);
  
  [encoder dispatchThreads: gridSize threadsPerThreadgroup: threadSize];
  queue->close_compute_encoder();
  
  return true;
}

bool MetalFXDenoiser::denoise_filter_guiding_preprocess(DenoiseContext &context)
{

  MetalDeviceQueue *queue = static_cast<MetalDeviceQueue *>(denoiser_queue_.get());
  id<MTLComputeCommandEncoder> encoder = (id<MTLComputeCommandEncoder>) queue->native_compute_encoder();
  
  [encoder setComputePipelineState: (id<MTLComputePipelineState>) guiding_pre_pso];
  
  BufferParams buffer_params = context.buffer_params;
  
  const int specular_albedo_pass = context.denoise_params.use_hit_distance ?
    context.buffer_params.get_pass_offset(PASS_GLOSSY_COLOR) :
    context.buffer_params.get_pass_offset(PASS_DENOISING_SPECULAR_ALBEDO);
  
  GuidingParams params = {
    buffer_params.offset,
    buffer_params.stride,
    buffer_params.pass_stride,
    context.pass_sample_count,
    context.buffer_params.get_pass_offset(PASS_DENOISING_DEPTH),
    context.pass_denoising_albedo,
    specular_albedo_pass,
    context.buffer_params.get_pass_offset(PASS_DENOISING_SPECULAR_MOTION),
    context.buffer_params.get_pass_offset(PASS_DENOISING_SPECULAR_HIT_DISTANCE),
    context.pass_denoising_normal,
    context.buffer_params.get_pass_offset(PASS_DENOISING_ROUGHNESS),
    context.buffer_params.get_pass_offset(PASS_DENOISING_BACKWARD_MOTION),
    buffer_params.full_x,
    buffer_params.full_y,
    buffer_params.width,
    buffer_params.height,
    context.num_samples,
    context.denoise_params.use_hit_distance,
  };
  
  id<MTLBuffer> render_buffer = (id<MTLBuffer>) denoiser_device_->get_native_buffer(context.render_buffers->buffer.device_pointer);
  
  [encoder setBuffer: render_buffer offset: 0 atIndex: 0];
  [encoder setTexture: (id<MTLTexture>) depth_texture atIndex: 0];
  [encoder setTexture: (id<MTLTexture>) motion_texture atIndex: 1];
  [encoder setTexture: (id<MTLTexture>) normal_texture atIndex: 2];
  [encoder setTexture: (id<MTLTexture>) roughness_texture atIndex: 3];
  [encoder setTexture: (id<MTLTexture>) diffuse_albedo_texture atIndex: 4];
  [encoder setTexture: (id<MTLTexture>) specular_albedo_texture atIndex: 5];
  [encoder setTexture: (id<MTLTexture>) specular_hit_distance_texture atIndex: 6];
  [encoder setBytes: &params length: sizeof(params) atIndex: 1];
  
  MTLSize gridSize = MTLSizeMake(params.width, params.height, 1);
  id<MTLComputePipelineState> pso = (id<MTLComputePipelineState>) guiding_pre_pso;
  MTLSize threadSize = MTLSizeMake(pso.threadExecutionWidth, pso.maxTotalThreadsPerThreadgroup / pso.threadExecutionWidth, 1);
  
  [encoder dispatchThreads: gridSize threadsPerThreadgroup: threadSize];
  queue->close_compute_encoder();
  
  return true;
}

bool MetalFXDenoiser::denoise_filter_color_postprocess(const DenoiseContext &context, const DenoisePass &pass)
{
  if (pass.type != get_actual_display_pass_type(context.buffer_params)) {
    return DenoiserGPU::denoise_filter_color_postprocess(context, pass);
  }
  
  MetalDeviceQueue *queue = static_cast<MetalDeviceQueue *>(denoiser_queue_.get());
  id<MTLComputeCommandEncoder> encoder = (id<MTLComputeCommandEncoder>) queue->native_compute_encoder();
  
  [encoder setComputePipelineState: (id<MTLComputePipelineState>) color_post_pso];
  
  BufferParams buffer_params = context.denoised_buffer_params;
  
  PostProcessParams params {
    buffer_params.full_x,
    buffer_params.full_y,
    buffer_params.width,
    buffer_params.height,
    buffer_params.offset,
    buffer_params.stride,
    buffer_params.pass_stride,
    context.num_samples,
    pass.noisy_offset,
    pass.denoised_offset,
    context.pass_sample_count,
    pass.num_components,
    params_.upscale_factor,
  };
  
  id<MTLBuffer> render_buffer = (id<MTLBuffer>) denoiser_device_->get_native_buffer(context.render_buffers->buffer.device_pointer);
  
  [encoder setBuffer: render_buffer offset: 0 atIndex: 0];
  [encoder setTexture: (id<MTLTexture>) output_texture atIndex: 0];
  [encoder setBytes: &params length: sizeof(params) atIndex: 1];
  
  MTLSize gridSize = MTLSizeMake(params.width, params.height, 1);
  id<MTLComputePipelineState> pso = (id<MTLComputePipelineState>) color_post_pso;
  MTLSize threadSize = MTLSizeMake(pso.threadExecutionWidth, pso.maxTotalThreadsPerThreadgroup / pso.threadExecutionWidth, 1);
  
  [encoder dispatchThreads: gridSize threadsPerThreadgroup: threadSize];
  queue->close_compute_encoder();
  
  return true;
}

bool MetalFXDenoiser::denoise_run(const DenoiseContext &context, const DenoisePass &pass)
{
  if (pass.type != get_actual_display_pass_type(context.buffer_params)) {
    return true;
  }
  
  id<MTLFXTemporalDenoisedScaler> denoiser = (id<MTLFXTemporalDenoisedScaler>) mtlfx_denoiser;
  
  MetalDeviceQueue *queue = static_cast<MetalDeviceQueue *>(denoiser_queue_.get());
  id<MTLCommandBuffer> command_buffer = (id<MTLCommandBuffer>) queue->native_command_buffer();

  denoiser.colorTexture               = (id<MTLTexture>) color_texture;
  denoiser.depthTexture               = (id<MTLTexture>) depth_texture;
  denoiser.motionTexture              = (id<MTLTexture>) motion_texture;
  denoiser.normalTexture              = (id<MTLTexture>) normal_texture;
  denoiser.roughnessTexture           = (id<MTLTexture>) roughness_texture;
  denoiser.diffuseAlbedoTexture       = (id<MTLTexture>) diffuse_albedo_texture;
  denoiser.specularAlbedoTexture      = (id<MTLTexture>) specular_albedo_texture;
  
  if (context.denoise_params.use_hit_distance) {
    denoiser.specularHitDistanceTexture = (id<MTLTexture>) specular_hit_distance_texture;
  }
  
  denoiser.outputTexture              = (id<MTLTexture>) output_texture;
  denoiser.depthReversed              = false;
  denoiser.jitterOffsetX              = context.pixel_jitter.x;
  denoiser.jitterOffsetY              = context.pixel_jitter.y;
  denoiser.motionVectorScaleX         = 1.0;
  denoiser.motionVectorScaleY         = 1.0;
  
  denoiser.worldToViewMatrix = matrix_from_transform(camera_.worldtocamera);
  denoiser.viewToClipMatrix  = matrix_from_transform(view_to_clip(camera_));
  denoiser.shouldResetHistory = should_reset_history;
  
  @autoreleasepool {
    [denoiser encodeToCommandBuffer: command_buffer];
  }
  
  should_reset_history = false;

  return true;
}

CCL_NAMESPACE_END

#endif

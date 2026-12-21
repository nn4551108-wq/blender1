/* SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#pragma once

#ifdef WITH_HIP

#  include <cstring>
#  include <string>

#  ifdef WITH_HIP_DYNLOAD
#    include "hipew.h"
#  endif

CCL_NAMESPACE_BEGIN

class HIPDevice;

/* Utility to push/pop HIP context. */
class HIPContextScope {
 public:
  HIPContextScope(HIPDevice *device);
  ~HIPContextScope();

 private:
  HIPDevice *device;
};

/* Utility for checking return values of HIP function calls. */
#  define hip_device_assert(hip_device, stmt) \
    { \
      hipError_t result = stmt; \
      if (result != hipSuccess) { \
        const char *name = hipewErrorString(result); \
        hip_device->set_error( \
            string_printf("%s in %s (%s:%d)", name, #stmt, __FILE__, __LINE__)); \
      } \
    } \
    (void)0

#  define hip_assert(stmt) hip_device_assert(this, stmt)

#  ifndef WITH_HIP_DYNLOAD
/* Transparently implement some functions, so majority of the file does not need
 * to worry about difference between dynamically loaded and linked HIP at all. */
const char *hipewErrorString(hipError_t result);
const char *hipewCompilerPath();
int hipewCompilerVersion();
#  endif /* !WITH_HIP_DYNLOAD */

bool hipSupportsDriver();

static std::string hipDeviceArch(const int hipDevId)
{
  hipDeviceProp_t props;
  hipGetDeviceProperties(&props, hipDevId);
  const char *arch = strtok(props.gcnArchName, ":");
  return (arch == nullptr) ? props.gcnArchName : arch;
}

/**
 * AMD Instinct accelerators with the CDNA compute architecture:
 * MI300X (gfx942) and MI350X/MI355X (gfx950).
 *
 * They run 64-wide waves and have no ray tracing hardware.
 *
 * @param hipDevId HIP device ordinal.
 * @return True when the device is one of the CDNA architectures listed above.
 */
static inline bool hipIsInstinctCDNA(const int hipDevId)
{
  const std::string arch = hipDeviceArch(hipDevId);
  return (arch == "gfx942" || arch == "gfx950");
}

/**
 * Whether the device can sample HIP texture objects.
 *
 * gfx94x and gfx95x (MI300, MI350) have no texture units, and HIP defines
 * `__HIP_NO_IMAGE_SUPPORT` for them. Their kernels sample images in software from linear
 * memory with `kernel/util/image.h`, like the oneAPI software texturing path.
 *
 * @param hipDevId HIP device ordinal.
 * @return False for gfx94x and gfx95x, true otherwise.
 */
static inline bool hipHasImageSupport(const int hipDevId)
{
  const std::string arch = hipDeviceArch(hipDevId);
  return !(arch.rfind("gfx94", 0) == 0 || arch.rfind("gfx95", 0) == 0);
}

/**
 * Extra hipcc flags for compiling Cycles kernels for an architecture. Must match
 * `kernel/device/hip/CMakeLists.txt`.
 *
 * On gfx9 (CDNA) some kernel functions exceed the 128 KiB branch range. When the compiler
 * reserves a register pair for their long branches, ROCm 7 can hand it s[30:31], the return
 * address, and the function then never returns. Without the reservation the compiler picks a
 * free pair as it expands each long branch.
 *
 * @param arch GPU architecture name, e.g. "gfx942".
 * @return Flags to append, with a leading space, or an empty string.
 */
static inline const char *hipArchKernelCompileFlags(const std::string &arch)
{
  return (arch.rfind("gfx9", 0) == 0) ? " -mllvm -amdgpu-long-branch-factor=0" : "";
}

static inline bool hipSupportsDevice(const int hipDevId)
{
  int major, minor;
  hipDeviceGetAttribute(&major, hipDeviceAttributeComputeCapabilityMajor, hipDevId);
  hipDeviceGetAttribute(&minor, hipDeviceAttributeComputeCapabilityMinor, hipDevId);

  return (major >= 10) || hipIsInstinctCDNA(hipDevId);
}

static inline bool hipIsRDNA2OrNewer(const int hipDevId)
{
  int major, minor;
  hipDeviceGetAttribute(&major, hipDeviceAttributeComputeCapabilityMajor, hipDevId);
  hipDeviceGetAttribute(&minor, hipDeviceAttributeComputeCapabilityMinor, hipDevId);

  return (major > 10 || (major == 10 && minor >= 3));
}

static inline bool hipSupportsDeviceOIDN(const int hipDevId)
{
  /* Matches HIPDevice::getArch in HIP. */
  const std::string arch = hipDeviceArch(hipDevId);
  return (arch == "gfx1030" || arch == "gfx1031" || arch == "gfx1032" || arch == "gfx1034" ||
          arch == "gfx1035" || arch == "gfx1036" || arch == "gfx1100" || arch == "gfx1101" ||
          arch == "gfx1102" || arch == "gfx1103" || arch == "gfx1150" || arch == "gfx1151" ||
          arch == "gfx1152" || arch == "gfx1200" || arch == "gfx1201");
}

CCL_NAMESPACE_END

#endif /* WITH_HIP */

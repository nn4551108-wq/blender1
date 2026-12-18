# Storm Vulkan GPU hang on Intel Arc: test instructions

TEMPORARY, not for landing.

## Summary

All failures are `VK_ERROR_DEVICE_LOST`, which means Windows reset the GPU (TDR).

- Every failing test renders a VDB volume. `instance_types` contains `smoke.vdb`.
  `instance_bvh2_split_displace` has no volume: it is likely fallout from an earlier
  reset in the same Blender process.
- VDB tests with a black world pass. A non-black world adds a dome light, and the
  volume shader then ray marches light transmittance towards it at every camera ray
  step, even though dome lights contribute nothing to volumes in Storm.
- The `principled_blackbody` crash happens after repeated resets: `vkCreateInstance`
  fails, and HgiVulkan carries on with a null instance.
- Blender renders volumes in the regular `HdxRenderTask` pass, not the OIT volume
  task, so OIT is not involved.
- On lavapipe, Vulkan validation (core and sync) is clean, renders take under 2s,
  and the generated SPIR-V contains no fp64.

Changes in this branch:

| Patch | What it does |
|-------|--------------|
| `usd_vulkan_device_creation_failure.diff` + `engine.cc` | No crash when instance or device creation fails. Hydra reports an error instead. |
| `usd_storm_volume_steps.diff` | Volume shader: step count robust against NaN and negative values, and no light ray march for zero-attenuation lights such as dome lights. Bit-identical images on lavapipe. Suspected fix, unconfirmed. |
| `usd_vulkan_debug_gpu_hang.diff` | TEMPORARY: `HGIVULKAN_DEBUG_SUBMIT` and `HGIVULKAN_ENABLE_ROBUSTNESS` env vars, see below. |
| `storm_debug_volume_shader.py` | TEMPORARY: edits the installed `volume.glslfx` for bisecting, no rebuild needed. |

Paths below assume a Visual Studio build, with `<build>\bin\Release`. For Ninja builds
use `<build>\bin`.

## Step 0: test the shader fix without rebuilding USD (optional)

`volume.glslfx` is loaded at runtime, so the shader fix can be tested with the current
build. Re-run the script after every install, since that overwrites the shader.

```
python storm_debug_volume_shader.py <build>\bin\Release fix
ctest -C Release -R "storm_.*_vulkan_(openvdb|instancing)"
python storm_debug_volume_shader.py <build>\bin\Release original
```

## Step 1: rebuild USD once

Rebuild the USD dependency with this branch (3 new patches), update the lib folder, and
rebuild and install Blender. Then run:

```
ctest -C Release -R "storm_.*_vulkan_(openvdb|instancing)"
```

If everything passes, the shader fix was enough. Also try Step 2 once to confirm
that the debug output appears.

## Step 2: find out what hangs

Run one failing file directly, so the stderr output is visible. Use
`BLENDER_HYDRA_EXPORT_METHOD=USD` for the `storm_usd_*` variants.

```
set BLENDER_HYDRA_EXPORT_METHOD=HYDRA
set HGIVULKAN_DEBUG_SUBMIT=50
<build>\bin\Release\blender.exe --background --factory-startup --enable-autoexec ^
  --gpu-backend vulkan --debug-gpu-backend-no-fallback ^
  tests\files\render\openvdb\openvdb_smoke.blend ^
  -P tests\python\storm_render_tests.py -o C:\tmp\storm_ -F PNG -f 1
```

`HGIVULKAN_DEBUG_SUBMIT=<ms>` makes every queue submission wait for completion, and
prints submissions that fail or take at least `<ms>` milliseconds:

```
HGIVULKAN_DEBUG_SUBMIT: submit 13 VK_SUCCESS 23.9 ms: [HdSt_RenderPass: ]
```

- The labels name the work. `[HdSt_RenderPass: ]` is the main pass, with all
  geometry and volumes. `domeLight*` are the dome light compute passes.
- About 2000 ms or more before `VK_ERROR_DEVICE_LOST` means a TDR timeout: the GPU
  was still busy (too slow, or an endless loop).
- A short time before `VK_ERROR_DEVICE_LOST` points to a GPU fault, such as an out
  of bounds access.

## Step 3: narrow down

Run each of these separately with the same command as in Step 2, and note which pass.

| Test | How | If it passes |
|------|-----|--------------|
| Out of bounds | `set HGIVULKAN_ENABLE_ROBUSTNESS=1` | An out of bounds buffer or image access. It prints which robustness features were enabled. |
| No volume shading | `python storm_debug_volume_shader.py <build>\bin\Release discard` | The volume fragment shader is the trigger. |
| Fewer steps | `... fix,max_steps=100` | Ray march cost or loop count. |
| No light ray march | `... fix,no_lighting` | The light transmittance loop. |
| Longer TDR timeout | Registry `HKLM\SYSTEM\CurrentControlSet\Control\GraphicsDrivers`, DWORD `TdrDelay` = `60`, then reboot. Remove it afterwards. | It is only slow. `HGIVULKAN_DEBUG_SUBMIT` then shows how slow. |

Restore the shader with `python storm_debug_volume_shader.py <build>\bin\Release original`
(or with `fix`, which is the same as the new USD build).

Other existing switches worth a try for `instance_types`:
`HD_ENABLE_GPU_INSTANCE_FRUSTUM_CULLING=0`, `HGIVULKAN_ENABLE_MULTI_DRAW_INDIRECT=0`.

## What to send back

- The `HGIVULKAN_DEBUG_SUBMIT` lines for one or two failing files.
- Which rows in the Step 3 table pass.
- The Intel driver version.

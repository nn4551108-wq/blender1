# SPDX-FileCopyrightText: 2022 Blender Authors
#
# SPDX-License-Identifier: Apache-2.0

import enum
import time


class RecordStage(enum.Enum):
    INIT = 0,
    WAIT_SHADERS = 1,
    WARMUP = 2,
    RECORD = 3,
    FINISHED = 4


WARMUP_SECONDS = 3
WARMUP_FRAMES = 10
SHADER_FALLBACK_SECONDS = 60
RECORD_PLAYBACK_ITER = 3
MIN_NUM_FRAMES_TOTAL = 250
MIN_RECORDING_TIME_SECONDS = 20
MAX_RECORDING_TIME_SECONDS = 60  # still finishes last iteration
LOG_KEY = "ANIMATION_PERFORMANCE: "

# Render resolutions for EEVEE playback benchmarking.
# The "default" resolution is used when multi-resolution tests are disabled.
# All resolutions are used when multi-resolution tests are enabled.
RESOLUTIONS = {
    "default": (1024, 768),
    "1080": (1920, 1080),
}

# Tests that measure resolution scalability: run at every resolution in RESOLUTIONS.
MULTI_RESOLUTION_TESTS = {
    'blender290-fox', 'blender291-autumn', 'blender400-gaku',
    'rain_restaurant', 'sponza', 'barbershop_interior', 'billiard-fisheye',
}


def _parse_result(log_lines: list) -> dict:
    for line in log_lines:
        if line.startswith(LOG_KEY):
            result_str = line[len(LOG_KEY):]
            return eval(result_str)

    raise Exception("No playback performance result found in log.")


def _run(args):
    import bpy

    global record_stage
    record_stage = RecordStage.INIT

    bpy.app.handlers.frame_change_post.append(frame_change_handler)
    bpy.ops.screen.animation_play()


def frame_change_handler(scene):
    import bpy

    global record_stage
    global frame_set_mode
    global start_time
    global start_record_time
    global start_warmup_time
    global warmup_frame
    global stop_record_time
    global playback_iteration
    global num_frames

    if record_stage == RecordStage.INIT:
        screen = bpy.context.window_manager.windows[0].screen
        bpy.context.scene.sync_mode = 'NONE'
        frame_set_mode = False
        # Overwrite animation FPS limit set by .blend files.
        bpy.context.scene.render.fps = 1000

        for area in screen.areas:
            if area.type == 'VIEW_3D':
                space = area.spaces[0]
                space.shading.type = 'RENDERED'
                space.overlay.show_overlays = False

        start_time = time.perf_counter()
        record_stage = RecordStage.WAIT_SHADERS

    elif record_stage == RecordStage.WAIT_SHADERS:
        shaders_compiled = False
        if hasattr(bpy.app, 'is_job_running'):
            shaders_compiled = not bpy.app.is_job_running("SHADER_COMPILATION")
        else:
            # Fallback when is_job_running doesn't exists by waiting for a time.
            shaders_compiled = time.perf_counter() - start_time > SHADER_FALLBACK_SECONDS

        if shaders_compiled:
            start_warmup_time = time.perf_counter()
            warmup_frame = 0
            record_stage = RecordStage.WARMUP

    elif record_stage == RecordStage.WARMUP:
        if frame_set_mode:
            # scene.frame_set results in a recursive call to frame_change_handler.
            # Avoid running into a RecursionError.
            return
        warmup_frame += 1
        # Check for two-stage shader compilation that can happen later than the first frame.
        if hasattr(bpy.app, 'is_job_running') and bpy.app.is_job_running("SHADER_COMPILATION"):
            record_stage = RecordStage.WAIT_SHADERS
        elif time.perf_counter() - start_warmup_time > WARMUP_SECONDS and warmup_frame > WARMUP_FRAMES:
            playback_iteration = 0
            num_frames = 0
            scene = bpy.context.scene
            frame_set_mode = True
            scene.frame_set(scene.frame_start)
            frame_set_mode = False
            start_record_time = time.perf_counter()
            record_stage = RecordStage.RECORD

    elif record_stage == RecordStage.RECORD:
        current_time = time.perf_counter()
        scene = bpy.context.scene
        num_frames += 1
        if scene.frame_current == scene.frame_end:
            playback_iteration += 1
            reached_new_playback_iteration = True
        else:
            reached_new_playback_iteration = False

        elapsed_seconds = current_time - start_record_time
        reached_min_recording_time = elapsed_seconds >= MIN_RECORDING_TIME_SECONDS

        # Make sure that the playback iteration is finished even when the minimum recording time
        # has been reached.
        if (playback_iteration >= RECORD_PLAYBACK_ITER and num_frames >= MIN_NUM_FRAMES_TOTAL and
            reached_new_playback_iteration and reached_min_recording_time) \
                or (reached_new_playback_iteration and elapsed_seconds >= MAX_RECORDING_TIME_SECONDS):
            stop_record_time = current_time
            record_stage = RecordStage.FINISHED

    elif record_stage == RecordStage.FINISHED:
        bpy.ops.screen.animation_cancel()
        elapsed_seconds = stop_record_time - start_record_time
        avg_frame_time = elapsed_seconds / num_frames
        fps = 1.0 / avg_frame_time
        shader_compilation_time = start_warmup_time - start_time
        print(f"{LOG_KEY}{{'fps': {fps}, 'shader_compilation_time': {shader_compilation_time} }}")
        bpy.app.handlers.frame_change_post.remove(frame_change_handler)
        bpy.ops.wm.quit_blender()


if __name__ == '__main__':
    _run(None)

else:
    import api

    class EeveeTest(api.Test):
        def __init__(self, filepath, multi_resolution: bool):
            self.filepath = filepath
            self.multi_resolution = multi_resolution

        def name(self):
            return self.filepath.stem

        def category(self):
            return "eevee"

        def use_device(self) -> bool:
            return True

        def supported_device_types(self):
            return [
                "METAL", "METAL-RT", "VULKAN", "OPENGL",
            ]

        def remove_redundant_device_types(self, devices):
            return self.remove_redundant_hwrt_device_types(devices)

        def use_background(self):
            return False

        def _run_once(self, env, blender_args, window_size) -> dict:
            args = {}
            _, log = env.run_in_blender(_run, args, blender_args, foreground=True, window_size=window_size)
            return _parse_result(log)

        def run(self, env, device_id, gpu_backend):
            blender_args = api.test.Test.blender_gpu_arguments(device_id, gpu_backend)
            blender_args.append(self.filepath)

            if not self.multi_resolution:
                return self._run_once(env, blender_args, RESOLUTIONS["default"])

            result = {}
            for resolution_name, resolution in RESOLUTIONS.items():
                resolution_result = self._run_once(env, blender_args, resolution)
                # Output key is "fps" for the default resolution, "fps_<name>" for others.
                key = 'fps' if resolution_name == "default" else f"fps_{resolution_name}"
                for metric, value in resolution_result.items():
                    if metric == 'fps':
                        result[key] = value
                    elif resolution_name == "default":
                        # Keep non-fps metrics from the default resolution only.
                        result[metric] = value
            return result

    def generate(env):
        filepaths = env.find_blend_files('eevee/*')
        return [EeveeTest(filepath, filepath.stem in MULTI_RESOLUTION_TESTS) for filepath in filepaths]

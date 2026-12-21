# SPDX-FileCopyrightText: 2022 Blender Authors
#
# SPDX-License-Identifier: Apache-2.0

import enum
import math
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
# Recording ends once enough frames have been sampled for the measurement to be stable.
MIN_SAMPLES = 400
# Maximum recording time, used as a safety net for slow scenes that never converge.
MAX_RECORDING_TIME_SECONDS = 10
# Relative standard error of the mean below which the measurement is considered stable.
# The standard error shrinks with the square root of the sample count, so this threshold
# bounds the uncertainty of the reported frame rate.
TARGET_RELATIVE_SEM = 0.003
LOG_KEY = "ANIMATION_PERFORMANCE: "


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
    global start_warmup_time
    global start_record_time
    global warmup_frame
    global frame_intervals
    global last_frame_time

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
            frame_set_mode = True
            scene.frame_set(scene.frame_start)
            frame_set_mode = False
            frame_intervals = []
            last_frame_time = time.perf_counter()
            start_record_time = last_frame_time
            record_stage = RecordStage.RECORD

    elif record_stage == RecordStage.RECORD:
        current_time = time.perf_counter()
        scene = bpy.context.scene
        frame_intervals.append(current_time - last_frame_time)
        last_frame_time = current_time

        if scene.frame_current == scene.frame_end and \
                _recording_can_stop(frame_intervals, current_time - start_record_time):
            record_stage = RecordStage.FINISHED

    elif record_stage == RecordStage.FINISHED:
        bpy.ops.screen.animation_cancel()
        fps = _measure_fps(frame_intervals)
        shader_compilation_time = start_warmup_time - start_time
        print(f"{LOG_KEY}{{'fps': {fps}, 'shader_compilation_time': {shader_compilation_time} }}")
        bpy.app.handlers.frame_change_post.remove(frame_change_handler)
        bpy.ops.wm.quit_blender()


def _measure_fps(frame_intervals: list) -> float:
    # Trimmed mean of per-frame intervals, dropping the largest 5%.
    # This avoids occasional slow frames due to garbage collection or driver stalls.
    num_samples = len(frame_intervals)
    if num_samples == 0:
        return 0.0
    if num_samples > 20:
        trim_count = num_samples // 20
        sorted_intervals = sorted(frame_intervals)
        kept_intervals = sorted_intervals[:-trim_count]
    else:
        kept_intervals = frame_intervals

    total_time = math.fsum(kept_intervals)
    if total_time <= 0.0:
        return 0.0
    return len(kept_intervals) / total_time


def _recording_can_stop(frame_intervals: list, elapsed_seconds: float) -> bool:
    if elapsed_seconds >= MAX_RECORDING_TIME_SECONDS:
        return True

    num_samples = len(frame_intervals)
    if num_samples < MIN_SAMPLES:
        return False

    # Stop once the uncertainty of the mean frame time is small enough.
    mean_interval = math.fsum(frame_intervals) / num_samples
    if mean_interval <= 0.0:
        return True
    variance = math.fsum((interval - mean_interval) ** 2 for interval in frame_intervals) / (num_samples - 1)
    standard_error = math.sqrt(variance / num_samples)
    return standard_error / mean_interval < TARGET_RELATIVE_SEM


if __name__ == '__main__':
    _run(None)

else:
    import api

    class EeveeTest(api.Test):
        def __init__(self, filepath):
            self.filepath = filepath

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

        def run(self, env, device_id, gpu_backend):
            args = {}

            blender_args = api.test.Test.blender_gpu_arguments(device_id, gpu_backend)
            blender_args.append(self.filepath)

            _, log = env.run_in_blender(_run, args, blender_args, foreground=True)
            for line in log:
                if line.startswith(LOG_KEY):
                    result_str = line[len(LOG_KEY):]
                    result = eval(result_str)
                    return result

            raise Exception("No playback performance result found in log.")

    def generate(env):
        filepaths = env.find_blend_files('eevee/*')
        return [EeveeTest(filepath) for filepath in filepaths]

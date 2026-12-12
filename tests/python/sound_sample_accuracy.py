# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

# ./blender.bin --background --factory-startup --python tests/python/sound_sample_accuracy.py

"""
Sample accuracy of sound playback, mixdown and movie export.

The sounds played encode their own sample index (sample value = index + 1), so every sample that
comes out says exactly which source sample it is, and 0 means silence. Times map to the nearest
sample. A strip that begins at time b plays from the sample nearest to b, and the audio of a frame
range a..b covers the samples from the one nearest to a / fps up to the one before the sample
nearest to (b + 1) / fps.

The tests of Audaspace itself use the `aud` module directly (reading and writing files needs its
FFmpeg plugin); the others render or mix down scenes and need Blender with FFmpeg.
"""

import os
import sys
import tempfile
import unittest
import wave

import aud
import numpy as np

try:
    import bpy
except ImportError:
    # Allows running the `aud` tests against a standalone build of the module.
    bpy = None

RATE = 48000


def ffmpeg_supported():
    return bpy is None or bpy.app.ffmpeg.supported


@unittest.skipUnless(ffmpeg_supported(), "needs FFmpeg")
class AudaspaceFileTest(unittest.TestCase):
    """Reading and writing sound files through Audaspace's FFmpeg plugin."""

    def setUp(self):
        self.tempdir = tempfile.TemporaryDirectory()

    def tearDown(self):
        self.tempdir.cleanup()

    def path(self, name):
        return os.path.join(self.tempdir.name, name)

    def test_s16_round_trip(self):
        # Every 16-bit value read from a file and written again must come back unchanged.
        values = np.arange(-32768, 32768, dtype=np.int64)
        values = np.append(values, 0)  # not a multiple of the write buffer
        with wave.open(self.path("in.wav"), "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(RATE)
            w.writeframes(values.astype("<i2").tobytes())
        aud.Sound(self.path("in.wav")).write(self.path("out.wav"), rate=RATE, channels=aud.CHANNELS_MONO,
                                             format=aud.FORMAT_S16, container=aud.CONTAINER_WAV,
                                             codec=aud.CODEC_PCM)
        with wave.open(self.path("out.wav")) as w:
            got = np.frombuffer(w.readframes(len(values)), dtype="<i2")
        bad = np.nonzero(got[:len(values)] != values[:len(got)])[0]
        self.assertEqual(len(bad), 0, "values changed: %s" % [(int(values[i]), int(got[i])) for i in bad[:5]])

    def test_pcm_file_has_written_length(self):
        # A PCM file written in blocks must end after the last block, not repeat it.
        for length, buffersize in ((69600, 1024), (69600, 4096), (2000, 1024)):
            with self.subTest(length=length, buffersize=buffersize):
                path = self.path("pcm_%d_%d.wav" % (length, buffersize))
                # index / 2^24 is exact in float32 and within the writer's clamping range.
                data = (np.arange(length, dtype=np.float32) / (1 << 24))[:, None].repeat(2, 1)
                aud.Sound.buffer(data, RATE).write(path, rate=RATE, channels=aud.CHANNELS_STEREO,
                                                   format=aud.FORMAT_FLOAT32, container=aud.CONTAINER_WAV,
                                                   codec=aud.CODEC_PCM, buffersize=buffersize)
                got = aud.Sound(path).data()[:, 0]
                self.assertEqual(len(got), length)
                np.testing.assert_array_equal(got * (1 << 24), np.arange(length))


def main():
    argv = [sys.argv[0]]
    if '--' in sys.argv:
        argv += sys.argv[sys.argv.index('--') + 1:]

    unittest.main(argv=argv)


if __name__ == "__main__":
    main()

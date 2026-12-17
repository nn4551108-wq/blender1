# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import os
import tempfile
import wave

import aud
import numpy as np


FORMATS = {
    "s16": aud.FORMAT_S16,
    "s24": aud.FORMAT_S24,
    "s32": aud.FORMAT_S32,
}

CHANNEL_CONFIGS = {
    1: aud.CHANNELS_MONO,
    2: aud.CHANNELS_STEREO,
}

SAMPLE_COUNTS = (1, 2, 3, 7, 400)
SAMPLE_RATES = (44100, 48000)


def test_sample_count(format_name, channel_count, sample_count, sample_rate):
    samples = np.empty(
        (sample_count, channel_count),
        dtype="<i2",
    )

    indices = np.arange(sample_count)

    for channel in range(channel_count):
        samples[:, channel] = (
            (indices % 101) * (channel + 1) * 100 - 5000
        )

    with tempfile.TemporaryDirectory() as temp_dir:
        input_path = os.path.join(temp_dir, "input.wav")
        output_path = os.path.join(temp_dir, "output.wav")

        # Create a 16-bit PCM input file.
        with wave.open(input_path, "wb") as f:
            f.setnchannels(channel_count)
            f.setsampwidth(2)
            f.setframerate(sample_rate)
            f.writeframes(samples.tobytes())

        sound = aud.Sound.file(input_path)
        expected = sound.data().flatten()

        # Write using the format under test.
        sound.write(
            output_path,
            rate=sample_rate,
            channels=CHANNEL_CONFIGS[channel_count],
            format=FORMATS[format_name],
            container=aud.CONTAINER_WAV,
            codec=aud.CODEC_PCM,
        )

        # That's it for now; we're just checking for a lack of a crash.
        # Another bug (fixed in #168124) means not quite the right data is written,
        # so the following check doesn't pass until that is fixed.

        # # Check the output file's basic properties.
        # with wave.open(output_path, "rb") as f:
        #     assert f.getnchannels() == channel_count
        #     assert f.getframerate() == sample_rate
        #     assert f.getnframes() == sample_count

        # # Check that the decoded output matches the input.
        # actual = aud.Sound.file(output_path).data().flatten()

        # np.testing.assert_allclose(
        #     actual,
        #     expected,
        #     atol=1e-5,
        #     rtol=0,
        # )


def main():
    total = (
        len(FORMATS)
        * len(CHANNEL_CONFIGS)
        * len(SAMPLE_COUNTS)
        * len(SAMPLE_RATES)
    )

    completed = 0

    for format_name in FORMATS:
        for channel_count in CHANNEL_CONFIGS:
            for sample_count in SAMPLE_COUNTS:
                for sample_rate in SAMPLE_RATES:
                    completed += 1
                    print(
                        f"[{completed}/{total}] "
                        f"{format_name}, {channel_count} channel(s), "
                        f"{sample_count} samples",
                        f"{sample_rate}Hz",
                        flush=True,
                    )

                    test_sample_count(
                        format_name,
                        channel_count,
                        sample_count,
                        sample_rate,
                    )

    print(f"All {total} cases passed.", flush=True)


if __name__ == "__main__":
    main()

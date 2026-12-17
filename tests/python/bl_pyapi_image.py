# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

# ./blender.bin --background --factory-startup --python tests/python/bl_pyapi_image.py -- --test-dir tests/files/imbuf_io

__all__ = (
    "main",
)

import os
import sys
import unittest

import bpy
import imbuf
from imbuf.types import ImBuf

args = None


def pixel(buf, x, y):
    return tuple(buf[y, x, c] for c in range(buf.shape[2]))


def generated_image(name, color, size=(4, 2), tiled=False):
    image = bpy.data.images.new(name, *size, float_buffer=True, tiled=tiled)
    image.generated_color = color
    return image


class TestImageImbufGet(unittest.TestCase):

    def tearDown(self):
        for image in bpy.data.images:
            bpy.data.images.remove(image)

    def test_generated(self):
        image = generated_image("generated", (1.0, 0.0, 1.0, 1.0))
        ibuf = image.imbuf_get()
        self.assertIsInstance(ibuf, ImBuf)
        self.assertEqual(ibuf.size, (4, 2))
        self.assertEqual(ibuf.buffer_type, 'FLOAT')
        with ibuf.with_buffer() as buf:
            self.assertEqual(pixel(buf, 0, 0), (1.0, 0.0, 1.0, 1.0))

    def test_copy_on_write(self):
        image = generated_image("generated", (1.0, 0.5, 0.25, 1.0))
        ibuf = image.imbuf_get()
        with ibuf.with_buffer(write=True) as buf:
            buf[0, 0, 0] = 0.0
        with image.imbuf_get().with_buffer() as buf:
            self.assertEqual(buf[0, 0, 0], 1.0)

    def test_tiles(self):
        image = generated_image("tiled", (1.0, 0.0, 0.0, 1.0), tiled=True)
        image.tiles.new(tile_number=1002)
        image.tiles.active_index = 1
        with bpy.context.temp_override(edit_image=image):
            bpy.ops.image.tile_fill(color=(0.0, 1.0, 0.0, 1.0), width=4, height=2, float=True)

        with image.imbuf_get().with_buffer() as buf:
            self.assertEqual(pixel(buf, 0, 0), (1.0, 0.0, 0.0, 1.0))
        with image.imbuf_get(tile=1002).with_buffer() as buf:
            self.assertEqual(pixel(buf, 0, 0), (0.0, 1.0, 0.0, 1.0))

        with self.assertRaises(ValueError):
            image.imbuf_get(tile=1003)

    def test_tile_non_tiled(self):
        image = generated_image("generated", (1.0, 0.5, 0.25, 1.0))
        self.assertIsNotNone(image.imbuf_get(tile=1001))
        with self.assertRaises(ValueError):
            image.imbuf_get(tile=1002)

    def test_tile_first_not_1001(self):
        image = generated_image("tiled", (1.0, 0.0, 0.0, 1.0), tiled=True)
        image.tiles.new(tile_number=1002)
        image.tiles.active_index = 1
        with bpy.context.temp_override(edit_image=image):
            bpy.ops.image.tile_fill(color=(0.0, 1.0, 0.0, 1.0), width=4, height=2, float=True)
        image.tiles.remove(image.tiles[0])
        self.assertEqual(image.tiles[0].number, 1002)

        # Tile 1001 refers to the first tile if 1001 does not exist.
        for tile in (1001, 1002):
            with image.imbuf_get(tile=tile).with_buffer() as buf:
                self.assertEqual(pixel(buf, 0, 0), (0.0, 1.0, 0.0, 1.0))
        with self.assertRaises(ValueError):
            image.imbuf_get(tile=1003)

    def test_view_not_found(self):
        image = generated_image("generated", (1.0, 0.5, 0.25, 1.0))
        with self.assertRaises(ValueError):
            image.imbuf_get(view_name="left")

    def test_no_layers(self):
        image = generated_image("generated", (1.0, 0.5, 0.25, 1.0))
        with self.assertRaises(ValueError):
            image.imbuf_get(pass_name="Combined")

    def test_keyword_only(self):
        image = generated_image("generated", (1.0, 0.5, 0.25, 1.0))
        with self.assertRaises(TypeError):
            image.imbuf_get(None)

    def test_no_buffer(self):
        image = bpy.data.images.new("missing", 4, 4)
        image.source = 'FILE'
        image.filepath = os.path.join(os.path.dirname(__file__), "missing.png")
        self.assertIsNone(image.imbuf_get())


class TestImageImbufSet(unittest.TestCase):

    def tearDown(self):
        for image in bpy.data.images:
            bpy.data.images.remove(image)

    def test_round_trip(self):
        image = generated_image("generated", (1.0, 0.0, 0.0, 1.0))
        ibuf = image.imbuf_get()
        with ibuf.with_buffer(write=True) as buf:
            buf[1, 2, 1] = 0.75
        image.imbuf_set(ibuf)

        with image.imbuf_get().with_buffer() as buf:
            self.assertEqual(pixel(buf, 2, 1), (1.0, 0.75, 0.0, 1.0))
            self.assertEqual(pixel(buf, 0, 0), (1.0, 0.0, 0.0, 1.0))
        self.assertTrue(image.is_dirty)

    def test_copy_on_write(self):
        image = generated_image("generated", (1.0, 0.0, 0.0, 1.0))
        ibuf = image.imbuf_get()
        image.imbuf_set(ibuf)

        # Writing to the buffer after setting it does not change the image.
        with ibuf.with_buffer(write=True) as buf:
            buf[0, 0, 0] = 0.0
        with image.imbuf_get().with_buffer() as buf:
            self.assertEqual(buf[0, 0, 0], 1.0)

    def test_tile(self):
        image = generated_image("tiled", (1.0, 0.0, 0.0, 1.0), tiled=True)
        image.tiles.new(tile_number=1002)
        image.tiles.active_index = 1
        with bpy.context.temp_override(edit_image=image):
            bpy.ops.image.tile_fill(color=(0.0, 1.0, 0.0, 1.0), width=4, height=2, float=True)

        ibuf = image.imbuf_get(tile=1002)
        with ibuf.with_buffer(write=True) as buf:
            buf[0, 0, 2] = 1.0
        image.imbuf_set(ibuf, tile=1002)

        with image.imbuf_get(tile=1002).with_buffer() as buf:
            self.assertEqual(pixel(buf, 0, 0), (0.0, 1.0, 1.0, 1.0))
        with image.imbuf_get().with_buffer() as buf:
            self.assertEqual(pixel(buf, 0, 0), (1.0, 0.0, 0.0, 1.0))

    def test_size_mismatch(self):
        image = generated_image("generated", (1.0, 0.0, 0.0, 1.0))
        ibuf = imbuf.new((2, 2))
        with self.assertRaises(ValueError):
            image.imbuf_set(ibuf)
        ibuf.free()

    def test_exported_buffer(self):
        image = generated_image("generated", (1.0, 0.0, 0.0, 1.0))
        ibuf = image.imbuf_get()

        # Check correct behavior with overlapping write and image buffer set.
        with ibuf.with_buffer(write=True) as buf:
            buf[0, 0, 0] = 0.5
            image.imbuf_set(ibuf)
            buf[0, 0, 0] = 0.25
        with image.imbuf_get().with_buffer() as buf:
            self.assertEqual(buf[0, 0, 0], 0.5)

        # Binding to BLF exports pixels for writing.
        import blf
        with blf.bind_imbuf(0, ibuf):
            image.imbuf_set(ibuf)
            with ibuf.with_buffer(write=True) as buf:
                buf[0, 0, 0] = 0.75
        with image.imbuf_get().with_buffer() as buf:
            self.assertEqual(buf[0, 0, 0], 0.25)

        # Read-only buffers can be shared.
        with ibuf.with_buffer() as buf:
            image.imbuf_set(ibuf)
            self.assertEqual(buf[0, 0, 0], 0.75)
        with image.imbuf_get().with_buffer() as buf:
            self.assertEqual(buf[0, 0, 0], 0.75)

    def test_colorspace(self):
        # Color space of the image buffer follows the imbuf.
        image = bpy.data.images.new("byte", 4, 2)
        self.assertEqual(image.imbuf_get().colorspace_name, "sRGB")
        image.imbuf_set(imbuf.new((4, 2), colorspace="data"))
        self.assertEqual(image.imbuf_get().colorspace_name, "Non-Color")

        # Byte to float, with its own color space.
        image.imbuf_set(imbuf.new((4, 2), buffer_type='FLOAT'))
        ibuf = image.imbuf_get()
        self.assertEqual(ibuf.buffer_type, 'FLOAT')
        self.assertEqual(ibuf.colorspace_interop_id, "lin_rec709_scene")

    def test_not_imbuf(self):
        image = generated_image("generated", (1.0, 0.0, 0.0, 1.0))
        with self.assertRaises(TypeError):
            image.imbuf_set(None)


class TestImageImbufGetMultilayer(unittest.TestCase):

    def setUp(self):
        if not (args.test_dir and os.path.isdir(args.test_dir)):
            self.skipTest("--test-dir not found")
        filepath = os.path.join(args.test_dir, "multilayer", "101227.exr")
        self.image = bpy.data.images.load(filepath, check_existing=False)
        # Loading the buffer populates the layers.
        self.assertIsNotNone(self.image.imbuf_get())

    def tearDown(self):
        bpy.data.images.remove(self.image)

    def test_passes(self):
        image = self.image
        self.assertEqual(image.type, 'MULTILAYER')

        num_passes = 0
        for layer in image.layers:
            for layer_pass in layer.passes:
                msg = layer.name + "." + layer_pass.name
                ibuf = image.imbuf_get(layer_name=layer.name, pass_name=layer_pass.name)
                self.assertIsInstance(ibuf, ImBuf, msg=msg)
                self.assertEqual(ibuf.channels, layer_pass.channels, msg=msg)
                num_passes += 1
        self.assertGreater(num_passes, 1)

    def test_first_layer(self):
        image = self.image
        layer = image.layers[0]
        ibuf = image.imbuf_get(pass_name=layer.passes[-1].name)
        self.assertEqual(ibuf.channels, layer.passes[-1].channels)

    def test_set_pass(self):
        image = self.image
        layer = image.layers[0]
        layer_pass = layer.passes[-1]
        ibuf = image.imbuf_get(layer_name=layer.name, pass_name=layer_pass.name)
        with ibuf.with_buffer(write=True) as buf:
            buf[0, 0, 0] = 0.125
        image.imbuf_set(ibuf, layer_name=layer.name, pass_name=layer_pass.name)

        ibuf = image.imbuf_get(layer_name=layer.name, pass_name=layer_pass.name)
        with ibuf.with_buffer() as buf:
            self.assertEqual(buf[0, 0, 0], 0.125)

    def test_set_pass_mismatch(self):
        image = self.image
        passes = [(layer, layer_pass) for layer in image.layers for layer_pass in layer.passes]
        src_layer, src_pass = passes[0]
        dst_layer, dst_pass = next(
            (layer, layer_pass) for layer, layer_pass in passes if layer_pass.channels != src_pass.channels)
        ibuf = image.imbuf_get(layer_name=src_layer.name, pass_name=src_pass.name)

        # Channels must match the pass.
        with self.assertRaises(ValueError):
            image.imbuf_set(ibuf, layer_name=dst_layer.name, pass_name=dst_pass.name)

        # Passes must be float, also with matching channels.
        rgba_layer, rgba_pass = next(
            (layer, layer_pass) for layer, layer_pass in passes if layer_pass.channels == 4)
        ibuf_byte = imbuf.new(ibuf.size)
        self.assertEqual(ibuf_byte.channels, 4)
        with self.assertRaises(ValueError):
            image.imbuf_set(ibuf_byte, layer_name=rgba_layer.name, pass_name=rgba_pass.name)
        ibuf_byte.free()

    def test_names_not_found(self):
        image = self.image
        with self.assertRaises(ValueError):
            image.imbuf_get(layer_name="missing")
        with self.assertRaises(ValueError):
            image.imbuf_get(layer_name=image.layers[0].name, pass_name="missing")

    def test_names_before_load(self):
        image = bpy.data.images.load(self.image.filepath, check_existing=False)
        first = self.image.layers[0]
        ibuf = image.imbuf_get(layer_name=first.name, pass_name=first.passes[0].name)
        self.assertEqual(ibuf.channels, first.passes[0].channels)
        bpy.data.images.remove(image)


def main():
    global args
    import argparse

    argv = [__file__] + (sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])

    parser = argparse.ArgumentParser()
    parser.add_argument("--test-dir", dest="test_dir", default="")
    args, remaining = parser.parse_known_args(argv)

    unittest.main(argv=remaining)


if __name__ == "__main__":
    main()

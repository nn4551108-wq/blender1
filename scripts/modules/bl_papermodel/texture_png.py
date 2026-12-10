# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Bounded portable RGB/RGBA8 PNG input and RGBA8 output; no image library dependency."""

from functools import lru_cache
import struct
import zlib

SIGNATURE = b'\x89PNG\r\n\x1a\n'
MAX_BYTES = 32*1024*1024
MAX_PIXELS = 16*1024*1024


def _chunk(kind, data):
    return struct.pack('>I', len(data))+kind+data+struct.pack('>I', zlib.crc32(kind+data))


def encode(width, height, rgba):
    if not 0 < width*height <= MAX_PIXELS or len(rgba) != width*height*4:
        raise ValueError('PAPER_TEXTURE_PNG_BUFFER')
    stride = width*4
    raw = b''.join(b'\0'+rgba[y*stride:(y+1)*stride] for y in range(height))
    return (SIGNATURE+_chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 6, 0, 0, 0))+
            _chunk(b'IDAT', zlib.compress(raw, 6))+_chunk(b'IEND', b''))


@lru_cache(maxsize=4)
def decode(data):
    """Return top-down RGBA8. Reject corrupt, truncated, animated, palette and interlaced input."""
    if len(data) > MAX_BYTES or not data.startswith(SIGNATURE):
        raise ValueError('PAPER_TEXTURE_PNG_FORMAT_OR_BUDGET')
    offset, header, ended, chunks, payload = 8, None, False, 0, bytearray()
    saw_idat, idat_ended, transparent_rgb = False, False, None
    while offset < len(data):
        if offset+12 > len(data) or chunks >= 1024:
            raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
        size = struct.unpack_from('>I', data, offset)[0]
        kind = data[offset+4:offset+8]
        if size > MAX_BYTES or offset+12+size > len(data):
            raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
        body = data[offset+8:offset+8+size]
        if zlib.crc32(kind+body) != struct.unpack_from('>I', data, offset+8+size)[0]:
            raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
        if chunks == 0 and kind != b'IHDR':
            raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
        if kind == b'IHDR':
            if header is not None or len(body) != 13:
                raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
            header = struct.unpack('>IIBBBBB', body)
            w, h, depth, color, compression, filtering, interlace = header
            if (not 0 < w <= 16384 or not 0 < h <= 16384 or w*h > MAX_PIXELS or depth != 8 or
                    color not in (2, 6) or compression or filtering or interlace):
                raise ValueError('PAPER_TEXTURE_PNG_REQUIRES_RGB_RGBA8_NONINTERLACED')
        elif kind == b'IDAT':
            if idat_ended:
                raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
            saw_idat = True
            payload.extend(body)
        elif kind == b'IEND':
            if body or not saw_idat:
                raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
            ended = True
        elif kind == b'tRNS':
            if saw_idat or transparent_rgb is not None or header[3] != 2 or len(body) != 6:
                raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
            transparent_rgb = struct.unpack('>HHH', body)
            if max(transparent_rgb) > 255:
                raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
        elif kind == b'PLTE':
            # A suggested palette in a true-colour PNG does not change its RGB samples.
            if saw_idat or not 0 < len(body) <= 768 or len(body) % 3:
                raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
        elif kind == b'acTL' or not kind[0] & 32:
            raise ValueError('PAPER_TEXTURE_PNG_UNSUPPORTED_CHUNK')
        if saw_idat and kind != b'IDAT':
            idat_ended = True
        offset += size+12
        chunks += 1
        if ended:
            break
    if not ended or offset != len(data):
        raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
    w, h, _depth, color, *_rest = header
    channels = 4 if color == 6 else 3
    stride, expected = w*channels, h*(w*channels+1)
    try:
        inflater = zlib.decompressobj()
        raw = inflater.decompress(bytes(payload), expected+1)
        if len(raw) != expected or not inflater.eof or inflater.unused_data or inflater.unconsumed_tail:
            raise ValueError('PAPER_TEXTURE_PNG_CORRUPT')
    except zlib.error as error:
        raise ValueError('PAPER_TEXTURE_PNG_CORRUPT') from error
    output, previous = bytearray(), bytearray(stride)
    for y in range(h):
        start = y*(stride+1)
        filter_kind = raw[start]
        row = bytearray(raw[start+1:start+1+stride])
        if filter_kind > 4:
            raise ValueError('PAPER_TEXTURE_PNG_FILTER')
        if filter_kind:
            for i in range(stride):
                a = row[i-channels] if i >= channels else 0
                b = previous[i]
                c = previous[i-channels] if i >= channels else 0
                if filter_kind == 1:
                    predictor = a
                elif filter_kind == 2:
                    predictor = b
                elif filter_kind == 3:
                    predictor = (a+b)//2
                else:
                    p = a+b-c
                    distances = (abs(p-a), abs(p-b), abs(p-c))
                    predictor = (a, b, c)[distances.index(min(distances))]
                row[i] = (row[i]+predictor) & 255
        if channels == 4:
            output.extend(row)
        else:
            for i in range(0, stride, 3):
                rgb = tuple(row[i:i+3])
                output.extend((*rgb, 0 if rgb == transparent_rgb else 255))
        previous = row
    return w, h, bytes(output)

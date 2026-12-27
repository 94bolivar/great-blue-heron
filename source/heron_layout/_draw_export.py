"""PDF and PNG bytes from one SVG sheet; nothing here writes a file."""

from __future__ import annotations

from hashlib import sha256
import json
import struct
from xml.etree import ElementTree
import zlib

from . import holds

_POINT = 25.4/72
# Peak raster memory of design/ARCHITECTURE.md section 4; a larger sheet is drawn in bands.
_BAND_BYTES = 128*10**6
_HASH = "svg-sha256:"


def digest(svg):
    return sha256(svg).hexdigest()


def metadata(svg):
    """The machine-readable facts a sheet carries about itself."""
    return json.loads(ElementTree.fromstring(svg).findtext("{http://www.w3.org/2000/svg}metadata"))


def pdf(svg):
    holds.require_clear()
    import pymupdf

    name, about = digest(svg), metadata(svg)
    size, stamp_mm = about["page_mm"], about["stamp_mm"]
    with pymupdf.open(stream=svg, filetype="svg") as source:
        document = pymupdf.open("pdf", source.convert_to_pdf())
    with document:
        page = document[0]
        if any(abs(points*_POINT-mm) > .01 for points, mm in zip((page.rect.width, page.rect.height), size)):
            raise RuntimeError(f"PDF page is {page.rect.width*_POINT:.3f} × {page.rect.height*_POINT:.3f} mm, not {size[0]} × {size[1]} mm")
        page.insert_text((stamp_mm[0]/_POINT, stamp_mm[1]/_POINT), name, fontname="helv", fontsize=stamp_mm[2]/_POINT)
        document.set_metadata({"title": "heron_layout sheet", "keywords": _HASH+name})
        # A random file ID would make two renders of one sheet differ.
        document.xref_set_key(-1, "ID", f"[<{name[:32]}><{name[:32]}>]")
        return document.tobytes(garbage=3, deflate=True, no_new_id=True)


def _chunk(kind, body):
    return struct.pack(">I", len(body))+kind+body+struct.pack(">I", zlib.crc32(kind+body))


def png(document, dpi):
    holds.require_clear()
    import pymupdf

    with pymupdf.open("pdf", document) as opened:
        page, keywords = opened[0], opened.metadata["keywords"]
        zoom = dpi/72
        width, height = (round(side*zoom) for side in (page.rect.width, page.rect.height))
        shapes = page.get_displaylist()
        packer, packed = zlib.compressobj(3), []
        band = max(1, _BAND_BYTES//(3*width))
        for top in range(0, height, band):
            clip = pymupdf.Rect(0, top/zoom, width/zoom, min(height, top+band)/zoom)
            raster = shapes.get_pixmap(matrix=pymupdf.Matrix(zoom, zoom), alpha=0, clip=clip)
            if (raster.width, raster.height, raster.n) != (width, min(height, top+band)-top, 3):
                raise RuntimeError(f"raster band is {raster.width} × {raster.height}, not {width} × {min(height, top+band)-top}")
            pixels = raster.samples_mv
            for row in range(raster.height):
                packed.append(packer.compress(b"\0"))
                packed.append(packer.compress(pixels[row*raster.stride:row*raster.stride+3*width]))
        packed.append(packer.flush())
    metre = round(dpi/.0254)
    return b"".join((
        b"\x89PNG\r\n\x1a\n", _chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)),
        _chunk(b"pHYs", struct.pack(">IIB", metre, metre, 1)), _chunk(b"tEXt", b"Source\0"+keywords.encode("latin-1")),
        _chunk(b"IDAT", b"".join(packed)), _chunk(b"IEND", b"")))

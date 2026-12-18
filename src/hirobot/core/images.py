"""Camera images as JPEG, for the MCP tools and the live monitor.

Pillow is imported only when an image is encoded; the ``mcp`` and ``live``
extras install it.
"""

from __future__ import annotations

import io
from typing import Tuple

import numpy as np


def encode_image(image: np.ndarray, max_side: int, quality: int) -> Tuple[bytes, Tuple[int, int]]:
    """JPEG bytes of an RGB (or grey) ``uint8`` image, shrunk so its longest side is at most
    ``max_side``; returns the bytes and the encoded ``(width, height)``.

    An RGBA image loses its alpha channel. Raises ``ValueError`` for another dtype
    or shape, ``ImportError`` without Pillow.
    """
    try:
        from PIL import Image
    except ImportError:
        raise ImportError("encoding a JPEG needs Pillow: pip install 'hirobot[live]' "
                          "(or 'hirobot[mcp]')") from None
    arr = np.asarray(image)
    if arr.dtype != np.uint8:
        raise ValueError(f"image dtype {arr.dtype} (expected uint8)")
    if arr.ndim == 3 and arr.shape[2] == 4:
        arr = arr[:, :, :3]
    if not (arr.ndim == 2 or (arr.ndim == 3 and arr.shape[2] in (1, 3))):
        raise ValueError(f"image shape {arr.shape} (expected HxW or HxWx3)")
    img = Image.fromarray(arr.squeeze(-1) if arr.ndim == 3 and arr.shape[2] == 1 else arr)
    scale = max_side / max(img.size)
    if scale < 1:
        img = img.resize((max(1, round(img.width * scale)), max(1, round(img.height * scale))),
                         Image.BILINEAR)
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=quality)
    return buf.getvalue(), img.size

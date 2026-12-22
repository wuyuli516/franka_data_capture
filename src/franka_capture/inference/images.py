"""Fixed-camera crop and OpenPI-compatible resize for replay requests."""

import numpy as np
from PIL import Image


def resize_with_pad(rgb: np.ndarray, height: int, width: int) -> np.ndarray:
    """Use the same Pillow bilinear resize, integer sizing and padding as OpenPI."""
    source_height, source_width, channels = rgb.shape
    if rgb.dtype != np.uint8 or channels != 3:
        raise ValueError("Expected an RGB uint8 image")
    if (source_height, source_width) == (height, width):
        return rgb
    scale = max(source_width / width, source_height / height)
    new_width, new_height = int(source_width / scale), int(source_height / scale)
    resized = Image.fromarray(rgb).resize((new_width, new_height), Image.BILINEAR)
    output = Image.new("RGB", (width, height))
    output.paste(resized, ((width - new_width) // 2, (height - new_height) // 2))
    return np.asarray(output)


def prepare_observation(observation: dict, metadata: dict) -> dict:
    """Crop only the fixed RGB view and prepare both views for the server."""
    height, width, channels = metadata["image_shape"]
    if (height, width, channels) != (224, 224, 3):
        raise ValueError("Unexpected model image size")
    fixed = observation["fixed_rgb"]
    if crop := metadata["fixed_camera_crop"]:
        left, top, right, bottom = crop
        source_height, source_width = fixed.shape[:2]
        if not (0 <= left < right <= source_width and 0 <= top < bottom <= source_height):
            raise ValueError("Fixed-camera crop is outside the recorded image")
        fixed = fixed[top:bottom, left:right]
    return {
        **observation,
        "fixed_rgb": resize_with_pad(fixed, height, width),
        "wrist_rgb": resize_with_pad(observation["wrist_rgb"], height, width),
    }

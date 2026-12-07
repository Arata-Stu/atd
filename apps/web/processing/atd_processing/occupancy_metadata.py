"""Read NVIDIA's unadjusted occupancy raster metadata using system PyYAML."""
import json
import math
from pathlib import Path
import struct
import sys

import yaml


def publish_metadata(folder, output):
    image = folder / 'occupancy_map_before_adjustment.png'
    config = image.with_suffix('.yaml')
    if any(path.is_symlink() or not path.is_file() for path in (image, config)):
        raise ValueError('地面合わせ前の Occupancy Grid PNG / YAML がありません')
    data = yaml.safe_load(config.read_bytes())
    if not isinstance(data, dict) or Path(str(data.get('image', ''))).name != image.name:
        raise ValueError('Occupancy Grid YAML の画像参照が不正です')
    origin, resolution = data.get('origin'), data.get('resolution')
    if (not isinstance(origin, list) or len(origin) != 3
            or any(type(value) not in (int, float) or not math.isfinite(value) for value in [*origin, resolution])
            or resolution <= 0):
        raise ValueError('Occupancy Grid YAML の原点・解像度が不正です')
    with image.open('rb') as stream:
        header = stream.read(24)
    if len(header) != 24 or header[:16] != b'\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR':
        raise ValueError('Occupancy Grid の PNG ヘッダーが不正です')
    width, height = struct.unpack('>II', header[16:24])
    if not width or not height:
        raise ValueError('Occupancy Grid の PNG に有効なサイズがありません')
    info = dict(frame='map', origin=origin, resolution=resolution, width=width, height=height)
    data['image'] = image.name
    (output / config.name).write_text(yaml.safe_dump(data))
    (output / 'overlay.json').write_text(json.dumps(info, allow_nan=False))


if __name__ == '__main__':
    publish_metadata(Path(sys.argv[1]), Path(sys.argv[2]))

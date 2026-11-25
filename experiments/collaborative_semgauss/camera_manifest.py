"""读取机身相机采集清单，并在移动后的采集目录中定位 RGB 帧。"""

import json
from pathlib import Path


def read_capture_views(directory):
    views = json.loads((directory / 'frames.json').read_text(encoding='utf-8'))
    for view in views:
        stored = Path(view['image'])
        local = directory / stored.name
        # 新清单只存文件名。旧清单可能含采集时的完整路径，优先读取同目录的副本。
        view['image'] = str(stored if not local.is_file() and stored.is_file() else local)
    return views

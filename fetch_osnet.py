"""Install Hailo's optional OSNet model next to the dashboard's YOLO HEFs.

Source and model information:
https://github.com/hailo-ai/hailo_model_zoo/blob/master/docs/public_models/HAILO8/HAILO8_person_re_id.rst
https://github.com/KaiyangZhou/deep-person-reid
"""
from hashlib import sha256
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.request import urlopen

URL = 'https://hailo-model-zoo.s3.eu-west-2.amazonaws.com/ModelZoo/Compiled/v2.20.0/hailo8/osnet_x1_0.hef'
SHA = '9fe5d3f2f40de16548aac0dfc568359dc76963d00f8c24d524fb52a0ddb95728'


def install():
    target = Path(__file__).resolve().parent / 'models' / 'osnet_x1_0.hef'
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        if sha256(target.read_bytes()).hexdigest() != SHA:
            raise RuntimeError('A different model already exists. Check the local file before replacing it.')
        return
    with urlopen(URL, timeout=30) as response:
        data = response.read(8 * 1024 * 1024)
    if sha256(data).hexdigest() != SHA:
        raise RuntimeError('OSNet model checksum mismatch')
    with NamedTemporaryFile(dir=target.parent, delete=False) as out:
        temp = Path(out.name)
        out.write(data)
    try:
        temp.chmod(0o644)
        temp.replace(target)
    finally:
        temp.unlink(missing_ok=True)


if __name__ == '__main__':
    install()

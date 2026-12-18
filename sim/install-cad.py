"""Install the optional private V4 asset from the authorized team ZIP or a mesh file."""
import argparse
from pathlib import Path
import hashlib
import os
import tempfile
import zipfile

SHA = '74a9b648bc3e4655885d0c766c550aec96d7a60dc28dda9f142705d0e398191c'
SIZE = 5269776
NAME = 'bob-v4.mesh'

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    source = parser.parse_args().source.expanduser()
    if source.is_dir():
        source = source / 'private' / NAME
    if source.suffix.lower() == '.zip':
        with zipfile.ZipFile(source) as z:
            items = [i for i in z.infolist() if i.filename.endswith('/private/'+NAME)]
            if len(items) != 1 or items[0].file_size != SIZE:
                raise SystemExit('Expected a Bob Lab update ZIP with one private mesh.')
            blob = z.read(items[0])
    else:
        if source.stat().st_size != SIZE:
            raise SystemExit('Unexpected V4 asset size.')
        blob = source.read_bytes()
    if hashlib.sha256(blob).hexdigest() != SHA:
        raise SystemExit('Incorrect V4 asset checksum. Existing installation unchanged.')
    folder = Path.home()/'.bob-lab'/'assets'
    target = folder / NAME
    if folder.is_symlink() or folder.parent.is_symlink() or target.is_symlink():
        raise SystemExit('Expected a private local folder, not a symlink.')
    if any((p/'.git').exists() for p in [folder,*folder.parents]):
        raise SystemExit('Keep the CAD directory outside source control.')
    folder.mkdir(parents=True,mode=0o700,exist_ok=True)
    if os.name == 'posix':
        folder.chmod(0o700)
    if target.exists():
        if target.read_bytes()!=blob:
            raise SystemExit('Different model already present. Preserve that copy before updating.')
        if os.name == 'posix':
            if target.stat().st_nlink != 1:
                raise SystemExit('Expected a private mesh with no other hard links.')
            target.chmod(0o600)
        print('Verified',target)
        return
    with tempfile.NamedTemporaryFile(dir=folder,delete=False) as f:
        f.write(blob)
    try:
        os.link(f.name,target)
    finally:
        Path(f.name).unlink(missing_ok=True)
    print('Installed',target,'— reload Bob Lab.')

if __name__=='__main__':
    main()

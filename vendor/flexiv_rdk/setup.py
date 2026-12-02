"""Install the pinned official prebuilt RDK extension into a Python 3.8 environment."""

from pathlib import Path
from shutil import copy2

from setuptools import Extension, setup
from setuptools.command.build_ext import build_ext


class CopyOfficialBinary(build_ext):
    def build_extension(self, ext):
        source = Path(__file__).parent / "lib_py/flexivrdk.cpython-38-x86_64-linux-gnu.so"
        target = Path(self.get_ext_fullpath(ext.name))
        target.parent.mkdir(parents=True, exist_ok=True)
        copy2(source, target)


setup(
    name="flexivrdk-official-v09",
    version="0.9.0",
    description="Official Flexiv RDK v0.9 binary, pinned for this project",
    python_requires=">=3.8,<3.9",
    ext_modules=[Extension("flexivrdk", sources=[])],
    cmdclass={"build_ext": CopyOfficialBinary},
    license_files=["LICENSE"],
)

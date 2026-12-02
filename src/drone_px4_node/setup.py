from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

d = generate_distutils_setup(
    packages=["drone_px4_node"],
    package_dir={"": "."},
)

setup(**d)

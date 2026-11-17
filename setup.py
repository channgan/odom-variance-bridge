from distutils.core import setup

from catkin_pkg.python_setup import generate_distutils_setup


setup(**generate_distutils_setup(
    packages=["odom_variance_bridge"],
    package_dir={"": "."},
    package_data={"odom_variance_bridge": ["calibration/mocap_horizontal_v*.csv",
                                          "calibration/mocap_vertical_v*.csv",
                                          "calibration/consistency_*_v*.csv"]},
))

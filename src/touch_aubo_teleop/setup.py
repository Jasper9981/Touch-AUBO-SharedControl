from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup
# 由 catkin 将 src 下的 Python 模块暴露到工作空间的运行环境。
setup(**generate_distutils_setup(packages=['touch_aubo_teleop'], package_dir={'': 'src'}))

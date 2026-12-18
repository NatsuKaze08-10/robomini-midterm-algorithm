from setuptools import find_packages, setup

package_name = "robomini_aim"

setup(
    name=package_name,
    version="1.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/aim.launch.py"]),
    ],
    install_requires=["setuptools", "numpy", "opencv-python"],
    zip_safe=True,
    maintainer="Jiabibei Algorithm Team",
    maintainer_email="team@example.com",
    description="Aim vision node for tianze-dev/robomini_sim",
    license="MIT",
    entry_points={
        "console_scripts": [
            "aim_node = robomini_aim.node:main",
            "camera_viewer = robomini_aim.viewer_node:main",
        ],
    },
)


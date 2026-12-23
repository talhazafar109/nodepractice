from glob import glob

from setuptools import setup

setup(
    name="aim_motion",
    version="0.1.0",
    packages=["aim_motion"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/aim_motion"]),
        ("share/aim_motion", ["package.xml"]),
        ("share/aim_motion/config", glob("config/*.yaml")),
        ("share/aim_motion/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Talha Zafar",
    maintainer_email="240992268+talhazafar109@users.noreply.github.com",
    description="AIM Motion node",
    license="MIT",
    entry_points={
        "console_scripts": [
            "motion_node = aim_motion.motion_node:main",
            "fake_robot = aim_motion.fake_robot:main",
            "analyze = aim_motion.analyze:main",
        ],
    },
)

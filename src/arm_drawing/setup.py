from glob import glob

from setuptools import setup

package_name = "arm_drawing"

setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BT5 Robotic Arm Team",
    maintainer_email="maintainer@example.com",
    description="Letter stroke generation and mock MoveIt drawing simulation.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "draw_text_preview = arm_drawing.preview:main",
            "draw_letter_sim = arm_drawing.draw_letter_sim:main",
        ],
    },
)

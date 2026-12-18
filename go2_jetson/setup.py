from glob import glob

from setuptools import setup

setup(
    name="go2_jetson",
    version="0.1.0",
    packages=["go2_jetson"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/go2_jetson"]),
        ("share/go2_jetson", ["package.xml"]),
        ("share/go2_jetson/launch", glob("launch/*.launch.py")),
        ("share/go2_jetson/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["gate = go2_jetson.gate_node:main",
                                       "dashboard_gate = go2_jetson.dashboard_gate:main",
                                       "task_stub = go2_jetson.task_stub:main",
                                       "task_goals = go2_jetson.task_goals:main",
                                       "zed_localization = go2_jetson.zed_localization:main",
                                       "depth_grid = go2_jetson.depth_grid:main",
                                       "explorer = go2_jetson.explorer:main",
                                       "scan_body_filter = go2_jetson.scan_body_filter:main"]},
)

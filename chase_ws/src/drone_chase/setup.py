from glob import glob
from setuptools import setup

setup(
    name="drone_chase", version="0.1.0", packages=["drone_chase"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/drone_chase"]),
                ("share/drone_chase", ["package.xml"]),
                ("share/drone_chase/launch", glob("launch/*.py")),
                ("share/drone_chase/worlds", glob("worlds/*.sdf")),
                ("share/drone_chase/config", glob("config/*"))],
    install_requires=["setuptools"], zip_safe=True,
    entry_points={"console_scripts": [
        "detector_node = drone_chase.detector_node:main",
        "chase_node = drone_chase.chase_node:main",
        "target_mover = drone_chase.target_mover:main",
        "test_core = drone_chase.core:selftest",
        "score = drone_chase.score:main",
        "replay_check = drone_chase.replay_check:main",
        "make_video = drone_chase.make_video:main",
    ]},
)

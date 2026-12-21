from glob import glob

from setuptools import find_packages, setup

package_name = "chansi_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CHANSI team",
    maintainer_email="noreply@example.com",
    description="CHANSI demo mission: FSM, simulated vitals, UV-C dose model, HUD, mecanum kinematics",
    license="Proprietary",
    entry_points={
        "console_scripts": [
            "mission = chansi_mission.mission:main",
            "vitals_sim = chansi_mission.vitals_sim:main",
            "uvc_dose = chansi_mission.uvc_dose:main",
            "hud = chansi_mission.hud:main",
            "mecanum_kinematics = chansi_mission.mecanum_kinematics:main",
        ],
    },
)

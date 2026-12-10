from glob import glob
from setuptools import setup

setup(
    name="aether_e02", version="0.1.0", packages=["aether_e02"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/aether_e02"]),
        ("share/aether_e02", ["package.xml"]),
        ("share/aether_e02/launch", glob("launch/*.py")),
        ("share/aether_e02/config", glob("config/*.yaml") + glob("config/*.json")),
    ],
    install_requires=["setuptools", "numpy"],
    entry_points={"console_scripts": [
        "navegacion = aether_e02.navegacion:main",
        "puente_io = aether_e02.puente_io:main",
        "supervisor_banco = aether_e02.supervisor_banco:main",
        "can_diagnostico = aether_e02.can_diagnostico:main",
        "aether_mirion = aether_e02.mirion_ros:main",
    ]},
)

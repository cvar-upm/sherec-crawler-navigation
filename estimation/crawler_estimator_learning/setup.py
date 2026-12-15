# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

from glob import glob

from setuptools import setup

package_name = "crawler_estimator_learning"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md", "LICENSE"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="CVAR-UPM",
    maintainer_email="gi.cvar@upm.es",
    author="Guanliang Li",
    author_email="guanliang.li@externos.upm.es",
    description="Offline learning of delay models: dataset export from simulated runs, analysis and training.",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "export_dataset = crawler_estimator_learning.export_dataset:main",
            "analyze_dataset = crawler_estimator_learning.analyze_dataset:main",
            "train_delay_model = crawler_estimator_learning.train_delay_model:main",
            "physics_ratios = crawler_estimator_learning.physics_ratios:main",
            "make_physics_cases = crawler_estimator_learning.make_physics_cases:main",
        ],
    },
)

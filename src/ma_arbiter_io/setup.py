from setuptools import setup

package_name = "ma_arbiter_io"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/io.yaml"]),
        ("share/" + package_name + "/launch", ["launch/arbiter.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="maintainer",
    maintainer_email="maintainer@example.com",
    description="Parallel multi-language listening with degraded-mode announcements",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "multi_lang_listener = ma_arbiter_io.multi_lang_listener:main",
            "degrade_announcer = ma_arbiter_io.degrade_announcer:main",
            "haptic_driver = ma_arbiter_io.haptic_driver:main",
        ],
    },
)

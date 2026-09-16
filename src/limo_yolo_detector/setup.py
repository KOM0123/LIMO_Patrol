from setuptools import setup

package_name = "limo_yolo_detector"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    scripts=["scripts/yolo_detector"],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="wego",
    maintainer_email="wego@example.com",
    description="YOLO11n TensorRT detector for the LIMO Orbbec camera.",
    license="Apache-2.0",
)

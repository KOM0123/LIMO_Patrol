from pathlib import Path

from setuptools import find_packages, setup


PACKAGE_NAME = "unity_ui"
ROOT = Path(__file__).resolve().parent


def dashboard_data_files():
    excluded_roots = {
        ".git",
        "__pycache__",
        "blackbox",
        "data",
        "logs",
        "resource",
        "test",
        "unity_ui",
    }
    excluded_files = {"package.xml", "setup.cfg", "setup.py"}
    grouped = {}
    for path in ROOT.rglob("*"):
        relative = path.relative_to(ROOT)
        if (
            not path.is_file()
            or relative.parts[0] in excluded_roots
            or path.name in excluded_files
            or relative.as_posix() == "config/credentials.json"
            or path.name.endswith("initial-login.txt")
        ):
            continue
        destination = str(Path("share") / PACKAGE_NAME / "dashboard" / relative.parent)
        grouped.setdefault(destination, []).append(str(relative))
    return sorted(grouped.items())


setup(
    name=PACKAGE_NAME,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/unity_ui"]),
        ("share/unity_ui", ["package.xml"]),
        ("share/unity_ui/config", ["config/ui_contract.yaml"]),
    ]
    + dashboard_data_files(),
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Team Unity",
    maintainer_email="team-unity@example.com",
    description="Web operator UI and ROS2 bridge for the Team Unity LIMO patrol robot.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "unity_ui = unity_ui.main:main",
        ],
    },
)

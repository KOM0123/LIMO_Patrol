"""후면 화면 코드와 정적 자산만 설치한다."""

from pathlib import Path
from setuptools import setup

assets = [
    ("share/ament_index/resource_index/packages", ["resource/unity_display_ui"]),
    ("share/unity_display_ui", ["package.xml"]),
    ("share/unity_display_ui/dashboard", ["server.py"]),
]
for path in sorted(Path("web").rglob("*")):
    if path.is_file() and not any(part.startswith(".") for part in path.parts):
        assets.append(("share/unity_display_ui/dashboard/" + str(path.parent), [str(path)]))
setup(
    name="unity_display_ui",
    version="0.1.0",
    packages=["unity_display_ui"],
    data_files=assets,
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Team Unity",
    maintainer_email="team-unity@example.invalid",
    description="Authenticated rear display and ROS status bridge.",
    license="TODO",
    entry_points={"console_scripts": ["unity_display_ui = unity_display_ui.main:main"]},
)

from setuptools import find_packages, setup

package_name = "fac_arena_core"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    package_data={package_name: ["schema/*.schema.json", "data/*.yaml"]},
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="FacArena maintainers",
    maintainer_email="todo@example.com",
    description="FacArena scenario/robot schema, loader, description resolver and compiler (system Python, no Isaac imports)",
    license="TODO",
    entry_points={"console_scripts": ["fac-arena = fac_arena_core.cli:main"]},
)

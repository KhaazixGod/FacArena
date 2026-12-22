from setuptools import find_packages, setup

package_name = "fac_arena_sim"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="FacArena maintainers",
    maintainer_email="todo@example.com",
    description="FacArena Isaac Sim runner: world builder, robot importer, ROS 2 graphs (runs under the Isaac Sim Python)",
    license="TODO",
    entry_points={"console_scripts": []},
)

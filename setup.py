from setuptools import setup, find_packages

setup(
    name="frenet_optimization_velocity",
    version="0.1.0",
    packages=find_packages(where="src"),
    package_dir={"": "src"},
    install_requires=[
        "numpy",  # Agrega aquí las dependencias necesarias
        "casadi",
        "acados_template",
    ],
    entry_points={
        "console_scripts": [
            # Scripts ejecutables si los tienes
        ],
    },
)
from setuptools import setup, Extension
from Cython.Build import cythonize
from setuptools.command.build_ext import build_ext as _build_ext
import os
import subprocess
import sys

class BuildRvo2Ext(_build_ext):
    def run(self):
        # Chemin absolu vers le dossier build/RVO2
        build_dir = os.path.abspath('build/RVO2')

        # Crée le dossier build/RVO2 s'il n'existe pas
        if not os.path.exists(build_dir):
            os.makedirs(build_dir)

        # Compile RVO2 avec CMake
        try:
            subprocess.check_call(['cmake', '../..', '-DCMAKE_CXX_FLAGS=-fPIC'], cwd=build_dir)
            subprocess.check_call(['cmake', '--build', '.'], cwd=build_dir)
        except subprocess.CalledProcessError as e:
            print(f"Erreur lors de la compilation de RVO2 : {e}")
            sys.exit(1)

        # Exécute la compilation du module Python
        _build_ext.run(self)

extensions = [
    Extension(
        name='rvo2',
        sources=['src/rvo2.pyx'],  
        include_dirs=['src', 'build/RVO2/src'],
        libraries=['RVO'],
        library_dirs=['build/RVO2/src'],
        extra_compile_args=['-fPIC'],
        language='c++',
    ),
    # Extension(
    #     name='pyrvo2.avocado', 
    #     sources=['src/avocado.pyx'],  
    #     include_dirs=['src', 'build/RVO2/src'],
    #     libraries=['RVO'],
    #     library_dirs=['build/RVO2/src'],
    #     extra_compile_args=['-fPIC'],
    #     language='c++',
    # )
]

setup(
    name="pyrvo2",
    version="0.1.0",
    ext_modules=cythonize(extensions),
    cmdclass={'build_ext': BuildRvo2Ext},
    packages=['pyrvo2'],
    zip_safe=False,
)

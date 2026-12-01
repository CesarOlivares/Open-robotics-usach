# Copyright 2026 Cesar Olivares Lavalovich
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Lectura de los archivos de hexapod_description.

Las pruebas, los scripts y el análisis necesitan el mismo URDF y las mismas
medidas que usa la simulación; aquí está la única forma de cargarlos.
"""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro

ROBOT_FILE = 'hexapod.xacro'


def urdf_path(file_name):
    """Ruta instalada de un archivo de la carpeta urdf/ de hexapod_description."""
    return os.path.join(get_package_share_directory('hexapod_description'), 'urdf', file_name)


def load_urdf(file_name=ROBOT_FILE, mappings=None):
    """URDF en texto, ya procesado por xacro."""
    return xacro.process_file(urdf_path(file_name), mappings=mappings).toxml()


def load_params():
    """Medidas numéricas de hexapod_params.xacro: dict nombre → valor."""
    params = {}
    for prop in ET.parse(urdf_path('hexapod_params.xacro')).getroot():
        try:
            params[prop.get('name')] = float(prop.get('value'))
        except (TypeError, ValueError):
            pass   # propiedades que no son números (p. ej. expresiones ${...})
    return params

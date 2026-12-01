#!/usr/bin/env python3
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
"""Funciones que comparten los scripts de medición y de prueba."""

import math

ALTURA_DE_PIE_MIN = 0.095   # [m] sobre esto el robot ya terminó de pararse


def stamp(msg):
    """Tiempo del encabezado de un mensaje, en segundos."""
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def wrap_angle(a):
    """Ángulo llevado a (−π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    """Guiñada (giro en torno a z) de un cuaternión, en rad."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def in_body(dx, dy, yaw):
    """Desplazamiento (dx, dy) del mundo expresado en el marco del cuerpo."""
    return (math.cos(yaw) * dx + math.sin(yaw) * dy,
            -math.sin(yaw) * dx + math.cos(yaw) * dy)


class YawAccumulator:
    """
    Giro acumulado a partir de la guiñada de la odometría.

    La guiñada salta de +π a −π al dar media vuelta; sumando solo la
    diferencia entre mensajes, el giro total sigue creciendo sin saltos.
    """

    def __init__(self):
        """Parte en 0 y sin lectura previa."""
        self.total = 0.0
        self._last = None

    def update(self, yaw):
        """Suma la nueva lectura y devuelve el giro acumulado [rad]."""
        if self._last is not None:
            self.total += wrap_angle(yaw - self._last)
        self._last = yaw
        return self.total

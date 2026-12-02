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
Genera Presentacion_KR4.pptx sobre la plantilla USACH 16:9.

Uso (requiere python-pptx):
    python3 generar_pptx.py plantilla.pptx Presentacion_KR4.pptx

La plantilla trae dos diapositivas: la portada (fondo verde con el logo,
puesto en la propia diapositiva) y una de contenido (logo arriba a la
izquierda y el skyline abajo, puestos en el patrón). El texto se ubica
fuera de esas zonas: el título a la derecha del logo y el cuerpo entre
1,9 y 6,6 pulgadas de alto.
"""

import copy
import os
import sys

from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.opc.constants import RELATIONSHIP_TYPE as RT
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt
from lxml import etree

IMG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'img')

# Colores de la plantilla USACH
TEAL = RGBColor(0x00, 0xA4, 0x99)
DTEAL = RGBColor(0x00, 0x6E, 0x66)
ORANGE = RGBColor(0xE8, 0x77, 0x22)
TEXT = RGBColor(0x26, 0x32, 0x38)
GRAY = RGBColor(0x5F, 0x6B, 0x70)
TINT = RGBColor(0xE6, 0xF5, 0xF3)
LIGHT = RGBColor(0xF3, 0xF5, 0xF6)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
LINE = RGBColor(0xC9, 0xD3, 0xD6)

FONT = 'Calibri'
MONO = 'Courier New'


# ---------------------------------------------------------------- utilidades
def _run_style(run, size, color, bold=False, italic=False, font=FONT):
    run.font.size = Pt(size)
    run.font.color.rgb = color
    run.font.bold = bold
    run.font.italic = italic
    run.font.name = font


def _bullet(paragraph, level=0):
    ppr = paragraph._p.get_or_add_pPr()
    ppr.set('marL', str(int(Inches(0.28 + 0.28 * level))))
    ppr.set('indent', str(int(-Inches(0.22))))
    for tag in ('a:buNone', 'a:buChar', 'a:buFont'):
        for el in ppr.findall(qn(tag)):
            ppr.remove(el)
    bufont = etree.SubElement(ppr, qn('a:buFont'))
    bufont.set('typeface', 'Arial')
    buchar = etree.SubElement(ppr, qn('a:buChar'))
    buchar.set('char', '•')


def text(slide, x, y, w, h, paragraphs, size=16, color=TEXT, align=PP_ALIGN.LEFT,
         anchor=MSO_ANCHOR.TOP, space_after=6, name=None):
    """Cuadro de texto. Cada párrafo es un str o una lista de (texto, opciones).

    Opciones por párrafo: dict con 'bullet', 'size', 'color', 'bold', 'align'.
    """
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    if name:
        box.name = name
    tf = box.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = anchor
    tf.margin_left = tf.margin_right = Inches(0.05)
    tf.margin_top = tf.margin_bottom = Inches(0.03)
    first = True
    for par in paragraphs:
        opts = {}
        if isinstance(par, tuple) and isinstance(par[-1], dict):
            par, opts = par[0], par[1]
        runs = par if isinstance(par, list) else [(par, {})]
        p = tf.paragraphs[0] if first else tf.add_paragraph()
        first = False
        p.alignment = opts.get('align', align)
        p.space_after = Pt(opts.get('space_after', space_after))
        if opts.get('bullet'):
            _bullet(p, opts.get('level', 0))
        for item in runs:
            t, ro = (item, {}) if isinstance(item, str) else item
            r = p.add_run()
            r.text = t
            _run_style(r, ro.get('size', opts.get('size', size)),
                       ro.get('color', opts.get('color', color)),
                       ro.get('bold', opts.get('bold', False)),
                       ro.get('italic', False), ro.get('font', FONT))
    return box


def box(slide, x, y, w, h, label, fill=TINT, line=TEAL, color=TEXT, size=15,
        bold=True, shape=MSO_SHAPE.ROUNDED_RECTANGLE, sub=None, font=FONT):
    """Caja de diagrama con texto centrado (y una segunda línea opcional)."""
    shp = slide.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        shp.adjustments[0] = 0.12
    shp.fill.solid()
    shp.fill.fore_color.rgb = fill
    if line is None:
        shp.line.fill.background()
    else:
        shp.line.color.rgb = line
        shp.line.width = Pt(1.25)
    shp.shadow.inherit = False
    tf = shp.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    tf.margin_left = tf.margin_right = Inches(0.06)
    tf.margin_top = tf.margin_bottom = Inches(0.02)
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = label
    _run_style(r, size, color, bold, font=font)
    if sub:
        p2 = tf.add_paragraph()
        p2.alignment = PP_ALIGN.CENTER
        r2 = p2.add_run()
        r2.text = sub
        _run_style(r2, size - 3, color if fill != TINT else GRAY)
    return shp


def arrow(slide, x1, y1, x2, y2, color=GRAY, dashed=False, head=True):
    con = slide.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x1), Inches(y1),
                                     Inches(x2), Inches(y2))
    con.line.color.rgb = color
    con.line.width = Pt(1.75)
    ln = con.line._get_or_add_ln()
    if dashed:
        dash = etree.SubElement(ln, qn('a:prstDash'))
        dash.set('val', 'dash')
    if head:
        tail = etree.SubElement(ln, qn('a:tailEnd'))
        tail.set('type', 'triangle')
        tail.set('w', 'med')
        tail.set('len', 'med')
    return con


def picture(slide, filename, x, y, w, h):
    """Imagen ajustada dentro de la caja (x, y, w, h), centrada, sin deformar."""
    from PIL import Image
    path = os.path.join(IMG, filename)
    iw, ih = Image.open(path).size
    scale = min(w / iw, h / ih)
    pw, ph = iw * scale, ih * scale
    px, py = x + (w - pw) / 2, y + (h - ph) / 2
    pic = slide.shapes.add_picture(path, Inches(px), Inches(py), Inches(pw), Inches(ph))
    pic.line.color.rgb = LINE
    pic.line.width = Pt(0.75)
    return px, py, pw, ph


def table(slide, x, y, w, rows, widths, size=14, row_h=0.42, header_size=None,
          mono_cols=(), center_cols=(), header_h=None):
    """Tabla con encabezado verde y filas alternadas."""
    n, m = len(rows), len(rows[0])
    shp = slide.shapes.add_table(n, m, Inches(x), Inches(y), Inches(w), Inches(row_h * n))
    tbl = shp.table
    tbl.first_row = True
    tbl.horz_banding = False
    total = sum(widths)
    for j, cw in enumerate(widths):
        tbl.columns[j].width = Inches(w * cw / total)
    for i in range(n):
        tbl.rows[i].height = Inches(header_h if (i == 0 and header_h) else row_h)
        for j in range(m):
            cell = tbl.cell(i, j)
            cell.margin_left = cell.margin_right = Inches(0.08)
            cell.margin_top = cell.margin_bottom = Inches(0.04)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
            cell.fill.solid()
            if i == 0:
                cell.fill.fore_color.rgb = DTEAL
            else:
                cell.fill.fore_color.rgb = LIGHT if i % 2 == 0 else WHITE
            value = rows[i][j]
            color = WHITE if i == 0 else TEXT
            bold = i == 0
            if isinstance(value, tuple):
                value, extra = value
                color = extra.get('color', color)
                bold = extra.get('bold', bold)
            tf = cell.text_frame
            tf.word_wrap = True
            p = tf.paragraphs[0]
            p.alignment = PP_ALIGN.CENTER if j in center_cols else PP_ALIGN.LEFT
            r = p.add_run()
            r.text = value
            font = MONO if (j in mono_cols and i > 0) else FONT
            sz = (header_size or size) if i == 0 else size
            _run_style(r, sz - (1 if font == MONO else 0), color, bold, font=font)
    return shp


def stat(slide, x, y, w, h, value, label, fill=TINT, color=DTEAL):
    shp = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y),
                                 Inches(w), Inches(h))
    shp.adjustments[0] = 0.08
    shp.fill.solid()
    shp.fill.fore_color.rgb = fill
    shp.line.fill.background()
    shp.shadow.inherit = False
    text(slide, x, y + 0.12, w, h * 0.55, [value], size=32, color=color,
         align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
    slide.shapes[-1].text_frame.paragraphs[0].runs[0].font.bold = True
    text(slide, x + 0.1, y + h * 0.6, w - 0.2, h * 0.36, [label], size=14, color=GRAY,
         align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.TOP)


def number_badge(slide, x, y, n, d=0.48):
    shp = slide.shapes.add_shape(MSO_SHAPE.OVAL, Inches(x), Inches(y), Inches(d), Inches(d))
    shp.fill.solid()
    shp.fill.fore_color.rgb = TEAL
    shp.line.fill.background()
    shp.shadow.inherit = False
    tf = shp.text_frame
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = str(n)
    _run_style(r, 16, WHITE, True)


def caption(slide, x, y, w, words):
    text(slide, x, y, w, 0.5, [words], size=12, color=GRAY)


# ---------------------------------------------------------------- diapositivas
class Deck:
    def __init__(self, template):
        self.prs = Presentation(template)
        self.cover = self.prs.slides[0]
        self.content_layout = self.prs.slides[1].slide_layout.slide_master.slide_layouts[6]
        self.count = 0

    def content(self, title, message=None):
        """Diapositiva de contenido: título junto al logo y mensaje bajo él."""
        slide = self.prs.slides.add_slide(self.content_layout)
        for ph in list(slide.placeholders):
            ph._element.getparent().remove(ph._element)
        self.count += 1
        text(slide, 1.65, 0.38, 11.0, 0.85, [title], size=30, color=DTEAL,
             anchor=MSO_ANCHOR.MIDDLE, name='Título')
        for p in slide.shapes[-1].text_frame.paragraphs:
            for r in p.runs:
                r.font.bold = True
        if message:
            text(slide, 0.6, 1.32, 12.1, 0.5, [message], size=18, color=TEXT,
                 anchor=MSO_ANCHOR.MIDDLE, name='Mensaje')
        # Número de diapositiva (la de contenido de la plantilla se borra al final)
        text(slide, 12.2, 0.2, 0.8, 0.35, [str(len(self.prs.slides) - 1)], size=12,
             color=GRAY, align=PP_ALIGN.RIGHT)
        return slide

    def cover_like(self):
        """Copia de la portada (fondo verde con el logo) para el cierre."""
        slide = self.prs.slides.add_slide(self.cover.slide_layout)
        for ph in list(slide.placeholders):
            ph._element.getparent().remove(ph._element)
        bg = copy.deepcopy(self.cover._element.cSld.find(qn('p:bg')))
        image_part = self.cover.part.related_part(
            bg.find('.//' + qn('a:blip')).get(qn('r:embed')))
        rid = slide.part.relate_to(image_part, RT.IMAGE)
        bg.find('.//' + qn('a:blip')).set(qn('r:embed'), rid)
        slide._element.cSld.insert(0, bg)
        return slide

    def drop_template_content_slide(self):
        sld_ids = self.prs.slides._sldIdLst
        target = sld_ids[1]
        self.prs.part.drop_rel(target.get(qn('r:id')))
        sld_ids.remove(target)


def build(template, output):
    d = Deck(template)

    # 1. Portada ------------------------------------------------------------
    s = d.cover
    text(s, 1.0, 3.95, 11.33, 0.8,
         ['Simulación del brazo industrial KUKA KR 4 R600 en ROS 2'],
         size=34, color=WHITE, align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
    s.shapes[-1].text_frame.paragraphs[0].runs[0].font.bold = True
    text(s, 1.0, 4.75, 11.33, 0.5,
         ['Modelo, simulación en Gazebo, control PID por esfuerzo y teleoperación con micro-ROS'],
         size=20, color=WHITE, align=PP_ALIGN.CENTER)
    text(s, 1.0, 5.45, 11.33, 0.9,
         [[('Cesar Olivares Lavalovich', {'bold': True}), ('  ·  Profesor: José Pascal', {})],
          'Open Robotics  ·  Evaluación 1  ·  Diciembre de 2026'],
         size=16, color=WHITE, align=PP_ALIGN.CENTER, space_after=4)

    # 2. Objetivo y alcance --------------------------------------------------
    s = d.content('Objetivo y alcance',
                  'Simular un brazo industrial real, montado sobre su plataforma, y controlarlo desde ROS 2')
    items = [
        ('Modelo', 'URDF oficial de KUKA, más pedestal, pinza y sensores propios'),
        ('Simulación', 'Gazebo con cámara RGB e IMU; RViz para visualizar'),
        ('Control', 'ros2_control con un PID por esfuerzo en los seis ejes'),
        ('Teleoperación', 'Teclado, y joystick en una ESP32 conectada por micro-ROS'),
    ]
    for k, (head, desc) in enumerate(items):
        y = 2.05 + k * 1.1
        number_badge(s, 0.65, y + 0.05, k + 1)
        text(s, 1.3, y - 0.02, 5.6, 1.0,
             [(head, {'bold': True, 'size': 18, 'color': DTEAL, 'space_after': 2}), desc],
             size=16)
    px, py, pw, ph = picture(s, 'modelo_home.png', 7.3, 1.95, 5.4, 4.15)
    caption(s, px, py + ph + 0.05, pw, 'El KR 4 R600 en la pose HOME de KUKA, sobre su pedestal.')

    # 3. Requisitos ----------------------------------------------------------
    s = d.content('Requisitos de la pauta',
                  'Seis de los siete requisitos están comprobados; falta la prueba con la ESP32 real')
    ok = ('Cumplido', {'color': DTEAL, 'bold': True})
    rows = [
        ['Requisito', 'Cómo se cumple', 'Estado'],
        ['Robot articulado en URDF/xacro', '6 ejes de KUKA, pedestal y pinza', ok],
        ['Visualización en RViz', 'RobotModel, TF y joint_state_publisher', ok],
        ['Modelo en Gazebo con dos sensores', 'Cámara RGB e IMU', ok],
        ['ros2_control y teclado', 'pid_controller y keyboard_teleop', ok],
        ['Control con micro-ROS', 'ESP32 con joystick para A1 y A2',
         ('Falta la prueba con la placa', {'color': ORANGE, 'bold': True})],
        ['Todo desde un launch', 'bringup_launch.py', ok],
        ['Entrega reproducible', 'Prueba en un PC limpio con Docker', ok],
    ]
    table(s, 0.6, 2.0, 12.1, rows, [4.2, 4.6, 3.3], size=16, row_h=0.52)

    # 4. El robot ------------------------------------------------------------
    s = d.content('El robot: KUKA KR 4 R600',
                  'Un robot de seis ejes para cargas pequeñas; el modelo respeta la hoja de datos')
    stats = [('601 mm', 'alcance máximo'), ('3 kg', 'carga nominal'),
             ('± 0,015 mm', 'repetibilidad'), ('≈ 27 kg', 'masa del brazo')]
    for k, (v, lab) in enumerate(stats):
        stat(s, 0.6 + k * 3.1, 2.0, 2.8, 1.45, v, lab)
    rows = [['Eje', 'A1', 'A2', 'A3', 'A4', 'A5', 'A6'],
            ['Rango', '± 170°', '−195° / +40°', '−115° / +150°', '± 185°', '± 120°', '± 350°']]
    table(s, 0.6, 3.8, 12.1, rows, [1.4, 1.6, 2.1, 2.1, 1.6, 1.6, 1.6], size=16, row_h=0.5,
          center_cols=(1, 2, 3, 4, 5, 6))
    text(s, 0.6, 5.0, 12.1, 1.4,
         [('Pruebas automáticas comparan el modelo con la hoja de datos:', {'bold': True}),
          ('Los seis rangos coinciden y el alcance es de 601 mm.', {'bullet': True}),
          ('En HOME (A2 = −90°, A3 = +90°) la herramienta queda en (385; 0; 640) mm.',
           {'bullet': True})],
         size=16, space_after=4)

    # 5. Organización --------------------------------------------------------
    s = d.content('Organización del software',
                  'Tres paquetes de ROS 2 en Python, separados como en el workspace del curso')
    pkgs = [('kr4_description', 'El modelo',
             ['URDF/xacro del robot', 'Mallas 3D de KUKA', 'Visualización en RViz']),
            ('kr4_control', 'El control',
             ['controllers.yaml: el PID', 'arm_commander', 'keyboard_teleop']),
            ('kr4_bringup', 'El arranque',
             ['Launch de Gazebo y RViz', 'Mundo y bridge de sensores', 'Agente de micro-ROS'])]
    for k, (name, role, lines) in enumerate(pkgs):
        x = 0.6 + k * 4.1
        box(s, x, 2.0, 3.8, 0.85, name, fill=DTEAL, line=None, color=WHITE, size=18,
            font=MONO)
        card = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(x), Inches(2.85), Inches(3.8),
                                  Inches(1.9))
        card.fill.solid()
        card.fill.fore_color.rgb = TINT
        card.line.fill.background()
        card.shadow.inherit = False
        text(s, x + 0.2, 3.0, 3.4, 1.7,
             [(role, {'bold': True, 'size': 18, 'color': DTEAL})] +
             [(ln, {'bullet': True}) for ln in lines], size=16, space_after=5)
    text(s, 0.6, 5.1, 12.1, 1.1,
         [[('firmware/kr4_joystick', {'font': MONO, 'bold': True}),
           ('  programa de la ESP32 (Arduino y micro-ROS).', {})],
          'De KUKA se usan solo el URDF y las mallas, sin modificar (licencia Apache-2.0).'],
         size=16, space_after=4)

    # 6. Modelo --------------------------------------------------------------
    s = d.content('Modelo del robot',
                  'El URDF de KUKA queda intacto; lo que le falta se agrega en archivos propios')
    rows = [['Archivo', 'Contenido'],
            ['kr4_r600.xacro', 'Brazo de KUKA, sin editar'],
            ['pedestal.xacro', 'Placa, columna y controlador KR C5 micro'],
            ['gripper.xacro', 'Pinza de dos dedos (0 a 30 mm)'],
            ['sensors.xacro', 'Cámara RGB e IMU'],
            ['ros2_control.xacro', 'Interfaces de control de cada eje'],
            ['robot.xacro', 'Une todo en un solo árbol']]
    table(s, 0.6, 2.0, 6.7, rows, [2.6, 4.1], size=15, row_h=0.46, mono_cols=(0,))
    text(s, 0.6, 5.4, 6.7, 1.1,
         ['La base del brazo queda a 585 mm del piso. Todo cuelga de un único link '
          'world, de modo que Gazebo ve un robot fijo al suelo.'], size=16)
    px, py, pw, ph = picture(s, 'modelo_pedestal.png', 7.6, 2.0, 5.1, 3.9)
    caption(s, px, py + ph + 0.05, pw, 'Pedestal y controlador, vistos desde atrás.')

    # 7. Arquitectura --------------------------------------------------------
    s = d.content('Arquitectura del sistema',
                  'Un comando viaja de la tecla al torque y vuelve como medición')
    box(s, 0.6, 2.05, 2.6, 0.8, 'keyboard_teleop', font=MONO, size=14)
    box(s, 0.6, 3.05, 2.6, 0.8, 'ESP32 + joystick', sub='vía micro-ROS', size=15)
    box(s, 3.9, 2.55, 2.5, 0.8, 'arm_commander', fill=ORANGE, line=None, color=WHITE,
        font=MONO, size=14)
    box(s, 7.0, 2.55, 2.5, 0.8, 'pid_controller', fill=DTEAL, line=None, color=WHITE,
        font=MONO, size=14)
    box(s, 10.1, 2.4, 2.6, 1.1, 'Gazebo', sub='física, cámara e IMU', fill=DTEAL, line=None,
        color=WHITE, size=17)
    arrow(s, 3.2, 2.45, 3.9, 2.85)
    arrow(s, 3.2, 3.45, 3.9, 3.05)
    arrow(s, 6.4, 2.95, 7.0, 2.95)
    arrow(s, 9.5, 2.95, 10.1, 2.95)
    text(s, 6.05, 2.05, 1.3, 0.45, ['referencia'], size=13, color=GRAY, align=PP_ALIGN.CENTER)
    text(s, 9.3, 2.05, 1.0, 0.45, ['torque'], size=13, color=GRAY, align=PP_ALIGN.CENTER)
    box(s, 10.1, 4.35, 2.6, 0.85, 'joint_state_broadcaster', font=MONO, size=12)
    box(s, 7.0, 4.35, 2.5, 0.85, 'robot_state_publisher', font=MONO, size=12)
    box(s, 3.9, 4.35, 2.5, 0.85, 'RViz', size=17)
    arrow(s, 11.4, 3.5, 11.4, 4.35)
    arrow(s, 10.1, 4.78, 9.5, 4.78)
    arrow(s, 7.0, 4.78, 6.4, 4.78)
    text(s, 11.5, 3.7, 1.4, 0.45, ['ángulos'], size=13, color=GRAY)
    text(s, 9.3, 5.25, 1.1, 0.4, ['/joint_states'], size=12, color=GRAY, align=PP_ALIGN.CENTER)
    text(s, 6.2, 5.25, 1.0, 0.4, ['/tf'], size=12, color=GRAY, align=PP_ALIGN.CENTER)
    text(s, 0.6, 5.85, 12.1, 0.7,
         [[('arm_commander', {'font': MONO}), (' publica la referencia a 50 Hz; ', {}),
           ('pid_controller', {'font': MONO}),
           (' calcula el torque a 1 kHz dentro de Gazebo. Los sensores salen por ', {}),
           ('ros_gz_bridge', {'font': MONO}), ('.', {})]], size=15)

    # 8. Gazebo y sensores ---------------------------------------------------
    s = d.content('Simulación en Gazebo y sensores',
                  'La cámara de la muñeca ve lo que toma la pinza; la IMU mide el movimiento de la herramienta')
    px, py, pw, ph = picture(s, 'camara_sobre_rojo.png', 0.6, 2.0, 5.4, 4.05)
    caption(s, px, py + ph + 0.05, pw, 'Imagen de /kr4/camera/image: dedos arriba, cubo rojo entre ellos.')
    rows = [['Sensor', 'Configurado', 'Medido'],
            ['Cámara RGB', '640 × 480 px, 15 Hz', '14,5 Hz'],
            ['IMU', '100 Hz', '98,3 Hz']]
    table(s, 6.5, 2.0, 6.2, rows, [2.0, 2.6, 1.6], size=16, row_h=0.5)
    text(s, 6.5, 3.85, 6.2, 2.6,
         [('Mundo: suelo, mesa y tres objetos (cubo rojo, cubo verde y cilindro azul).',
           {'bullet': True}),
          ('Gazebo no resuelve package://: el launch agrega la carpeta de las mallas a '
           'GZ_SIM_RESOURCE_PATH.', {'bullet': True}),
          ('ros_gz_bridge pasa a ROS 2 la imagen, la IMU y el reloj de la simulación.',
           {'bullet': True})], size=16, space_after=8)

    # 9. ros2_control y PID --------------------------------------------------
    s = d.content('Control con ros2_control',
                  'Cada eje recibe un torque calculado por un PID; la pinza sigue en control de posición')
    box(s, 0.6, 2.15, 2.3, 0.85, 'Referencia', sub='arm_commander', size=15)
    circ = box(s, 3.4, 2.27, 0.6, 0.6, '−', shape=MSO_SHAPE.OVAL, fill=WHITE, size=18)
    box(s, 4.6, 2.15, 2.3, 0.85, 'PID', sub='u = p·e + i·∫e + d·ė', fill=DTEAL, line=None,
        color=WHITE, size=18)
    box(s, 7.5, 2.15, 2.3, 0.85, 'Saturación', sub='torque máximo del URDF', size=15)
    box(s, 10.4, 2.15, 2.3, 0.85, 'Articulación', sub='Gazebo aplica el torque', size=15)
    arrow(s, 2.9, 2.57, 3.4, 2.57)
    arrow(s, 4.0, 2.57, 4.6, 2.57)
    arrow(s, 6.9, 2.57, 7.5, 2.57)
    arrow(s, 9.8, 2.57, 10.4, 2.57)
    arrow(s, 11.55, 3.0, 11.55, 3.55, head=False)
    arrow(s, 11.55, 3.55, 3.7, 3.55, head=False)
    arrow(s, 3.7, 3.55, 3.7, 2.87)
    text(s, 4.0, 2.05, 0.6, 0.35, ['e'], size=14, color=GRAY, align=PP_ALIGN.CENTER)
    text(s, 5.8, 3.58, 4.0, 0.4, ['ángulo medido [rad]'], size=13, color=GRAY,
         align=PP_ALIGN.CENTER)
    rows = [['Controlador', 'Ejes', 'Interfaz'],
            ['pid_controller', 'A1 a A6', 'esfuerzo (torque)'],
            ['gripper_controller', '2 dedos', 'posición'],
            ['joint_state_broadcaster', 'todos', 'publica /joint_states']]
    table(s, 0.6, 4.2, 7.0, rows, [3.0, 1.5, 2.5], size=15, row_h=0.48, mono_cols=(0,))
    text(s, 7.9, 4.2, 4.8, 2.3,
         [('pid_controller es el controlador oficial de ros2_controllers: se configura en '
           'controllers.yaml, no se programa.', {'space_after': 8}),
          'El lazo corre a 1 kHz; e es el error entre la referencia y el ángulo medido.'],
         size=15)

    # 10. Ganancias ----------------------------------------------------------
    s = d.content('Diseño de las ganancias',
                  'Las ganancias salen de la masa y la inercia de cada eje, no de prueba y error')
    steps = [('Proporcional, p', 'Con el brazo estirado, el peso carga 37,9 N·m en A2. '
              'Con p\u00a0≥\u00a0τ\u00a0/\u00a00,0087\u00a0rad, el peso desvía menos de 0,5°.'),
             ('Derivativa, d', 'd = 2·√(p·I): amortiguamiento crítico, con la inercia '
              'máxima I de cada eje.'),
             ('Integral, i', 'Pequeña, solo en A2 a A5, para anular el error que deja '
              'el peso.')]
    for k, (head, desc) in enumerate(steps):
        y = 2.0 + k * 1.15
        number_badge(s, 0.6, y + 0.05, k + 1)
        text(s, 1.25, y - 0.02, 5.6, 1.1,
             [(head, {'bold': True, 'size': 17, 'color': DTEAL, 'space_after': 2}), desc],
             size=15)
    rows = [['Eje', 'p', 'i', 'd', 'Límite [N·m]'],
            ['A1', '1150', '0', '92', '119'],
            ['A2', '4400', '1500', '180', '105,9'],
            ['A3', '1400', '500', '44', '54,3'],
            ['A4', '34', '10', '0,92', '11,8'],
            ['A5', '60', '18', '1,2', '12,3'],
            ['A6', '1,0', '0', '0,034', '6,9']]
    table(s, 7.3, 2.0, 5.4, rows, [0.9, 1.1, 1.0, 1.0, 1.6], size=15, row_h=0.45,
          center_cols=(0, 1, 2, 3, 4))
    note = s.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(0.6), Inches(5.55),
                              Inches(12.1), Inches(0.9))
    note.adjustments[0] = 0.12
    note.fill.solid()
    note.fill.fore_color.rgb = TINT
    note.line.fill.background()
    note.shadow.inherit = False
    text(s, 0.8, 5.6, 11.7, 0.8,
         [[('Comprobación: ', {'bold': True, 'color': DTEAL}),
           ('con el brazo estirado, el PID entregó 37,93 N·m en A2 y 11,95 N·m en A3; '
            'el cálculo daba 37,9 y 12,0 N·m.', {})]],
         size=16, anchor=MSO_ANCHOR.MIDDLE)

    # 11. Escalón ------------------------------------------------------------
    s = d.content('Respuesta al escalón',
                  'Los seis ejes se asientan en menos de 0,30 s, sin oscilar')
    px, py, pw, ph = picture(s, 'escalon_pid.png', 0.6, 1.95, 8.4, 4.2)
    caption(s, px, py + ph + 0.05, pw,
            'Escalón de 0,2 rad en cada eje. Gris: control por posición de Gazebo; '
            'naranjo y azul: PID desde HOME y con el brazo estirado.')
    for k, (v, lab) in enumerate([('≤ 4,8 %', 'sobrepaso'), ('≤ 0,30 s', 'asentamiento'),
                                  ('≤ 0,06°', 'error final')]):
        stat(s, 9.4, 1.95 + k * 1.25, 3.3, 1.1, v, lab)
    text(s, 9.4, 5.75, 3.3, 0.8,
         ['De 2 a 5 veces más rápido que el control por posición (0,38 s).'],
         size=14, color=TEXT)

    # 12. arm_commander ------------------------------------------------------
    s = d.content('Teleoperación con arm_commander',
                  'Un solo nodo junta teclado y joystick y entrega la referencia al PID')
    rows = [['Entrada', 'Eje', 'Efecto'],
            ['Joystick X / Y', 'A1 / A2', 'Velocidad hasta 0,5 rad/s'],
            ['w / s', 'A3', 'Paso de 0,05 rad'],
            ['r / f', 'A4', 'Paso de 0,05 rad'],
            ['t / g', 'A5', 'Paso de 0,05 rad'],
            ['e / q', 'A6', 'Paso de 0,05 rad'],
            ['a', 'Pinza', 'Abre o cierra'],
            ['h', 'Los 6 ejes', 'Vuelve a HOME en rampa']]
    table(s, 0.6, 2.0, 6.9, rows, [2.3, 1.6, 3.0], size=15, row_h=0.5)
    text(s, 7.9, 2.0, 4.8, 0.5, [('Protecciones', {'bold': True, 'color': DTEAL})], size=18)
    text(s, 7.9, 2.55, 4.8, 3.9,
         [('Límites del URDF menos 0,02 rad por lado.', {'bullet': True}),
          ('Zona muerta de 0,1 en el joystick.', {'bullet': True}),
          ('Si el joystick calla 0,2 s, A1 y A2 se detienen.', {'bullet': True}),
          ('HOME viaja a 0,8 rad/s, sin saltos.', {'bullet': True}),
          ('Publica la referencia a 50 Hz.', {'bullet': True})], size=16, space_after=10)

    # 13. micro-ROS ----------------------------------------------------------
    s = d.content('Joystick con micro-ROS',
                  'La ESP32 lee el joystick y lo publica como un nodo más de ROS 2')
    box(s, 0.6, 2.15, 2.6, 1.0, 'ESP32 + joystick', sub='ADC de 12 bits, 20 Hz', size=15)
    box(s, 3.85, 2.15, 2.6, 1.0, 'micro_ros_agent', sub='puente a DDS', font=MONO, size=14)
    box(s, 7.1, 2.15, 2.6, 1.0, '/kr4/joystick', sub='sensor_msgs/Joy', fill=WHITE,
        line=GRAY, font=MONO, size=14)
    box(s, 10.35, 2.15, 2.35, 1.0, 'arm_commander', fill=ORANGE, line=None, color=WHITE,
        font=MONO, size=14)
    arrow(s, 3.2, 2.65, 3.85, 2.65)
    arrow(s, 6.45, 2.65, 7.1, 2.65)
    arrow(s, 9.7, 2.65, 10.35, 2.65)
    text(s, 3.05, 3.2, 1.0, 0.4, ['USB'], size=13, color=GRAY, align=PP_ALIGN.CENTER)
    for k, (head, color, lines) in enumerate([
            ('Hecho', DTEAL, ['Firmware kr4_joystick: calibra el centro al encender.',
                              'Agente incluido en el launch: use_microros:=true.',
                              'Probado sin la placa, publicando el mismo mensaje.']),
            ('Pendiente', ORANGE, ['Las 15 pruebas con la placa real (H1 a H15).',
                                   'Recompilar el firmware en el Arduino IDE.'])]):
        x = 0.6 + k * 6.2
        card = s.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(3.85),
                                  Inches(5.9), Inches(2.0))
        card.adjustments[0] = 0.06
        card.fill.solid()
        card.fill.fore_color.rgb = TINT if k == 0 else RGBColor(0xFD, 0xF0, 0xE6)
        card.line.fill.background()
        card.shadow.inherit = False
        text(s, x + 0.25, 4.0, 5.4, 1.8,
             [(head, {'bold': True, 'size': 18, 'color': color})] +
             [(ln, {'bullet': True}) for ln in lines], size=16, space_after=6)

    # 14. Verificación -------------------------------------------------------
    s = d.content('Verificación',
                  'Todas las pruebas pasan, también en un computador limpio')
    rows = [['Prueba', 'Qué comprueba', 'Resultado'],
            ['colcon test', 'Lógica, consistencia URDF–YAML, modelo y estilo', '47 de 47'],
            ['Integración en Gazebo', 'Teclado, joystick, zona muerta, límites y HOME',
             '6 de 6 pasos'],
            ['HOME durante 60 s', 'El PID sostiene el peso del brazo', '0,00° de desvío'],
            ['Escalón de 0,2 rad', 'Sobrepaso, asentamiento y error final',
             '4,8 %; 0,30 s; 0,06°'],
            ['Alcance de la mesa', '15 puntos sobre los tres objetos', 'Error < 0,3°'],
            ['PC limpio (Docker)', 'Instalar, compilar, probar y simular desde cero',
             'Completa']]
    table(s, 0.6, 2.0, 12.1, rows, [3.0, 6.0, 3.1], size=16, row_h=0.55)
    text(s, 0.6, 5.95, 12.1, 0.6,
         ['Al bajar la pinza, el cubo verde se desplazó 7,6 mm y el cilindro azul unos 220 mm; '
          'la causa no se ha investigado.'], size=14, color=GRAY)

    # 15. Problemas ----------------------------------------------------------
    s = d.content('Problemas y soluciones',
                  'Los problemas más costosos estuvieron en la física de Gazebo, no en el código')
    rows = [['Síntoma', 'Causa', 'Solución'],
            ['Gazebo no encontraba las mallas', 'No resuelve package://',
             'Ruta de las mallas en GZ_SIM_RESOURCE_PATH'],
            ['Los dedos de la pinza no se movían', 'Posición cerrada igual al límite: '
             'la física (DART) traba la junta', 'Límite inferior en −2 mm, vigilado por un test'],
            ['Un salto de referencia empujaba los objetos 56,6 mm',
             'El PID alcanza la referencia en 0,1 s y el dedo golpea el objeto',
             'Referencia en rampa de 2 s: 0,0 mm'],
            ['Los dedos chocaban con su tope', 'Poco amortiguamiento frente al brazo rápido',
             'Amortiguamiento de 0,5 a 10 N·s/m']]
    table(s, 0.6, 2.0, 12.1, rows, [4.0, 4.1, 4.0], size=15, row_h=0.85, header_h=0.5)

    # 16. Conclusiones -------------------------------------------------------
    s = d.content('Conclusiones y trabajo pendiente')
    for k, (head, color, fill, lines) in enumerate([
            ('Lo logrado', DTEAL, TINT,
             ['El modelo oficial de KUKA funciona sin cambios, con pedestal, pinza y '
              'sensores propios.',
              'El PID por esfuerzo, con ganancias calculadas, sostiene el brazo y se '
              'asienta en menos de 0,30 s.',
              'La entrega se instala y se prueba sola en un computador limpio.']),
            ('Lo pendiente', ORANGE, RGBColor(0xFD, 0xF0, 0xE6),
             ['Probar el joystick con la ESP32 real.',
              'Explicar por qué se desplazan el cubo verde y el cilindro azul.',
              'Planificar trayectorias con MoveIt.',
              'Tomar y dejar objetos con la pinza.'])]):
        x = 0.6 + k * 6.2
        card = s.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(1.6),
                                  Inches(5.9), Inches(3.9))
        card.adjustments[0] = 0.05
        card.fill.solid()
        card.fill.fore_color.rgb = fill
        card.line.fill.background()
        card.shadow.inherit = False
        text(s, x + 0.3, 1.8, 5.3, 3.6,
             [(head, {'bold': True, 'size': 22, 'color': color, 'space_after': 10})] +
             [(ln, {'bullet': True}) for ln in lines], size=17, space_after=12)

    # 17. Cierre -------------------------------------------------------------
    s = d.cover_like()
    text(s, 1.0, 4.0, 11.33, 1.0, ['Gracias'], size=44, color=WHITE, align=PP_ALIGN.CENTER,
         anchor=MSO_ANCHOR.MIDDLE)
    s.shapes[-1].text_frame.paragraphs[0].runs[0].font.bold = True
    text(s, 1.0, 5.0, 11.33, 0.6, ['¿Preguntas?'], size=24, color=WHITE,
         align=PP_ALIGN.CENTER)

    # 18. Anexo: cómo ejecutarlo ---------------------------------------------
    s = d.content('Anexo: cómo ejecutarlo',
                  'Desde la carpeta Evaluacion_1, con ROS 2 Jazzy instalado')
    cmds = ['source /opt/ros/jazzy/setup.bash',
            'rosdep install --from-paths src --ignore-src -y',
            'colcon build && source install/setup.bash',
            '',
            '# Gazebo, RViz, controladores y arm_commander',
            'ros2 launch kr4_bringup bringup_launch.py',
            '',
            '# En otra terminal: el teclado',
            'ros2 run kr4_control keyboard_teleop',
            '',
            '# Con la ESP32 conectada',
            'ros2 launch kr4_bringup bringup_launch.py use_microros:=true']
    panel = s.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(0.6), Inches(2.0),
                               Inches(12.1), Inches(3.75))
    panel.adjustments[0] = 0.03
    panel.fill.solid()
    panel.fill.fore_color.rgb = LIGHT
    panel.line.color.rgb = LINE
    panel.shadow.inherit = False
    text(s, 0.9, 2.15, 11.6, 3.5,
         [(c if c else ' ', {'color': GRAY if c.startswith('#') else TEXT,
                             'space_after': 0}) for c in cmds],
         size=15, space_after=0)
    for p in s.shapes[-1].text_frame.paragraphs:
        for r in p.runs:
            r.font.name = MONO

    d.drop_template_content_slide()
    d.prs.save(output)


if __name__ == '__main__':
    build(sys.argv[1], sys.argv[2])

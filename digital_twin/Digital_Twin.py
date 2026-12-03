
import pyvista as pv
import numpy as np
import serial
import threading
import queue
import time


# ============================================================
# CONFIGURAÇÕES DA COMUNICAÇÃO SERIAL
# ============================================================

SERIAL_PORT = "COM3"
BAUD_RATE = 115200

UPDATE_INTERVAL = 30


# ============================================================
# CALIBRAÇÃO DOS SERVOS
# ============================================================

# True: recebe posições absolutas dos servos (0 a 180).
# False: recebe ângulos relativos das articulações.

SERVO_VALUES_ARE_ABSOLUTE = True

# Limite de abertura/fechamento da garra no modelo 3D.

GRIPPER_MIN_ANGLE = -10
GRIPPER_MAX_ANGLE = 25

# Posição inicial dos servos físicos.

SERVO_NEUTRAL = np.array([
  90,   # Base
  127,  # Ombro
  40,   # Cotovelo
  63,   # Rotação do punho
  81,   # Flexão do punho
  45    # Garra
], dtype=float)


# Correção angular individual do modelo 3D.

SERVO_OFFSET = np.array([
  0,  # Base
  -43,  # Ombro
  0,  # Cotovelo
  0,  # Rotação do punho
  70,  # Flexão do punho
  10   # Garra
], dtype=float)


# Direção de movimento de cada articulação.
#  1: mantém o sentido.
# -1: inverte o sentido.

SERVO_DIRECTION = np.array([
  1,  # Base
  1,  # Ombro
  -1,  # Cotovelo
  1,  # Rotação do punho
  -1,  # Flexão do punho
  1   # Garra
], dtype=float)


def calibrate_servo_angles(servo_values):

    servo_values = np.asarray(
        servo_values,
        dtype=float
    )

    if servo_values.shape != (6,):
        raise ValueError(
            "São esperados exatamente seis ângulos."
        )

    if SERVO_VALUES_ARE_ABSOLUTE:
        relative_angles = servo_values - SERVO_NEUTRAL
    else:
        relative_angles = servo_values.copy()

    calibrated_angles = relative_angles + SERVO_OFFSET

    # Limita o fechamento da garra no modelo 3D.
    calibrated_angles[5] = np.clip(
        calibrated_angles[5],
        GRIPPER_MIN_ANGLE,
        GRIPPER_MAX_ANGLE
    )

    return calibrated_angles


# ============================================================
# CONTROLE DA COMUNICAÇÃO
# ============================================================

serial_queue = queue.Queue(maxsize=1)

serial_connection = None
serial_running = True


# ============================================================
# CARREGAMENTO
# ============================================================

mesh = pv.read("models/Robotic Arm.stl")
connected = mesh.connectivity()

components = {
  "Base Imóvel": [3],
  "Base Giratória": [6],
  "Braço": [4],
  "Antebraço": [5],
  "Punho Rotação": [8],
  "Punho Flexão": [7],
  "Garra Esquerda": [9, 22],
  "Garra Direita": [10, 21]
}


colors = {
  "Base Imóvel": "#808080",
  "Base Giratória": "#FFD700",
  "Braço": "#FF4500",
  "Antebraço": "#1E90FF",
  "Punho Rotação": "#32CD32",
  "Punho Flexão": "#9370DB",
  "Garra Esquerda": "#FF1493",
  "Garra Direita": "#00CED1"
}


def extract_component(region_ids):

  parts = []

  for region_id in region_ids:

    indices = np.where(
      connected.cell_data["RegionId"] == region_id
    )[0]

    if len(indices) == 0:
      raise ValueError(
        f"Região {region_id} não encontrada no STL."
      )

    part = connected.extract_cells(indices)

    part = part.extract_surface(
      algorithm="dataset_surface"
    ).triangulate()

    parts.append(part)

  return pv.merge(parts)


# ============================================================
# MALHAS DOS COMPONENTES
# ============================================================

component_meshes = {}

for name, ids in components.items():

  component_meshes[name] = extract_component(ids)


# ============================================================
# PONTOS DE ARTICULAÇÃO
# ============================================================

waist = component_meshes["Base Giratória"]
arm = component_meshes["Braço"]
forearm = component_meshes["Antebraço"]
wrist = component_meshes["Punho Rotação"]
wrist_flex = component_meshes["Punho Flexão"]


# ============================================================
# PIVÔS
# ============================================================

# Base

base_pivot = np.array(
  waist.center,
  dtype=float
)


# Ombro

shoulder_pivot = np.array([
  0.027065,
  0.136561,
  0.098319
], dtype=float)


# Cotovelo

forearm_pivot = np.array([
  0.063202,
  0.248285,
  0.092260
], dtype=float)


# Articulação do punho

wrist_pivot = np.array([
  -0.015312,
   0.289850,
   0.116223
], dtype=float)


# Articulação de flexão do punho

wrist_flex_pivot = np.array([
  -0.044577,
   0.302548,
   0.106219
], dtype=float)


# Pivô da garra esquerda

left_gripper_pivot = np.array([
  -0.079413,
   0.287467,
   0.128315
], dtype=float)


# Pivô da garra direita

right_gripper_pivot = np.array([
  -0.083182,
   0.287742,
   0.106459
], dtype=float)


# ============================================================
# EIXOS DAS GARRAS
# ============================================================

left_gripper_axis = np.array([
  -0.672305,
   0.729617,
   0.125156
], dtype=float)


right_gripper_axis = np.array([
   0.672306,
  -0.729616,
  -0.125156
], dtype=float)


print("Centro da base:", base_pivot)
print("Articulação do ombro:", shoulder_pivot)
print("Articulação do cotovelo:", forearm_pivot)
print("Articulação do punho:", wrist_pivot)
print("Articulação da flexão:", wrist_flex_pivot)
print("Pivô da garra esquerda:", left_gripper_pivot)
print("Pivô da garra direita:", right_gripper_pivot)


# ============================================================
# JANELA
# ============================================================

plotter = pv.Plotter(window_size=(1400, 900))

actors = {}

# Referências diretas das malhas exibidas.
# Essas mesmas malhas serão modificadas durante a execução.

display_meshes = {}

for name, part in component_meshes.items():

  display_meshes[name] = part.copy()

  actors[name] = plotter.add_mesh(
    display_meshes[name],
    color=colors[name],
    smooth_shading=True,
    show_edges=False,
    label=name
  )


# ============================================================
# MARCADORES
# ============================================================

def create_pivot_marker(position, color, name):

  marker = pv.Sphere(
    radius=0.005,
    center=position
  )

  actor = plotter.add_mesh(
    marker,
    color=color,
    name=name,
    smooth_shading=True
  )

  return marker, actor


shoulder_marker, shoulder_actor = create_pivot_marker(
  shoulder_pivot,
  "red",
  "Shoulder Pivot"
)


forearm_marker, forearm_actor = create_pivot_marker(
  forearm_pivot,
  "orange",
  "Forearm Pivot"
)


wrist_marker, wrist_actor = create_pivot_marker(
  wrist_pivot,
  "cyan",
  "Wrist Pivot"
)


wrist_flex_marker, wrist_flex_actor = create_pivot_marker(
  wrist_flex_pivot,
  "magenta",
  "Wrist Flex Pivot"
)


left_gripper_marker, left_gripper_actor = create_pivot_marker(
  left_gripper_pivot,
  "yellow",
  "Left Gripper Pivot"
)


right_gripper_marker, right_gripper_actor = create_pivot_marker(
  right_gripper_pivot,
  "white",
  "Right Gripper Pivot"
)


# ============================================================
# REFERÊNCIAS ORIGINAIS
# ============================================================

original_points = {
  name: part.points.copy()
  for name, part in component_meshes.items()
}


# ============================================================
# GRUPOS DE MOVIMENTO
# ============================================================

base_group = [
  "Base Giratória",
  "Braço",
  "Antebraço",
  "Punho Rotação",
  "Punho Flexão",
  "Garra Esquerda",
  "Garra Direita"
]


arm_group = [
  "Braço",
  "Antebraço",
  "Punho Rotação",
  "Punho Flexão",
  "Garra Esquerda",
  "Garra Direita"
]


forearm_group = [
  "Antebraço",
  "Punho Rotação",
  "Punho Flexão",
  "Garra Esquerda",
  "Garra Direita"
]


wrist_group = [
  "Punho Rotação",
  "Punho Flexão",
  "Garra Esquerda",
  "Garra Direita"
]


wrist_flex_group = [
  "Punho Flexão",
  "Garra Esquerda",
  "Garra Direita"
]


# ============================================================
# MATRIZ DE ROTAÇÃO
# ============================================================

def rotation_matrix(axis, angle):

  axis = np.asarray(axis, dtype=float)

  norm = np.linalg.norm(axis)

  if norm == 0:
    raise ValueError(
      "O eixo de rotação não pode ser zero."
    )

  axis = axis / norm

  x, y, z = axis

  c = np.cos(angle)
  s = np.sin(angle)
  C = 1.0 - c

  return np.array([
    [
      c + x*x*C,
      x*y*C - z*s,
      x*z*C + y*s
    ],
    [
      y*x*C + z*s,
      c + y*y*C,
      y*z*C - x*s
    ],
    [
      z*x*C - y*s,
      z*y*C + x*s,
      c + z*z*C
    ]
  ], dtype=float)


# ============================================================
# ÂNGULOS DAS ARTICULAÇÕES
# ============================================================

base_angle = 0
shoulder_angle = 0
forearm_angle = 0
wrist_angle = 0
wrist_flex_angle = 0
gripper_angle = 0


# ============================================================
# ATUALIZAÇÃO DA MONTAGEM
# ============================================================

def update_assembly():

  global base_angle
  global shoulder_angle
  global forearm_angle
  global wrist_angle
  global wrist_flex_angle
  global gripper_angle

# ========================================
# MATRIZES DE ROTAÇÃO
# ========================================

  R_base = rotation_matrix(
      [0, 1, 0],
      np.radians(base_angle * SERVO_DIRECTION[0])
  )

  R_shoulder = rotation_matrix(
      [-0.178803, 0.000000, -0.983885],
      np.radians(shoulder_angle * SERVO_DIRECTION[1])
  )

  R_forearm = rotation_matrix(
      [-0.178803, 0.000000, -0.983885],
      np.radians(forearm_angle * SERVO_DIRECTION[2])
  )

  R_wrist = rotation_matrix(
      [0.875964, -0.455352, -0.159190],
      np.radians(wrist_angle * SERVO_DIRECTION[3])
  )

  R_wrist_flex = rotation_matrix(
      [0.175038, -0.007666, 0.984532],
      np.radians(wrist_flex_angle * SERVO_DIRECTION[4])
  )

  R_left_gripper = rotation_matrix(
      left_gripper_axis,
      np.radians(gripper_angle * SERVO_DIRECTION[5])
  )

  R_right_gripper = rotation_matrix(
      right_gripper_axis,
      np.radians(gripper_angle * SERVO_DIRECTION[5])
  )

  # ========================================
  # ATUALIZA COMPONENTES
  # ========================================

  for name in components:

    points = original_points[name].copy()

    # Primeiro: movimento das garras

    if name == "Garra Esquerda":

      points = (
        (points - left_gripper_pivot)
        @ R_left_gripper.T
        + left_gripper_pivot
      )

    elif name == "Garra Direita":

      points = (
        (points - right_gripper_pivot)
        @ R_right_gripper.T
        + right_gripper_pivot
      )

    # Segundo: flexão do punho

    if name in wrist_flex_group:

      points = (
        (points - wrist_flex_pivot)
        @ R_wrist_flex.T
        + wrist_flex_pivot
      )

    # Terceiro: rotação do punho

    if name in wrist_group:

      points = (
        (points - wrist_pivot)
        @ R_wrist.T
        + wrist_pivot
      )

    # Quarto: rotação do cotovelo

    if name in forearm_group:

      points = (
        (points - forearm_pivot)
        @ R_forearm.T
        + forearm_pivot
      )

    # Quinto: rotação do ombro

    if name in arm_group:

      points = (
        (points - shoulder_pivot)
        @ R_shoulder.T
        + shoulder_pivot
      )

    # Sexto: rotação da base

    if name in base_group:

      points = (
        (points - base_pivot)
        @ R_base.T
        + base_pivot
      )

    # Atualiza diretamente a malha exibida.

    display_meshes[name].points = points
    display_meshes[name].Modified()

  # ========================================
  # MARCADOR DO OMBRO
  # ========================================

  shoulder_position = (
    (shoulder_pivot - base_pivot)
    @ R_base.T
    + base_pivot
  )

  shoulder_marker.points = pv.Sphere(
    radius=0.005,
    center=shoulder_position
  ).points

  shoulder_marker.Modified()

  # ========================================
  # MARCADOR DO COTOVELO
  # ========================================

  elbow_position = (
    (forearm_pivot - shoulder_pivot)
    @ R_shoulder.T
    + shoulder_pivot
  )

  elbow_position = (
    (elbow_position - base_pivot)
    @ R_base.T
    + base_pivot
  )

  forearm_marker.points = pv.Sphere(
    radius=0.005,
    center=elbow_position
  ).points

  forearm_marker.Modified()

  # ========================================
  # MARCADOR DO PUNHO
  # ========================================

  wrist_position = (
    (wrist_pivot - forearm_pivot)
    @ R_forearm.T
    + forearm_pivot
  )

  wrist_position = (
    (wrist_position - shoulder_pivot)
    @ R_shoulder.T
    + shoulder_pivot
  )

  wrist_position = (
    (wrist_position - base_pivot)
    @ R_base.T
    + base_pivot
  )

  wrist_marker.points = pv.Sphere(
    radius=0.005,
    center=wrist_position
  ).points

  wrist_marker.Modified()

  # ========================================
  # MARCADOR DA FLEXÃO
  # ========================================

  flex_position = (
    (wrist_flex_pivot - wrist_pivot)
    @ R_wrist.T
    + wrist_pivot
  )

  flex_position = (
    (flex_position - forearm_pivot)
    @ R_forearm.T
    + forearm_pivot
  )

  flex_position = (
    (flex_position - shoulder_pivot)
    @ R_shoulder.T
    + shoulder_pivot
  )

  flex_position = (
    (flex_position - base_pivot)
    @ R_base.T
    + base_pivot
  )

  wrist_flex_marker.points = pv.Sphere(
    radius=0.005,
    center=flex_position
  ).points

  wrist_flex_marker.Modified()

  # ========================================
  # MARCADOR DA GARRA ESQUERDA
  # ========================================

  left_position = (
    (left_gripper_pivot - wrist_flex_pivot)
    @ R_wrist_flex.T
    + wrist_flex_pivot
  )

  left_position = (
    (left_position - wrist_pivot)
    @ R_wrist.T
    + wrist_pivot
  )

  left_position = (
    (left_position - forearm_pivot)
    @ R_forearm.T
    + forearm_pivot
  )

  left_position = (
    (left_position - shoulder_pivot)
    @ R_shoulder.T
    + shoulder_pivot
  )

  left_position = (
    (left_position - base_pivot)
    @ R_base.T
    + base_pivot
  )

  left_gripper_marker.points = pv.Sphere(
    radius=0.005,
    center=left_position
  ).points

  left_gripper_marker.Modified()

  # ========================================
  # MARCADOR DA GARRA DIREITA
  # ========================================

  right_position = (
    (right_gripper_pivot - wrist_flex_pivot)
    @ R_wrist_flex.T
    + wrist_flex_pivot
  )

  right_position = (
    (right_position - wrist_pivot)
    @ R_wrist.T
    + wrist_pivot
  )

  right_position = (
    (right_position - forearm_pivot)
    @ R_forearm.T
    + forearm_pivot
  )

  right_position = (
    (right_position - shoulder_pivot)
    @ R_shoulder.T
    + shoulder_pivot
  )

  right_position = (
    (right_position - base_pivot)
    @ R_base.T
    + base_pivot
  )

  right_gripper_marker.points = pv.Sphere(
    radius=0.005,
    center=right_position
  ).points

  right_gripper_marker.Modified()

  # Atualiza a visualização.

  plotter.render()


# ============================================================
# LEITURA SERIAL
# ============================================================

def serial_reader():

  global serial_running

  print("Thread serial iniciada.")
  print("Leitura serial ativa. Aguardando linhas do ESP32...")

  while serial_running:

    try:

      raw_data = serial_connection.readline()

      if not raw_data:
        continue

      print("DADO BRUTO RECEBIDO:", repr(raw_data))

      message = raw_data.decode(
        "utf-8",
        errors="replace"
      ).strip()

      if not message:
        print("Linha serial vazia.")
        continue

      print("MENSAGEM DECODIFICADA:", repr(message))

      # Protocolo:
      # base,ombro,cotovelo,punho_rotacao,punho_flexao,garra

      values_text = message.split(",")

      if len(values_text) != 6:

        print(
          f"QUANTIDADE INVÁLIDA: esperados 6 valores, "
          f"recebidos {len(values_text)}. Linha: {message!r}"
        )

        continue

      try:

        values = np.array(
          [float(value.strip()) for value in values_text],
          dtype=float
        )

      except ValueError as error:

        print(
          f"ERRO DE CONVERSÃO: a linha não contém apenas números. "
          f"Linha: {message!r}. Detalhes: {error}"
        )

        continue

      if not np.all(np.isfinite(values)):

        print(
          "VALORES INVÁLIDOS (NaN ou infinito):",
          message
        )

        continue

      # Calibração dos ângulos.

      try:

        calibrated_values = calibrate_servo_angles(values)

      except ValueError as error:

        print("ERRO NA CALIBRAÇÃO:", error)
        continue

      print(
        "PACOTE VÁLIDO:",
        np.array2string(values, precision=2),
        "-> ÂNGULOS DO MODELO:",
        np.array2string(calibrated_values, precision=2)
      )

      # Mantém somente o pacote mais recente.

      if serial_queue.full():

        try:
          serial_queue.get_nowait()

        except queue.Empty:
          pass

      try:

        serial_queue.put_nowait(calibrated_values)

      except queue.Full:
        pass

    except serial.SerialException as error:

      print("ERRO NA LEITURA SERIAL:", error)
      serial_running = False
      break

    except Exception as error:

      print("ERRO INESPERADO NA THREAD SERIAL:", error)
      serial_running = False
      break


# ============================================================
# RECEBIMENTO DOS DADOS NO PLOTVISTA
# ============================================================

def update_from_microcontroller(step):

  global base_angle
  global shoulder_angle
  global forearm_angle
  global wrist_angle
  global wrist_flex_angle
  global gripper_angle

  new_data = None

  # Obtém o pacote mais recente da fila.

  while True:

    try:

      new_data = serial_queue.get_nowait()

    except queue.Empty:
      break

  if new_data is None:
    return

  print(
    "\n[PYVISTA] Pacote retirado da fila:",
    new_data
  )

  # Atualiza os ângulos do modelo.

  base_angle = float(new_data[0])
  shoulder_angle = float(new_data[1])
  forearm_angle = float(new_data[2])
  wrist_angle = float(new_data[3])
  wrist_flex_angle = float(new_data[4])
  gripper_angle = float(new_data[5])

  print("[PYVISTA] Variáveis atualizadas:")
  print("Base:", base_angle)
  print("Ombro:", shoulder_angle)
  print("Cotovelo:", forearm_angle)
  print("Rotação:", wrist_angle)
  print("Flexão:", wrist_flex_angle)
  print("Garra:", gripper_angle)

  # Aplica as transformações geométricas.

  update_assembly()

  print("[PYVISTA] Modelo 3D atualizado.")


# ============================================================
# CONEXÃO COM O ESP32
# ============================================================

# Feche o Monitor Serial do Espressif IDE antes de executar.
#
# A COM5 deve ser utilizada exclusivamente por este programa.
#
# Formato esperado:
# 90,127,40,63,81,45


try:

  print("Conectando ao dispositivo serial...")
  print("Porta:", SERIAL_PORT)
  print("Baud rate:", BAUD_RATE)

  serial_connection = serial.Serial(
    port=SERIAL_PORT,
    baudrate=BAUD_RATE,
    timeout=0.1
  )

  time.sleep(2)

  serial_connection.reset_input_buffer()

  print("Porta serial aberta.")
  print("Aguardando dados do ESP32...")

except serial.SerialException as error:

  print("\nNão foi possível abrir a porta serial.")
  print("Verifique a porta COM e se ela está sendo utilizada.")
  print("Detalhes:", error)

  raise SystemExit


# ============================================================
# THREAD DE COMUNICAÇÃO
# ============================================================

serial_thread = threading.Thread(
  target=serial_reader,
  daemon=True
)

serial_thread.start()


# ============================================================
# CONFIGURAÇÃO DA VISUALIZAÇÃO
# ============================================================

plotter.add_axes()
plotter.add_legend()

plotter.view_isometric()


# ============================================================
# EXECUÇÃO
# ============================================================

try:

  # Inicializa a janela gráfica.
  # O loop de atualização será controlado pelo próprio programa.

  plotter.show(
    interactive_update=True,
    auto_close=False
  )

  print("\n[PYVISTA] Janela inicializada.")
  print("[PYVISTA] Atualização em tempo real iniciada.")

  # Loop principal.

  while (
    plotter.iren is not None
    and not plotter.iren.interactor.GetDone()
  ):

    # Processa os pacotes recebidos do ESP32.

    update_from_microcontroller(0)

    # Processa eventos da janela e atualiza a renderização.

    plotter.update(
      stime=UPDATE_INTERVAL,
      force_redraw=True
    )

finally:

  # Primeiro solicita que a thread pare.

  serial_running = False

  # Aguarda o encerramento da thread.

  if "serial_thread" in globals() and serial_thread.is_alive():

    serial_thread.join(timeout=1.0)

  # Fecha a porta serial depois de aguardar a thread.

  if (
    serial_connection is not None
    and serial_connection.is_open
  ):

    serial_connection.close()

  # Fecha a janela gráfica.

  plotter.close()

  print("\nComunicação serial encerrada.")

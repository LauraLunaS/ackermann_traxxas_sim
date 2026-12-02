"""
Fase 5 (experimento isolado) - teste da integracao ROS do costmap_dinamico_node.

Mesmo padrao de `test_3_7_integracao.py`: publica `Detection3DArray`
sinteticos (como o `tracker_node` publicaria) e confere o `OccupancyGrid`
que sai.
"""
import time

from builtin_interfaces.msg import Time as TimeMsg
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from saye_tracking.costmap_dinamico import OCUPADO
from saye_tracking.costmap_dinamico_node import CostmapDinamicoNode
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

TOPICO_ENTRADA = '/test/tracks_5_1'


def _stamp(segundos):
    t = TimeMsg()
    t.sec = int(segundos)
    t.nanosec = int((segundos - int(segundos)) * 1e9)
    return t


def _tracks(posicoes_por_id, stamp):
    m = Detection3DArray()
    m.header.frame_id = 'odom'
    m.header.stamp = stamp
    for id_, (x, y) in posicoes_por_id.items():
        d = Detection3D()
        d.header = m.header
        d.id = id_
        hip = ObjectHypothesisWithPose()
        hip.hypothesis.class_id = 'person'
        hip.hypothesis.score = 1.0
        hip.pose.pose.position.x, hip.pose.pose.position.y = x, y
        d.results.append(hip)
        m.detections.append(d)
    return m


class _Pub(Node):
    def __init__(self):
        super().__init__('pub_sintetico_5_1')
        qc = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(Detection3DArray, TOPICO_ENTRADA, qc)


def _ambiente(horizonte_predicao_s=0.0, publicar_nuvem_pessoas=False):
    rclpy.init()
    node = CostmapDinamicoNode(parameter_overrides=[
        Parameter('topico_tracks', value=TOPICO_ENTRADA),
        Parameter('largura_m', value=10.0),
        Parameter('altura_m', value=10.0),
        Parameter('resolucao', value=0.5),
        Parameter('origem_x', value=-5.0),
        Parameter('origem_y', value=-5.0),
        Parameter('raio_pessoa', value=0.5),
        Parameter('horizonte_predicao_s', value=horizonte_predicao_s),
        Parameter('publicar_nuvem_pessoas', value=publicar_nuvem_pessoas),
    ])
    pub = _Pub()
    capturado = {}
    node.create_subscription(
        OccupancyGrid, '/costmap_dinamico_node/costmap',
        lambda m: capturado.__setitem__('grade', m), 10)
    node.create_subscription(
        PointCloud2, '/costmap_dinamico_node/pessoas_pontos',
        lambda m: capturado.__setitem__('nuvem', m), 10)

    exe = SingleThreadedExecutor()
    exe.add_node(node)
    exe.add_node(pub)

    def spin(dt):
        t0 = time.time()
        while time.time() - t0 < dt:
            exe.spin_once(timeout_sec=0.02)

    spin(1.0)  # descoberta pub/sub
    return pub, capturado, spin, node, exe


def _derruba(node, pub, exe):
    exe.remove_node(node)
    exe.remove_node(pub)
    node.destroy_node()
    pub.destroy_node()
    rclpy.shutdown()


def _valor_na_posicao(grade_msg, x, y):
    coluna = int((x - grade_msg.info.origin.position.x) / grade_msg.info.resolution)
    linha = int((y - grade_msg.info.origin.position.y) / grade_msg.info.resolution)
    return grade_msg.data[linha * grade_msg.info.width + coluna]


def test_grade_marca_a_posicao_de_uma_pessoa():
    pub, capturado, spin, node, exe = _ambiente()
    try:
        pub.pub.publish(_tracks({'1': (1.0, 1.0)}, _stamp(0.0)))
        spin(0.5)

        grade = capturado.get('grade')
        assert grade is not None
        assert grade.header.frame_id == 'odom'
        assert _valor_na_posicao(grade, 1.0, 1.0) == OCUPADO
        assert _valor_na_posicao(grade, 4.0, 4.0) == 0  # longe, livre
    finally:
        _derruba(node, pub, exe)


def test_primeira_leitura_sem_horizonte_nao_marca_previsao():
    pub, capturado, spin, node, exe = _ambiente(horizonte_predicao_s=1.0)
    try:
        # 1a leitura: ainda sem historico pra calcular velocidade -> vx=vy=0,
        # a "previsao" cai na mesma celula da posicao atual, nada extra aparece
        pub.pub.publish(_tracks({'1': (1.0, 1.0)}, _stamp(0.0)))
        spin(0.5)

        grade = capturado.get('grade')
        assert _valor_na_posicao(grade, 2.0, 1.0) == 0  # onde cairia se ja tivesse vx=1
    finally:
        _derruba(node, pub, exe)


def test_segunda_leitura_calcula_velocidade_e_marca_previsao():
    pub, capturado, spin, node, exe = _ambiente(horizonte_predicao_s=1.0)
    try:
        pub.pub.publish(_tracks({'1': (1.0, 1.0)}, _stamp(0.0)))
        spin(0.3)
        pub.pub.publish(_tracks({'1': (2.0, 1.0)}, _stamp(1.0)))  # andou 1m em 1s -> vx=1
        spin(0.5)

        grade = capturado.get('grade')
        assert _valor_na_posicao(grade, 2.0, 1.0) == OCUPADO  # posicao atual
        assert _valor_na_posicao(grade, 3.0, 1.0) == 50  # prevista (2 + 1*1)
    finally:
        _derruba(node, pub, exe)


def test_nuvem_desligada_por_padrao():
    pub, capturado, spin, node, exe = _ambiente()  # publicar_nuvem_pessoas=False (padrao)
    try:
        pub.pub.publish(_tracks({'1': (1.0, 1.0)}, _stamp(0.0)))
        spin(0.5)

        assert capturado.get('grade') is not None  # a grade saiu normalmente
        assert capturado.get('nuvem') is None  # mas a nuvem nao foi publicada
    finally:
        _derruba(node, pub, exe)


def test_nuvem_de_pontos_inclui_a_posicao_real_quando_ligada():
    pub, capturado, spin, node, exe = _ambiente(publicar_nuvem_pessoas=True)
    try:
        pub.pub.publish(_tracks({'1': (1.0, 1.0)}, _stamp(0.0)))
        spin(0.5)

        nuvem = capturado.get('nuvem')
        assert nuvem is not None
        assert nuvem.header.frame_id == 'odom'
        pontos = list(point_cloud2.read_points(nuvem, field_names=('x', 'y', 'z')))
        posicoes = {(round(float(p[0]), 3), round(float(p[1]), 3)) for p in pontos}
        assert (1.0, 1.0) in posicoes  # o centro (posicao real) esta entre os pontos
        assert len(pontos) > 1  # tambem saiu o anel, nao so o centro
    finally:
        _derruba(node, pub, exe)

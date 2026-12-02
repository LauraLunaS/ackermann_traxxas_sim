"""
No do costmap dinamico (Fase 5 - ver README).

Assina os tracks confirmados do `tracker_node` (`Detection3DArray`, so
posicao + id - sem velocidade, ver nota abaixo) e publica:

  - `~/costmap` (`OccupancyGrid`) - 5.1, experimento isolado: marca onde
    cada pessoa esta (e, opcionalmente, onde deveria estar daqui a
    pouco). So pra visualizar no RViz ao lado do costmap real.
  - `~/pessoas_pontos` (`PointCloud2`, so se `publicar_nuvem_pessoas`
    estiver ligado) - 5.2, integracao de verdade: os mesmos pontos (ver
    `costmap_dinamico.pontos_de_pessoas`), pra alimentar o
    `nav2_costmap_2d::ObstacleLayer` como uma 2a `observation_source`
    sintetica (config em `nav2_params_fisico_sim.yaml`, fonte `pessoas`).

Velocidade sem mensagem customizada: o `tracker_node` so publica
posicao (decisao "Opcao B", registrada no topo dele) - em vez de criar
uma mensagem nova (exigiria um pacote `ament_cmake` irmao, tipo
`saye_msgs` no outro repo, so pra isso), este no calcula a velocidade
por diferenca finita entre 2 leituras consecutivas da MESMA pessoa (pelo
id), guardando so a ultima posicao/tempo de cada id. Mais simples que
criar um pacote novo, e decoupled do `tracker_node` - se um dia a
mensagem customizada for criada, so troca a fonte da velocidade aqui.
"""
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from saye_tracking.costmap_dinamico import grade_de_pessoas, pontos_de_pessoas
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from vision_msgs.msg import Detection3DArray


class _TrackComVelocidade:
    """Contrato minimo que `grade_de_pessoas` espera (posicao + velocidade)."""

    def __init__(self, posicao, velocidade):
        self.posicao = posicao
        self.velocidade = velocidade


class CostmapDinamicoNode(Node):
    """Fase 5 (experimento isolado) - grade de ocupacao a partir dos tracks."""

    def __init__(self, **kwargs):
        super().__init__('costmap_dinamico_node', **kwargs)

        self.declare_parameter('topico_tracks', '/tracker_node/tracks')
        self.declare_parameter('largura_m', 30.0)
        self.declare_parameter('altura_m', 30.0)
        self.declare_parameter('resolucao', 0.05)
        self.declare_parameter('origem_x', -15.0)
        self.declare_parameter('origem_y', -15.0)
        self.declare_parameter('raio_pessoa', 0.4)
        self.declare_parameter('horizonte_predicao_s', 0.0)  # 0 = desliga a previsao
        self.declare_parameter('valor_previsto', 50)
        self.declare_parameter('publicar_nuvem_pessoas', False)  # 5.2 - desligado por padrao
        self.declare_parameter('n_pontos_anel', 8)

        self._historico = {}  # id (str) -> (x, y, tempo_s) da ultima leitura

        topico = self.get_parameter('topico_tracks').value
        self._sub = self.create_subscription(
            Detection3DArray, topico, self._callback_tracks, 10)
        self._pub = self.create_publisher(OccupancyGrid, '~/costmap', 10)
        self._pub_nuvem = self.create_publisher(PointCloud2, '~/pessoas_pontos', 10)

    def _velocidade_por_diferenca_finita(self, id_, x, y, tempo_s):
        anterior = self._historico.get(id_)
        self._historico[id_] = (x, y, tempo_s)
        if anterior is None:
            return 0.0, 0.0
        x_ant, y_ant, t_ant = anterior
        dt = tempo_s - t_ant
        if dt <= 0:
            return 0.0, 0.0
        return (x - x_ant) / dt, (y - y_ant) / dt

    def _callback_tracks(self, msg):
        tempo_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        tracks = []
        for deteccao in msg.detections:
            id_ = deteccao.id
            posicao = deteccao.results[0].pose.pose.position
            x, y = posicao.x, posicao.y
            vx, vy = self._velocidade_por_diferenca_finita(id_, x, y, tempo_s)
            tracks.append(_TrackComVelocidade((x, y), (vx, vy)))

        grade = grade_de_pessoas(
            tracks,
            largura_m=self.get_parameter('largura_m').value,
            altura_m=self.get_parameter('altura_m').value,
            resolucao=self.get_parameter('resolucao').value,
            origem_x=self.get_parameter('origem_x').value,
            origem_y=self.get_parameter('origem_y').value,
            raio_pessoa=self.get_parameter('raio_pessoa').value,
            horizonte_predicao_s=self.get_parameter('horizonte_predicao_s').value,
            valor_previsto=self.get_parameter('valor_previsto').value,
        )

        saida = OccupancyGrid()
        saida.header = msg.header
        saida.info.resolution = float(self.get_parameter('resolucao').value)
        saida.info.width = grade.shape[1]
        saida.info.height = grade.shape[0]
        saida.info.origin.position.x = float(self.get_parameter('origem_x').value)
        saida.info.origin.position.y = float(self.get_parameter('origem_y').value)
        saida.data = grade.astype('int8').flatten().tolist()
        self._pub.publish(saida)

        if self.get_parameter('publicar_nuvem_pessoas').value:
            pontos = pontos_de_pessoas(
                tracks,
                raio_pessoa=self.get_parameter('raio_pessoa').value,
                n_pontos_anel=int(self.get_parameter('n_pontos_anel').value),
                horizonte_predicao_s=self.get_parameter('horizonte_predicao_s').value,
            )
            nuvem = point_cloud2.create_cloud_xyz32(msg.header, pontos)
            self._pub_nuvem.publish(nuvem)

    def limpar(self):
        """So pra teste - esvazia o historico de velocidade sem recriar o no."""
        self._historico = {}


def main(args=None):
    rclpy.init(args=args)
    node = CostmapDinamicoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

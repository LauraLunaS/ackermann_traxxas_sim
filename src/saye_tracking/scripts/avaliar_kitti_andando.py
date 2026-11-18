#!/usr/bin/env python3
"""
Avalia o Rastreador3D contra pedestres reais do KITTI (carro andando).

Usa a compensacao de ego-motion validada com carros estacionados
(`kitti_ego_motion.py`) pra trazer deteccoes e verdade pro mesmo
referencial mundo que o `Rastreador3D` espera - ver README, "Passo 5" e
"Iteracao 3/5" do ciclo validar/avaliar/ajustar. Nao e um submodulo
numerado da Fase 4. Sem ROS.

Sequencias default (trechos achados automaticamente - carro andando,
densidade de pedestres): 0013 (fresca), 0019 (so o trecho andando -
disjunto do trecho parado usado em `avaliar_kitti_parado.py`), 0015.
Nenhuma delas foi usada pra calibrar o perfil (a calibracao usa so a
0017, parada - ver `avaliar_kitti_parado.py`).

Uso:
    python3 avaliar_kitti_andando.py --kitti-dir /caminho/pra/training
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from saye_tracking.comparador import calcular_metricas  # noqa: E402
from saye_tracking.kitti_adaptador import (  # noqa: E402
    filtrar_pedestres, gerar_deteccoes_e_motivos, ler_label_02)
from saye_tracking.kitti_ego_motion import (  # noqa: E402
    ler_pose_oxts, pose_para_enu, transformar_pontos_para_mundo)
from saye_tracking.rastreador import Rastreador3D  # noqa: E402
import yaml  # noqa: E402

FPS = 10.0

# (sequencia, frame_inicio, frame_fim) - achados com uma busca pelo trecho
# continuo de carro andando mais denso de pedestres por sequencia (mesmo
# metodo de `_melhor_segmento_parado` do script "parado", so com o sinal
# do limiar de velocidade invertido - nao reaproveitado em codigo aqui
# pra manter este script simples e os 3 trechos documentados/fixos).
SEQUENCIAS_MEDICAO = [
    ('0013', 0, 339),
    ('0019', 91, 316),  # so o trecho ANDANDO - disjunto do [616,710] (parado, ja usado)
    ('0015', 0, 83),
]


def _recortar(por_frame, inicio, fim):
    return {f: por_frame[f] for f in por_frame if inicio <= f <= fim}


def _carregar_perfil_kitti(caminho_yaml):
    with open(caminho_yaml) as arquivo:
        return yaml.safe_load(arquivo)['tracker_node']['ros__parameters']


def _avaliar(kitti_dir, seq, inicio, fim, kwargs_rastreador):
    poses_enu = pose_para_enu(ler_pose_oxts(os.path.join(kitti_dir, 'oxts', f'{seq}.txt')))
    pedestres = _recortar(
        filtrar_pedestres(ler_label_02(os.path.join(kitti_dir, 'label_02', f'{seq}.txt'))),
        inicio, fim)
    deteccoes_cam, motivos = gerar_deteccoes_e_motivos(pedestres)
    verdade_cam = {
        f: [(linha['id'], linha['x'], linha['z']) for linha in linhas]
        for f, linhas in pedestres.items()}

    deteccoes_mundo = transformar_pontos_para_mundo(deteccoes_cam, poses_enu)
    verdade_mundo = transformar_pontos_para_mundo(verdade_cam, poses_enu)
    verdade_csv = [
        (f / FPS, str(id_), x, y)
        for f, pontos in verdade_mundo.items() for id_, x, y in pontos]

    rastreador = Rastreador3D(**kwargs_rastreador)
    hipoteses = []
    for frame in sorted(deteccoes_mundo):
        tempo = frame / FPS
        pontos = [(x, y) for _, x, y in deteccoes_mundo[frame]]
        for t in rastreador.processar(pontos, tempo):
            hipoteses.append((tempo, str(t.id), float(t.posicao[0]), float(t.posicao[1])))

    metricas = calcular_metricas(hipoteses, verdade_csv)
    n_oclusao = sum(1 for m in motivos.values() if m == 'oclusao')
    n_fov = sum(1 for m in motivos.values() if m == 'fov')
    return metricas, n_oclusao, n_fov


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        '--kitti-dir', default=os.path.expanduser('~/ackermann_sim/data/kitti_tracking/training'))
    ap.add_argument(
        '--perfil-kitti',
        default=os.path.join(
            os.path.dirname(__file__), '..', 'config', 'tracker_kitti_parado.yaml'))
    args = ap.parse_args()

    perfil_kitti = _carregar_perfil_kitti(args.perfil_kitti)
    print(f'Perfil KITTI ({args.perfil_kitti}): {perfil_kitti}\n')

    print(f'{"seq":>12} {"perfil":>12} {"mota":>7} {"idf1":>7} {"switches":>8} {"misses":>7}')
    for seq, inicio, fim in SEQUENCIAS_MEDICAO:
        for nome_perfil, kwargs in (('padrao_sim', {}), ('kitti_parado', perfil_kitti)):
            m, n_oclusao, n_fov = _avaliar(args.kitti_dir, seq, inicio, fim, kwargs)
            mota, idf1 = m['mota'].iloc[0], m['idf1'].iloc[0]
            switches = int(m['num_switches'].iloc[0])
            misses = int(m['num_misses'].iloc[0])
            print(f'{seq + f"[{inicio}-{fim}]":>12} {nome_perfil:>12} '
                  f'{mota:>7.3f} {idf1:>7.3f} {switches:>8} {misses:>7}')
        print(f'  ({n_oclusao} buracos por oclusao real, {n_fov} por saida de FOV)')


if __name__ == '__main__':
    main()

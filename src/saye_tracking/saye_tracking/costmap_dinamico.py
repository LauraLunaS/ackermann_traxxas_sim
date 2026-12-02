"""
Costmap dinamico (Fase 5, experimento isolado - ver README).

Marca, numa grade de ocupacao, a posicao ATUAL de cada pessoa rastreada
(disco de raio `raio_pessoa`) e, opcionalmente, a posicao PREVISTA dali a
`horizonte_predicao_s` segundos (projetando a velocidade atual) com um
valor menor - "risco", nao bloqueio total. Isso ainda NAO alimenta o
Nav2 de verdade (ver README - essa e a 2a etapa, depois de validar isto
isoladamente) - por enquanto so publica um `OccupancyGrid` pra visualizar
no RViz junto do costmap real.

Pure Python/numpy, sem ROS - testavel sem subir nada.
"""
import numpy as np

LIVRE = 0
OCUPADO = 100
DESCONHECIDO = -1


def grade_vazia(largura_m, altura_m, resolucao):
    """Cria uma grade (linhas, colunas) toda LIVRE, do tamanho dado em metros."""
    colunas = max(1, int(round(largura_m / resolucao)))
    linhas = max(1, int(round(altura_m / resolucao)))
    return np.full((linhas, colunas), LIVRE, dtype=np.int16)


def mundo_para_celula(x, y, origem_x, origem_y, resolucao):
    """
    Posicao (x, y) do mundo, convertida pra (linha, coluna) da grade.

    `+ 1e-9` antes do floor: erro de ponto flutuante na divisao (ex.:
    `(1.2-1.0)/0.1 == 0.19999999999999973`) pode jogar um valor exatamente
    na borda de uma celula pra celula ANTERIOR por engano - mesma familia
    de bug que `comparador.py` ja documentou pra agrupamento de frames.
    """
    coluna = int(np.floor((x - origem_x) / resolucao + 1e-9))
    linha = int(np.floor((y - origem_y) / resolucao + 1e-9))
    return linha, coluna


def marcar_disco(grade, origem_x, origem_y, resolucao, x, y, raio_m, valor):
    """
    Marca as celulas dentro de `raio_m` de (x, y) com `valor`, sem apagar o resto.

    Nunca REBAIXA uma celula ja marcada com um valor mais alto (ex.: nao
    deixa a posicao PREVISTA de uma pessoa sobrescrever a posicao ATUAL
    de outra, caso as duas caiam na mesma celula) - usa o maximo entre o
    que ja estava la e o novo valor.
    """
    linhas, colunas = grade.shape
    raio_celulas = max(1, int(round(raio_m / resolucao)))
    linha_c, coluna_c = mundo_para_celula(x, y, origem_x, origem_y, resolucao)

    for dl in range(-raio_celulas, raio_celulas + 1):
        for dc in range(-raio_celulas, raio_celulas + 1):
            if dl * dl + dc * dc > raio_celulas * raio_celulas:
                continue
            linha, coluna = linha_c + dl, coluna_c + dc
            if 0 <= linha < linhas and 0 <= coluna < colunas:
                grade[linha, coluna] = max(grade[linha, coluna], valor)
    return grade


def grade_de_pessoas(
        tracks, largura_m, altura_m, resolucao, origem_x, origem_y,
        raio_pessoa=0.4, horizonte_predicao_s=0.0, valor_previsto=50):
    """
    Monta a grade do zero a partir dos tracks confirmados deste instante.

    `tracks`: objetos com `.posicao` (x, y) e `.velocidade` (vx, vy) - o
    mesmo contrato de `Track` (rastreador.py). `horizonte_predicao_s`
    (0 desliga) tambem marca a posicao PREVISTA (posicao + velocidade *
    horizonte) com `valor_previsto` (< `OCUPADO` por padrao).
    """
    grade = grade_vazia(largura_m, altura_m, resolucao)
    for t in tracks:
        x, y = t.posicao
        marcar_disco(grade, origem_x, origem_y, resolucao, x, y, raio_pessoa, OCUPADO)
        if horizonte_predicao_s:
            vx, vy = t.velocidade
            x_prevista = x + vx * horizonte_predicao_s
            y_prevista = y + vy * horizonte_predicao_s
            marcar_disco(
                grade, origem_x, origem_y, resolucao,
                x_prevista, y_prevista, raio_pessoa, valor_previsto)
    return grade

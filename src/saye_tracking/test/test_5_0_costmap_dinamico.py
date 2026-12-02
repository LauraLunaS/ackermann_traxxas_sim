"""Fase 5 (experimento isolado) - grade de ocupacao a partir dos tracks, sem ROS."""
from saye_tracking.costmap_dinamico import (
    DESCONHECIDO, grade_de_pessoas, grade_vazia, LIVRE, marcar_disco, mundo_para_celula,
    OCUPADO, pontos_de_pessoas)


class _TrackFalso:
    def __init__(self, posicao, velocidade=(0.0, 0.0)):
        self.posicao = posicao
        self.velocidade = velocidade


def test_grade_vazia_tem_o_tamanho_certo_e_comeca_livre():
    grade = grade_vazia(largura_m=2.0, altura_m=1.0, resolucao=0.5)

    assert grade.shape == (2, 4)  # (linhas=altura/res, colunas=largura/res)
    assert (grade == LIVRE).all()


def test_mundo_para_celula_converte_posicao_relativa_a_origem():
    linha, coluna = mundo_para_celula(x=1.2, y=0.3, origem_x=1.0, origem_y=0.0, resolucao=0.1)

    assert coluna == 2  # (1.2-1.0)/0.1
    assert linha == 3   # (0.3-0.0)/0.1


def test_marcar_disco_marca_o_centro_e_respeita_o_raio():
    grade = grade_vazia(largura_m=2.0, altura_m=2.0, resolucao=0.1)

    marcar_disco(grade, origem_x=0.0, origem_y=0.0, resolucao=0.1,
                 x=1.0, y=1.0, raio_m=0.2, valor=OCUPADO)

    linha_c, coluna_c = mundo_para_celula(1.0, 1.0, 0.0, 0.0, 0.1)
    assert grade[linha_c, coluna_c] == OCUPADO
    # bem longe do centro (fora do raio) continua livre
    assert grade[0, 0] == LIVRE


def test_marcar_disco_nao_sai_dos_limites_da_grade():
    grade = grade_vazia(largura_m=1.0, altura_m=1.0, resolucao=0.5)

    # centro bem na borda - nao deve lancar excecao nem dar erro de indice
    marcar_disco(grade, origem_x=0.0, origem_y=0.0, resolucao=0.5,
                 x=0.0, y=0.0, raio_m=1.0, valor=OCUPADO)

    assert grade.shape == (2, 2)  # ainda consistente


def test_marcar_disco_nunca_rebaixa_uma_celula_ja_marcada_mais_alto():
    grade = grade_vazia(largura_m=1.0, altura_m=1.0, resolucao=0.1)
    marcar_disco(grade, 0.0, 0.0, 0.1, x=0.5, y=0.5, raio_m=0.1, valor=OCUPADO)

    marcar_disco(grade, 0.0, 0.0, 0.1, x=0.5, y=0.5, raio_m=0.1, valor=50)

    linha_c, coluna_c = mundo_para_celula(0.5, 0.5, 0.0, 0.0, 0.1)
    assert grade[linha_c, coluna_c] == OCUPADO  # nao caiu pra 50


def test_grade_de_pessoas_marca_a_posicao_atual_de_cada_track():
    tracks = [_TrackFalso(posicao=(1.0, 1.0)), _TrackFalso(posicao=(3.0, 3.0))]

    grade = grade_de_pessoas(
        tracks, largura_m=5.0, altura_m=5.0, resolucao=0.1,
        origem_x=0.0, origem_y=0.0, raio_pessoa=0.2)

    for x, y in [(1.0, 1.0), (3.0, 3.0)]:
        linha, coluna = mundo_para_celula(x, y, 0.0, 0.0, 0.1)
        assert grade[linha, coluna] == OCUPADO


def test_grade_de_pessoas_sem_horizonte_nao_marca_posicao_prevista():
    tracks = [_TrackFalso(posicao=(1.0, 1.0), velocidade=(10.0, 0.0))]

    grade = grade_de_pessoas(
        tracks, largura_m=10.0, altura_m=5.0, resolucao=0.1,
        origem_x=0.0, origem_y=0.0, raio_pessoa=0.2, horizonte_predicao_s=0.0)

    # se a previsao estivesse ligada, x=1+10*algo apareceria marcado - nao deve
    linha, coluna = mundo_para_celula(6.0, 1.0, 0.0, 0.0, 0.1)
    assert grade[linha, coluna] == LIVRE


def test_grade_de_pessoas_com_horizonte_marca_posicao_prevista_como_risco():
    tracks = [_TrackFalso(posicao=(1.0, 1.0), velocidade=(5.0, 0.0))]

    grade = grade_de_pessoas(
        tracks, largura_m=10.0, altura_m=5.0, resolucao=0.1,
        origem_x=0.0, origem_y=0.0, raio_pessoa=0.2,
        horizonte_predicao_s=1.0, valor_previsto=50)

    # posicao atual: ocupado total
    linha_atual, coluna_atual = mundo_para_celula(1.0, 1.0, 0.0, 0.0, 0.1)
    assert grade[linha_atual, coluna_atual] == OCUPADO
    # posicao prevista (1 + 5*1 = 6, 1): so risco, nao bloqueio total
    linha_prev, coluna_prev = mundo_para_celula(6.0, 1.0, 0.0, 0.0, 0.1)
    assert grade[linha_prev, coluna_prev] == 50


def test_grade_de_pessoas_previsao_nao_rebaixa_posicao_atual_de_outra_pessoa():
    # pessoa B esta exatamente onde a previsao da pessoa A cairia
    tracks = [
        _TrackFalso(posicao=(1.0, 1.0), velocidade=(5.0, 0.0)),  # previsao cai em (6,1)
        _TrackFalso(posicao=(6.0, 1.0), velocidade=(0.0, 0.0)),
    ]

    grade = grade_de_pessoas(
        tracks, largura_m=10.0, altura_m=5.0, resolucao=0.1,
        origem_x=0.0, origem_y=0.0, raio_pessoa=0.2,
        horizonte_predicao_s=1.0, valor_previsto=50)

    linha, coluna = mundo_para_celula(6.0, 1.0, 0.0, 0.0, 0.1)
    assert grade[linha, coluna] == OCUPADO  # continua ocupado de verdade, nao cai pra 50


def test_desconhecido_exportado_para_uso_externo():
    assert DESCONHECIDO == -1


# --- pontos_de_pessoas (Fase 5.2 - fonte sintetica pro ObstacleLayer) ---
def test_pontos_de_pessoas_inclui_o_centro_e_o_anel():
    tracks = [_TrackFalso(posicao=(2.0, 3.0))]

    pontos = pontos_de_pessoas(tracks, raio_pessoa=1.0, n_pontos_anel=4)

    assert (2.0, 3.0, 0.0) in pontos  # centro
    assert len(pontos) == 1 + 4  # centro + anel
    # anel de 4 pontos num raio de 1.0 cai nos 4 "polos" cardinais
    xs_ys = {(round(x, 6), round(y, 6)) for x, y, _ in pontos[1:]}
    assert (3.0, 3.0) in xs_ys  # +x
    assert (2.0, 4.0) in xs_ys  # +y


def test_pontos_de_pessoas_sem_horizonte_nao_duplica_pontos():
    tracks = [_TrackFalso(posicao=(0.0, 0.0), velocidade=(5.0, 0.0))]

    pontos = pontos_de_pessoas(
        tracks, raio_pessoa=0.4, n_pontos_anel=8, horizonte_predicao_s=0.0)

    assert len(pontos) == 1 + 8  # so a posicao atual, nenhum ponto previsto


def test_pontos_de_pessoas_com_horizonte_duplica_pra_posicao_prevista():
    tracks = [_TrackFalso(posicao=(0.0, 0.0), velocidade=(2.0, 0.0))]

    pontos = pontos_de_pessoas(
        tracks, raio_pessoa=0.4, n_pontos_anel=8, horizonte_predicao_s=1.0)

    assert len(pontos) == 2 * (1 + 8)  # atual + prevista
    assert (2.0, 0.0, 0.0) in pontos  # centro previsto (0 + 2*1)


def test_pontos_de_pessoas_junta_varios_tracks():
    tracks = [_TrackFalso(posicao=(0.0, 0.0)), _TrackFalso(posicao=(5.0, 5.0))]

    pontos = pontos_de_pessoas(tracks, raio_pessoa=0.3, n_pontos_anel=6)

    assert len(pontos) == 2 * (1 + 6)

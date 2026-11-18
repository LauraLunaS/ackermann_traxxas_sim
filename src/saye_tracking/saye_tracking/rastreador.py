"""
O laco do rastreador OC-SORT 3D (Fase 3, submodulo 3.6).

Junta os submodulos 3.1-3.5 no ciclo completo, chamado uma vez por
mensagem de deteccoes 3D:

  1. PREDICT   - todo track (qualquer estado) avanca ate `tempo_atual`
  2. ASSOCIATE - 1o turno: tracks TENTATIVO/CONFIRMADO (que ainda confiam
                 na previsao do Kalman) casam com as deteccoes por
                 distancia + OCM (3.3+3.4)
  3. RECOVER   - 2o turno (OCR+ORU, 3.5, com gate adaptativo + OCM desde a
                 4.8): tracks PERDIDOS (de antes desta rodada OU que
                 acabaram de ficar perdidos no turno 1) tentam casar com as
                 deteccoes que sobraram, pela ULTIMA OBSERVACAO REAL, com
                 gate escalado pelo tempo perdido (nao o `gate_distancia`
                 cheio) e custo de direcao; quem casa e re-atualizado pela
                 trajetoria virtual
  4. UPDATE/MANAGE - deteccoes que sobraram de tudo viram tracks novos
                 (TENTATIVO), MENOS as que estao muito perto demais de um
                 track que acabou de ser atualizado nesta mesma rodada
                 (supressao de duplicata, 4.7 - ver docstring mais abaixo);
                 tracks que passaram da tolerancia (3.2) sao apagados
  5. PUBLISH   - devolve os tracks CONFIRMADOS (os outros nao sao "reais"
                 o bastante pra reportar pra fora ainda)

Sem ROS.
"""
import numpy as np

from saye_tracking.associacao import associar
from saye_tracking.ocm import custo_direcao
from saye_tracking.recuperacao import reatualizar_trajetoria_virtual, recuperar_perdidos
from saye_tracking.track import EstadoTrack, Track


class Rastreador3D:
    """Mantem uma populacao de Tracks e os atualiza a cada rodada de deteccoes."""

    def __init__(self, gate_distancia=0.4, peso_ocm=1.0, n_passos_oru=5,
                 raio_supressao_duplicata=0.5, velocidade_maxima_esperada=0.35,
                 margem_gate_recuperacao=0.1, gate_maximo_recuperacao=None,
                 gate_distancia_tentativo=None,
                 **kwargs_track):
        self.tracks = []
        # 4.8: o `gate_distancia` original (1.5m) era maior que a MENOR
        # distancia real entre 2 pessoas distintas na cena de validacao
        # (atores.yaml): pessoa_2-pessoa_3 ficam so 0.5m uma da outra em
        # certos pontos, pessoa_1-pessoa_2 chegam a 1.0m. Isso deixava o
        # turno 1 (associacao normal, nao so o OCR) casar DIRETO a previsao
        # de um track com a deteccao de OUTRA pessoa sempre que elas
        # estivessem a menos de 1.5m - confirmado ao vivo (gravacao de
        # 97.4s). Uma 1a reducao pra 0.5m (= exatamente a menor distancia
        # real) ainda deixava passar: a troca nao acontecia mais num salto
        # unico, mas em varios passos pequenos (cada um dentro do gate),
        # ainda trocando de pessoa de forma gradual perto do ponto de
        # menor distancia. Reduzido pra 0.4m - ESTRITAMENTE abaixo dos
        # 0.5m, suficiente mesmo que o Hungaro tente encadear passos
        # pequenos - e ainda bem acima do deslocamento esperado entre 2
        # deteccoes consecutivas (velocidade real <=0.3m/s a ~10-20Hz) +
        # ruido de projecao.
        self.gate_distancia = gate_distancia
        # gate do turno 1 (associacao normal) especifico pra track TENTATIVO
        # (so 1 observacao real ainda) - por padrao, IGUAL a gate_distancia
        # (sem mudanca de comportamento). Motivacao (achado no KITTI, cenas
        # com carro andando e muita gente entrando no quadro): um track
        # recem-criado ainda nao tem velocidade estimada confiavel (1 so
        # observacao), entao a previsao do Kalman pro proximo frame pode
        # errar mais que o deslocamento real da pessoa - e como TENTATIVO
        # nunca passa pelo OCR (turno 2, so pra track que ja foi
        # CONFIRMADO/PERDIDO), um erro de previsao aqui nao tem 2a chance:
        # o track fica orfao, a deteccao sobra e vira um track NOVO -
        # varias rodadas disso em sequencia trocam o id visivel da mesma
        # pessoa varias vezes nos 1os instantes dela em cena. Diferente do
        # `margem_gate_recuperacao` (testado e descartado pra esse mesmo
        # tipo de problema): aquele afeta a RECUPERACAO de qualquer track
        # perdido (incluindo gente ja estabelecida, onde alargar o gate
        # aumenta o risco de roubar a deteccao de um VIZINHO real proximo -
        # ver README); este afeta SO o turno 1 e SO track com 1 observacao
        # so, uma janela de risco bem mais estreita.
        self.gate_distancia_tentativo = (
            gate_distancia if gate_distancia_tentativo is None else gate_distancia_tentativo)
        self.peso_ocm = peso_ocm
        self.n_passos_oru = n_passos_oru
        # ver docstring de `recuperacao.recuperar_perdidos` - o gate da
        # recuperacao (OCR) escala com o tempo perdido em vez de usar sempre
        # `gate_distancia` cheio, pra nao "recuperar" um track com a
        # deteccao de OUTRA pessoa que por acaso esta por perto. Valor tem
        # que ficar ACIMA da pessoa mais rapida de `atores.yaml` (pessoa_1,
        # 0.3 m/s) - um valor de 0.25 (usado antes do 4.9) deixava o gate
        # de recuperacao da pessoa_1 pequeno demais pra ela mesma, e o
        # Kalman ocasionalmente travava com velocidade quase zero apos
        # qualquer gap breve, sem recuperar a oscilacao real - resultado
        # dependia de sorte de timing entre rodadas do MESMO combo de
        # teste (MOTA variando de -0.14 a 0.55).
        self.velocidade_maxima_esperada = velocidade_maxima_esperada
        self.margem_gate_recuperacao = margem_gate_recuperacao
        # Item 5 (investigacao pos-correcao de movimentacao): o TETO do
        # gate de recuperacao reusava `gate_distancia` (0.4) direto - isso
        # CAPAVA a formula que cresce com o tempo perdido antes dela fazer
        # qualquer efeito (0.35 m/s * tempo_perdido + 0.1 ja passa de 0.4
        # com so ~0.86s perdido), escondendo o beneficio de aumentar
        # `tolerancia_perdido_segundos`. Confirmado num sweep ao vivo: so
        # aumentar a tolerancia (1.5->5.0s) reduziu trocas de id mas NAO
        # melhorou MOTA/IDF1 - o track so ficava "pendurado" PERDIDO por
        # mais tempo sem conseguir ser recuperado (mais misses), porque o
        # teto de 0.4m ja rejeitava a deteccao real antes mesmo do tempo
        # extra fazer diferenca. Teto agora DESACOPLADO de `gate_distancia`
        # (que seguem servindo so o turno normal, de alta frequencia):
        # por padrao, o maior deslocamento que um objeto a `velocidade_
        # maxima_esperada` faria ANTES do proprio track ser apagado por
        # tempo (`tolerancia_perdido_segundos`) - cobre qualquer
        # recuperacao legitima dentro da janela que o track ja teria
        # sobrevivido de qualquer jeito, nem mais nem menos (nao e "o
        # quanto maior, melhor": um teto maior tambem aumenta o risco de
        # casar com uma pessoa DIFERENTE que por acaso esteja por perto -
        # o custo de direcao do OCM, abaixo, e o que ajuda a desambiguar
        # nesse caso).
        tolerancia_perdido = kwargs_track.get('tolerancia_perdido_segundos', 1.5)
        self.gate_maximo_recuperacao = (
            gate_maximo_recuperacao if gate_maximo_recuperacao is not None
            else velocidade_maxima_esperada * tolerancia_perdido + margem_gate_recuperacao)
        # 4.7: raio (m) abaixo do qual uma deteccao sem par NAO abre track
        # novo, se estiver perto demais de um track ja atualizado nesta
        # mesma rodada - ver `_filtrar_duplicatas` abaixo. Tem que ser bem
        # menor que `gate_distancia` (senao sufocaria gente de verdade perto
        # uma da outra); a largura de uma pessoa (~0.3-0.5m) e a referencia.
        self.raio_supressao_duplicata = raio_supressao_duplicata
        self._kwargs_track = kwargs_track  # min_hits_confirmar, tolerancias, etc

    # ------------------------------------------------------------------
    def processar(self, deteccoes_xy, tempo_atual):
        """Roda 1 ciclo completo; retorna a lista de tracks CONFIRMADOS."""
        deteccoes_xy = np.asarray(deteccoes_xy, dtype=np.float64).reshape(-1, 2)

        for t in self.tracks:
            t.prever(tempo_atual)

        elegiveis = [t for t in self.tracks if t.estado != EstadoTrack.PERDIDO]
        ja_perdidos = [t for t in self.tracks if t.estado == EstadoTrack.PERDIDO]

        # --- turno 1: associacao normal (previsao + OCM) -----------------
        if elegiveis:
            predicoes = np.array([t.posicao for t in elegiveis])
            momentum = [t.direcao_momentum() for t in elegiveis]
            penal = custo_direcao(predicoes, deteccoes_xy, momentum, peso=self.peso_ocm)
            gates1 = np.array([
                self.gate_distancia_tentativo if t.estado == EstadoTrack.TENTATIVO
                else self.gate_distancia
                for t in elegiveis])
            matches1, sem_track1, sem_det1 = associar(
                predicoes, deteccoes_xy, gates1, custo_extra=penal)
        else:
            matches1, sem_track1, sem_det1 = [], [], list(range(len(deteccoes_xy)))

        for it, idet in matches1:
            elegiveis[it].observar(deteccoes_xy[idet], tempo_atual)
        for it in sem_track1:
            elegiveis[it].marcar_nao_observado()

        # --- turno 2: OCR + ORU (tracks perdidos, de antes ou de agora) --
        perdidos_para_ocr = ja_perdidos + [
            elegiveis[i] for i in sem_track1
            if elegiveis[i].estado == EstadoTrack.PERDIDO
        ]
        deteccoes_sobrando = deteccoes_xy[sem_det1]

        if perdidos_para_ocr and len(deteccoes_sobrando):
            matches2, _, sem_det2 = recuperar_perdidos(
                perdidos_para_ocr, deteccoes_sobrando, tempo_atual,
                gate_max_distancia=self.gate_maximo_recuperacao,
                velocidade_maxima_esperada=self.velocidade_maxima_esperada,
                margem_gate=self.margem_gate_recuperacao,
                peso_ocm=self.peso_ocm)
        else:
            matches2, sem_det2 = [], list(range(len(deteccoes_sobrando)))

        for it, idet_local in matches2:
            reatualizar_trajetoria_virtual(
                perdidos_para_ocr[it], deteccoes_sobrando[idet_local],
                tempo_atual, n_passos=self.n_passos_oru)

        # --- deteccoes que sobraram de tudo -> tracks novos --------------
        indices_sobrando_final = [sem_det1[j] for j in sem_det2]

        tracks_atualizados_agora = (
            [elegiveis[it] for it, _ in matches1]
            + [perdidos_para_ocr[it] for it, _ in matches2]
        )
        indices_sobrando_final = self._filtrar_duplicatas(
            indices_sobrando_final, deteccoes_xy, tracks_atualizados_agora)

        for idet in indices_sobrando_final:
            self.tracks.append(
                Track(tuple(deteccoes_xy[idet]), tempo_atual, **self._kwargs_track))

        # --- apaga quem passou da tolerancia ------------------------------
        self.tracks = [t for t in self.tracks if not t.deve_ser_apagado(tempo_atual)]

        return self.tracks_confirmados()

    def tracks_confirmados(self):
        return [t for t in self.tracks if t.estado == EstadoTrack.CONFIRMADO]

    # ------------------------------------------------------------------
    def _filtrar_duplicatas(self, indices_sobrando, deteccoes_xy, tracks_atualizados_agora):
        """
        Submodulo 4.7 - supressao de duplicata.

        Motivacao (analise da Fase 4.6 com 3 pessoas reais andando): quando
        duas pessoas passam perto uma da outra (ex.: cruzamento de
        caminhos), a deteccao/projecao 3D ocasionalmente gera uma SEGUNDA
        deteccao da MESMA pessoa (silhueta particionada, sobreposicao
        momentanea das duas, ou a troca de quadro do "flipbook" de
        caminhada) a poucos centimetros de onde a deteccao "boa" dela
        acabou de casar com o track existente. Como o laco normal so cria
        track novo pra deteccao SEM par, essa segunda deteccao sobra e
        nasce como um track TENTATIVO novo, bem em cima do track que ja
        existe - o id fantasma (ex.: ids 102/104/105 observados na analise,
        todos a <20cm de um track recem-atualizado no mesmo ciclo).

        Por isso: antes de deixar uma deteccao sem par abrir track novo,
        se ela estiver a `raio_supressao_duplicata` metros ou menos de
        algum track que JA foi atualizado (observado) nesta mesma rodada,
        ela e descartada (tratada como duplicata, nao como objeto novo).
        So considera tracks atualizados NESTA rodada (nao qualquer track
        parado/perdido antigo) - uma pessoa nova que apareca perto de um
        track velho e sem atualizacao recente deve, sim, poder abrir track
        proprio.
        """
        if not indices_sobrando or not tracks_atualizados_agora:
            return indices_sobrando

        posicoes_atualizadas = np.array([t.posicao for t in tracks_atualizados_agora])
        sobrando_filtrado = []
        for idet in indices_sobrando:
            distancias = np.linalg.norm(posicoes_atualizadas - deteccoes_xy[idet], axis=1)
            if np.min(distancias) > self.raio_supressao_duplicata:
                sobrando_filtrado.append(idet)
        return sobrando_filtrado

# Caso de teste: B0 × E1

## Objetivo
Comparar a B0 com a proposta inicial do artigo (E1), nas mesmas condições e nas mesmas sementes.
O `b0-problema.md` mostra o problema: na B0 cada trator segue o rastro do veículo da frente, e o
corte de curva cresce do T1 ao T4. A hipótese do E1 é que:
- com um trilho único, construído uma só vez a partir do líder, todos os tratores seguem a mesma
  referência e o corte deixa de crescer na fila;
- com o UKF, o erro de estimativa nos sensores de campo cai e o trilho fica limpo.

## Configuração
| Item | B0 | E1 |
|------|----|----|
| Localização | `pose_estimator` | UKF (`ftl_localization`) + relé `gnss_odometry` |
| Seguidor | rastro do veículo da frente | trilho único, montado no T1 |
| Trilho | posições como chegam | amostragem adaptativa + CCMA incremental |

O resto é igual para os dois: pickup (líder) + 4 tratores a 10 m, o líder percorre a rota do
mundo a 10,8 km/h, mundos de 90°, 60° e 30°, sensores c0 (nominais) e de campo (c0 + IMU `mems` +
odometria `field`), sementes 1, 2 e 3. São 2 casos × 3 mundos × 2 condições × 3 sementes = 36
execuções. A semente fixa o sorteio dos sensores, então a B0 e o E1 recebem os mesmos erros e a
comparação é pareada (ver `b0-problema.md`).

## O que se mede
O caminho de cada veículo é a pose real do simulador, comparada com a rota ideal do mundo:
- nas retas, o erro lateral à rota (`route_lateral_rmse`);
- nas curvas, o corte de curva (`route_corner_cut`), o maior desvio para dentro;
- na volta, o erro da estimativa de posição (`estimation_rmse`), a pose estimada contra a real.

## Resultados (campanha de 25 e 26/11/2026)
As 36 execuções completaram a volta. O E1 rodou com o ftl 8dad12e e a B0 com o f9b324d (as duas
voltas refeitas, com o 8dad12e). Entre os dois commits só mudou o código do trilho, que a B0 não
usa. Duas voltas da B0 (60°, c0, sementes 2 e 3) foram refeitas porque rodaram 7–13% mais
devagar que as outras, provavelmente por outro processo disputando a CPU; as métricas delas eram
iguais às da semente 1. Na repetição, as duas ficaram presas na partida por falha de descoberta
do DDS (o líder não recebeu o estado de um trator) e rodaram de novo num domínio ROS isolado. A
razão tempo simulado / tempo de parede ficou em 0,46 em todas as voltas da B0 e entre 0,42 e
0,44 em todas as do E1.

Corte de curva médio das 4 curvas, em m, com o intervalo de confiança de 95% das 3 sementes:

| Mundo, sensores | Caso | Líder | T1 | T2 | T3 | T4 |
|-----------------|------|-------|----|----|----|----|
| 90°, c0 | B0 | 0,02 | 0,18 ± 0,00 | 0,31 ± 0,01 | 0,42 ± 0,01 | 0,53 ± 0,01 |
| 90°, c0 | E1 | 0,02 | 0,19 ± 0,03 | 0,19 ± 0,00 | 0,19 ± 0,03 | 0,18 ± 0,01 |
| 90°, campo | B0 | 0,02 | 0,28 ± 0,56 | 0,34 ± 0,17 | 0,44 ± 0,11 | 0,58 ± 0,24 |
| 90°, campo | E1 | 0,02 | 0,20 ± 0,01 | 0,20 ± 0,03 | 0,20 ± 0,01 | 0,19 ± 0,01 |
| 60°, c0 | B0 | 0,02 | 0,15 ± 0,00 | 0,27 ± 0,00 | 0,37 ± 0,00 | 0,46 ± 0,01 |
| 60°, c0 | E1 | 0,02 | 0,17 ± 0,02 | 0,17 ± 0,01 | 0,17 ± 0,01 | 0,17 ± 0,01 |
| 60°, campo | B0 | 0,02 | 0,21 ± 0,01 | 0,32 ± 0,15 | 0,43 ± 0,09 | 0,52 ± 0,08 |
| 60°, campo | E1 | 0,02 | 0,18 ± 0,02 | 0,17 ± 0,02 | 0,17 ± 0,01 | 0,17 ± 0,01 |
| 30°, c0 | B0 | 0,02 | 0,14 ± 0,01 | 0,25 ± 0,01 | 0,34 ± 0,00 | 0,42 ± 0,01 |
| 30°, c0 | E1 | 0,02 | 0,15 ± 0,01 | 0,15 ± 0,03 | 0,15 ± 0,00 | 0,15 ± 0,01 |
| 30°, campo | B0 | 0,02 | 0,18 ± 0,13 | 0,33 ± 0,04 | 0,43 ± 0,07 | 0,54 ± 0,03 |
| 30°, campo | E1 | 0,02 | 0,15 ± 0,02 | 0,15 ± 0,02 | 0,15 ± 0,02 | 0,15 ± 0,02 |

Média dos 4 tratores nos 3 mundos (9 execuções por linha), em m:

| Métrica | B0, c0 | E1, c0 | B0, campo | E1, campo |
|---------|--------|--------|-----------|-----------|
| Corte de curva | 0,32 | 0,17 | 0,38 | 0,18 |
| Erro nas retas (RMSE) | 0,088 | 0,057 | 0,125 | 0,057 |
| Erro de estimativa (RMSE) | 0,19 | 0,04 | 1,28 | 0,07 |

- **A cascata some.** No E1, o corte do T4 é igual ao do T1 (0,15–0,20 m) em todos os mundos e nas
  duas condições. Na B0 ele quase triplica do T1 ao T4. No T4, o E1 corta de 2,7 a 3,6 vezes
  menos.
- **O T1 corta o mesmo nos dois casos.** O corte que sobra no E1 é o do próprio seguidor
  (*pure pursuit* com *lookahead*), que o T1 já tem na B0. O trilho único tira o acúmulo, não o
  corte de cada trator. Essa é a parte que fica para as próximas etapas.
- **Com c0 o efeito já aparece inteiro.** Com sensores quase ideais, a estimativa da B0 já é boa
  (0,19 m), e mesmo assim o corte do T4 cai de 0,42–0,53 para 0,15–0,19 m. O ganho no corte vem do
  trilho, e não da localização.
- **Nos sensores de campo o UKF segura a estimativa.** O erro de estimativa da B0 vai a 1,28 m e
  o intervalo entre sementes fica largo. No E1 ele fica em 0,07 m, e o corte e o erro nas retas
  são os mesmos do c0.

## Correções do E1 durante a campanha
O E1 rodou três vezes. As duas primeiras mostraram falhas do próprio E1, corrigidas antes da
campanha final (a B0 não mudou):
1. **Rampa sem acúmulo** (ftl 13c4cf2). Um trator cujo controlador subiu tarde acumulava comando
   parado e depois arrancava a 11 m/s. O comando agora fica limitado à velocidade medida mais
   `max_lead` (1 m/s).
2. **Trilho sem ré** (ftl 749b175). Na arrancada, o UKF às vezes faz a estimativa do líder recuar
   alguns metros. Uma vez (30°, campo, semente 1) o recuo foi de 4,8 m: o trilho dobrou sobre si
   mesmo e o T1 parou na dobra. Posições mais de `max_back` (0,5 m) atrás da última aceita agora
   ficam fora do trilho.

## Resultados esperados
- `cmp_paths.pdf`: o desvio para dentro da curva ao longo da rota, na 1ª curva de 90° em campo,
  semente 1: (a) B0, (b) E1.
- `cmp_lap_p90.pdf`, `cmp_lap_p60.pdf` e `cmp_lap_p30.pdf`: a volta inteira de cada mundo,
  desenrolada ao longo da rota, semente 1. Cada linha é um caso numa condição (B0 e E1, c0 e
  campo) e mostra o desvio lateral de todos os veículos, positivo para dentro das curvas. Na
  escala do mapa (centenas de metros) um desvio de 0,5 m não aparece; desenrolada, a volta mostra
  as curvas e as retas na escala do erro.
- `cmp_map_p90.pdf`, `cmp_map_p60.pdf` e `cmp_map_p30.pdf`: o caminho de todos os veículos no
  mapa, semente 1, B0 e E1 lado a lado, sensores c0 e de campo. O desvio à rota está ampliado
  (35× a 40×) e as linhas tracejadas marcam ±0,5 m. A ampliação fica abaixo do raio das curvas
  sobre o corte máximo, senão o pico passa do centro do arco e aparece virado para fora; mesmo
  assim, perto das curvas ela encurta o desvio para dentro, e o valor do corte se lê nas
  `cmp_lap`.
- `cmp_error.pdf`: o erro nas retas e o corte nas curvas por posição na fila, B0 e E1, com o
  intervalo de confiança de 95%.
- `cmp_corner_cut.tex` e `cmp_summary.tex`: as tabelas acima.
- Vídeos do Gazebo, B0 e E1 na mesma volta (90°, c0, semente 1), e os vídeos por reprodução da
  v3 (abaixo). Os da v3 ainda têm as faixas no chão; desde o `ftl_viz` o Gazebo não as desenha,
  e a rota ideal e as trajetórias ficam no RViz.

## Como rodar
Na raiz do workspace (`~/dev/ros2`), com nada mais rodando na máquina (uma volta já ocupa os
6 núcleos, e outra carga muda o ritmo da simulação):

```bash
docker/run.sh --no-gui --name comparativa bash -lc \
  "CAMPAIGN=v4 /workspace/src/ftl/docs/experimentos/comparativa.sh"
```

Para ver uma execução no RViz (rota ideal, trajetória recebida e real de cada trator), ao vivo
ou pelo bag, use o `ftl_viz` (seção do `README.md`). Ele desenha a trajetória enviada pela pickup
e a executada por cada veículo, na antena, e um painel com o erro decomposto de cada trator
(ideal>receb, receb>exec, ideal>exec), no instante e em RMS.

Cada campanha é uma versão em `experiments/v<n>/`: `CAMPAIGN` é obrigatório e dá a pasta. O
resultado do artigo está em `experiments/v2`, e a mesma campanha, refeita após as melhorias de
desempenho, em `experiments/v3`; o índice das versões é o `experiments/README.md`.

`CASE_LIST`, `WORLDS`, `CONDS` e `SEEDS` restringem a campanha (por exemplo, `CASE_LIST=e1
WORLDS=60 CONDS=c0 SEEDS=2,3`). A análise e as figuras, no contêiner:

```bash
ros2 run ftl_analysis analyze /workspace/experiments/v2 \
  --out /workspace/experiments/v2/analysis --reasons done
cd /workspace/experiments && python3 /workspace/src/ftl/docs/experimentos/comparativa-figuras.py \
  v2 --out v2/figuras
```

As figuras da volta inteira leem os bags de 12 voltas e levam uns 15 minutos; `--seed` escolhe
a semente delas.

O vídeo do E1 sai do mesmo script da B0:

```bash
NAME=tmp/e1_video EXTRA='ftl.localization=ukf ftl.follower=trail' docker/run.sh --name e1-video \
  bash -lc /workspace/src/ftl/docs/experimentos/b0-gazebo-video.sh
```

### Vídeo por reprodução do bag

Os vídeos acima rodam uma volta com o cliente gráfico aberto e a captura da tela ao lado, e
essa carga muda o ritmo da simulação que está sendo gravada. O vídeo por reprodução roda
depois da campanha, sobre uma execução já terminada, e nada dele roda ao lado da simulação
medida.
- **Como funciona:** o `gazebo-replay-video.sh` sobe o mesmo comboio da execução num Gazebo à
  parte, com a física pausada. O `gazebo-replay-video.py` põe cada veículo, quadro a quadro, na
  pose real gravada no bag (`/ground_truth/<veículo>/pose`), pelo serviço `set_pose_vector`.
- **O que isso garante:** o vídeo mostra exatamente a execução que as métricas medem e anda no
  tempo real da simulação, seja qual for o RTF com que ela rodou.
- **Câmera, sem faixas:** a câmera segue o `tractor_3` de cima, a 26 m (`--target` e
  `--height`). O Gazebo não desenha faixas no chão: criar os modelos delas a cada segundo
  congelava o vídeo. A rota ideal e as trajetórias ficam no RViz (`ftl_viz`), que lê o mesmo bag.
- **Limitação:** as rodas não giram nem esterçam, porque só a pose do chassi é reproduzida.

```bash
docker/run.sh --name replay-video bash -lc "/workspace/src/ftl/docs/experimentos/\
gazebo-replay-video.sh experiments/v3/e1_p90_c0/1 experiments/v3/videos/e1_p90_c0"
```

Os dois argumentos são a pasta da execução e a dos vídeos, relativas ao workspace; os seguintes
vão ao `.py` (`--curves 0,1`, o padrão, `--target`, `--height`, `--speed`). Cada curva vira um
`curve_<n>.mp4`, do líder 30 m antes da entrada até 60 m depois da saída.

Os vídeos da v3 gerados assim (`experiments/v3/videos/…`) foram apagados em 02/12; o comando
acima os refaz.

### Vídeo do comboio com o erro (`layout-video.sh`)

O jeito recomendado de fazer os vídeos. Também roda depois da campanha, só do bag: o replay do
Gazebo acima à esquerda e, à direita, a vista de cima do comboio, o desvio de cada trator em
relação ao caminho da pickup (em cm, ao longo da rota) e a tabela com o desvio agora, o RMS e o
máximo de cada trator (README, seção `ftl_viz`). A pickup gera a rota: a referência é o caminho
que ela executou.

```bash
docker/run.sh --name layout-video bash -lc "/workspace/src/ftl/docs/experimentos/\
layout-video.sh experiments/v3/e1_p90_field/1 experiments/tmp/layout/e1_p90_field"
```

Opções: `--curves 0,1`, `--target tractor_3` e `--height 45`. Saída:
`gazebo/curve_<n>.{mp4,yaml}`, `layout_<n>.mp4` e `layout.mp4`.

Para assistir ao vivo com a mesma visão, `VIEW=layout` no `gazebo-gui.sh` roda o Gazebo sem
janela e abre o RViz com o `layout_rviz` (README, seção `ftl_viz`): fluido, e o RTF fica em 0,79
contra 0,82 sem nada aberto. `VIEW=layout-mpl` abre a janela matplotlib do `layout_live`, que
trava (4–5 quadros por segundo) e deixa o RTF em 0,74.

### Vídeo com o OBS

> **Não recomendado** (02/12/2026): gravar com o OBS custa 13–20% do RTF e a captura de janela
> (xcomposite) sai branca no Gazebo. O que foi feito, as armadilhas e a tabela do RTF estão em
> `obs.md`; use o `layout-video.sh`. O passo a passo abaixo fica como registro.

Para um vídeo ilustrativo, mais liso que o da reprodução, grava-se a tela de uma execução à
parte, com o cliente gráfico aberto. Ela não é nenhuma execução da campanha e não grava bag. O
cliente gráfico deixa a simulação mais lenta, mas o comportamento do comboio é o mesmo, porque o
controle anda no tempo simulado.

1. **Instalar o OBS** (uma vez, no host): `sudo apt install obs-studio`.
2. **Configurar a gravação** (uma vez), em *Configurações*:
   - *Saída* → modo *Avançado* → aba *Gravação*: formato `mkv` (não perde o arquivo se o OBS
     fechar no meio; *Arquivo* → *Remux* converte para `mp4` depois), codificador
     *NVIDIA NVENC H.264* (a placa de vídeo comprime, sem tirar processador do Gazebo), controle
     de taxa *CQP*, nível 20.
   - *Vídeo*: resolução base e de saída 1920×1080, 30 FPS.
   - *Atalhos*: uma tecla para *Iniciar gravação* e outra para *Parar gravação*.
3. **Abrir o caso**, na raiz do workspace e sem mais nada pesado rodando:
   ```bash
   docker/run.sh --name sim-gui bash -lc \
     "/workspace/src/ftl/docs/experimentos/gazebo-gui.sh e1 90 c0"
   ```
   Argumentos: caso (`b0` ou `e1`), mundo (`90`, `60` ou `30`), condição (`c0` ou `field`),
   semente (padrão 1) e alvo da câmera (padrão `tractor_3`; `none` deixa a câmera livre). Quando
   o comboio aparece, o script põe a câmera seguindo o alvo de cima, a 26 m, e escreve
   `câmera seguindo tractor_3`.
4. **Capturar a janela**: em *Fontes*, **+** → *Captura de janela (Xcomposite)* → janela
   *Gazebo Sim*. Botão direito na fonte → *Transformar* → *Ajustar à tela* (Ctrl+F). Para
   cortar os painéis laterais, *Transformar* → *Editar transformação* → *Corte*.
5. **Gravar**: o líder leva ~1 min até a primeira curva e a volta ~8 min de tempo simulado
   (mais em tempo de relógio). Inicie a gravação um pouco antes da curva e pare depois da saída.
   O vídeo fica na pasta de *Gravação* do OBS (por padrão, `~/Vídeos`).
6. **Fechar**: `docker stop sim-gui`. Fechar só a janela não para a simulação.

O vídeo anda no ritmo da simulação com a tela aberta, mais devagar que o tempo real: o RTF
oscila entre ~0,5 e ~0,8. Para chegar perto do tempo real, acelere na edição, por exemplo
`ffmpeg -i in.mp4 -filter:v "setpts=0.7*PTS" -an out.mp4`; como o RTF não é constante, a
velocidade fica aproximada. Quando o vídeo precisa ser exatamente a execução medida, no tempo
real, use a reprodução do bag acima.

# Vídeo com o OBS: o que foi feito e por que não vale a pena

Registro de 02/12/2026. O objetivo era gravar o Gazebo e o RViz lado a lado, durante a
simulação, com o OBS, e medir quanto isso custa no RTF. **Conclusão: não vale a pena.** Gravar a
tela deixa a simulação 13–20% mais lenta e o vídeo não mostra o erro com clareza. Os vídeos
passam a ser montados depois, só do bag, pelo `layout_video` (`layout-video.sh`, ver o
`comparativa.md`), sem custo nenhum para a simulação.

## Resultado: RTF com e sem o OBS

B0 e E1, mundo de 90°, sensores de campo (`gazebo-gui.sh <caso> 90 field`), Gazebo GUI e RViz
abertos nos quatro casos. RTF = tempo simulado (`/clock`) ÷ tempo de relógio, de 30 m antes da
curva 0 até 45 m depois da curva 1 (~75 s simulados), medido pelo `obs/rtf_probe.py`. Uma
execução por célula.

| Caso | Sem OBS | OBS aberto, sem gravar | Gravando, x264 (CPU) | Gravando, NVENC (GPU) |
|---|---|---|---|---|
| B0 | 0,557 | 0,495 | 0,456 | 0,486 |
| E1 | 0,643 | 0,577 | 0,511 | 0,554 |

- **OBS só aberto: −10%.** Mesmo sem gravar, ele captura a tela (pela CPU) para a prévia o
  tempo todo.
- **Codificação:** com x264 a perda total vai a 18–20%; com NVENC (RTX 3060) fica em 13–14%.
- **Ressalva:** na célula "B0, aberto" havia diálogos de erro de gravação abertos na tela (a
  primeira tentativa, ver as armadilhas). A do E1 está limpa.

## Como foi montado

Tudo controlado por script, pelo `obs-websocket` (embutido no OBS 30), com o cliente
`obsws-python` num venv do host (`experiments/tmp/.venv-obs`). Os scripts usados ficam em
`obs/` (rodavam de `experiments/tmp/`):

- `obs/run_case.sh <caso> <rótulo>`: sobe `gazebo-gui.sh <caso> 90 field` com `VIEW=ambos` e
  roda o `rtf_probe.py` dentro do contêiner; a saída do probe vai para
  `experiments/tmp/rtf/<caso>_<rótulo>_probe.log`;
- `obs/rtf_probe.py <saída.yaml> 0,1`: segue `/pickup/route/progress` e `/clock`, escreve
  `curve N: start` e `curve N: rtf X` e grava o RTF por curva e no total;
- `obs/obs_record.py <pasta> <log do probe>`: põe o Gazebo na metade esquerda da tela e o RViz
  na direita, monta a cena (tela de 1920×1080 recortada em duas fontes, canvas 1472×850 a
  30 fps), silencia o áudio e grava entre `start` e `rtf` de cada curva (`curve_<n>.mp4`).

Ordem: abrir o OBS (`obs --minimize-to-tray --disable-shutdown-check &`), rodar o
`run_case.sh` e, em seguida, o `obs_record.py` apontando para o log do probe.

## Armadilhas do OBS 30 (Ubuntu, X11)

- **Websocket:** a configuração fica no `~/.config/obs-studio/global.ini`, seção
  `[OBSWebSocket]` (`ServerEnabled=true`, `ServerPort=4455`, `AuthRequired=false`), não no
  `plugin_config/obs-websocket/config.json` das versões antigas. Editar com o OBS fechado.
  `[General] FirstRun=true` pula o assistente da primeira execução.
- **Captura de janela (xcomposite) não pega o Gazebo:** a janela OpenGL do Gazebo sai branca
  (a do RViz funciona). Também é preciso escolher a janela do aplicativo, não a moldura do
  mutter (classe `mutter-x11-frames`). Saída: capturar a tela (`xshm_input`) e recortar cada
  janela, com elas lado a lado e trazidas à frente; uma notificação na tela entra no vídeo.
- **Perfil pelo websocket não vale até reiniciar:** mudar o codificador por
  `SetProfileParameter` não recria a saída e a gravação falha com "Não foi possível criar o
  arquivo de saída", com um diálogo modal que trava as gravações seguintes. Editar o
  `basic/profiles/<perfil>/basic.ini` com o OBS fechado (`[SimpleOutput] RecEncoder=nvenc` ou
  `x264`) e reabrir. A falha não era do NVENC: ele funciona com a RTX 3060.
- **Áudio:** as fontes de áudio do desktop e do microfone vêm ligadas; silenciar, senão o
  microfone entra no vídeo.
- A pasta de gravação (`SetRecordDirectory`) tem de existir.

## O que mudou depois disso

- O vídeo é montado depois, do bag (`docs/experimentos/layout-video.sh`, comando
  `layout_video`): Gazebo reproduzido à esquerda e, à direita, a vista de cima do comboio, o
  desvio lateral ao longo da rota (o que a pickup envia e o que cada trator executa, em cm) e a
  tabela do erro decomposto. Nada roda ao lado da simulação medida.
- O `convoy_viz` (RViz) continua para olhar ao vivo ou pelo bag, sem gravar.

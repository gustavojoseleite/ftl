"""Grava Gazebo (esquerda) e RViz (direita) com o OBS, guiado pelo rtf_probe.py.

obs_record.py <pasta de saída> <log do rtf_probe>: monta a cena com as duas janelas, e a cada
'curve N: start' do log começa a gravar; a cada 'curve N: rtf' para e renomeia para curve_N.mp4.
Precisa do OBS aberto com o websocket ligado (porta 4455, sem senha).
"""
import re
import subprocess
import sys
import time
from pathlib import Path

import obsws_python as obs

W, H = 1920, 1040
out, log = Path(sys.argv[1]).resolve(), Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)


def window(title):
    while True:
        tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True,
                              text=True).stdout
        for line in tree.splitlines():
            m = re.match(r'\s*(0x[0-9a-f]+) "([^"]*' + re.escape(title) + r'[^"]*)": \("([^"]*)" "([^"]*)"\)', line)
            if m and m.group(3) != 'mutter-x11-frames':
                return m.group(1), m.group(2), m.group(4)
        time.sleep(1.0)


def place():
    from Xlib import X, display
    d = display.Display()
    sw, sh = d.screen().width_in_pixels, d.screen().height_in_pixels
    for title, x in (('Gazebo Sim', 0), ('RViz', sw // 2)):
        win = d.create_resource_object('window', int(window(title)[0], 16))
        win.configure(x=x, y=0, width=sw // 2, height=sh - 40, stack_mode=X.Above)
    d.sync()


# O xcomposite não pega a janela OpenGL do Gazebo: captura a tela (xshm) em duas fontes, uma
# recortada na vista 3D do Gazebo e outra na vista do RViz (tela 1920x1080, janelas lado a lado).
CROPS = {'tela': (0, {'cropLeft': 66, 'cropRight': 1310, 'cropTop': 230, 'cropBottom': 0}),
         'tela_rviz': (544, {'cropLeft': 976, 'cropRight': 16, 'cropTop': 150,
                             'cropBottom': 80})}
place()
time.sleep(3.0)
client = obs.ReqClient(host='localhost', port=4455, timeout=10)
client.set_video_settings(30, 1, 1472, 850, 1472, 850)
try:
    client.create_scene('lado_a_lado')
except Exception:
    pass
client.set_current_program_scene('lado_a_lado')
for name, (x, crop) in CROPS.items():
    try:
        client.create_input('lado_a_lado', name, 'xshm_input',
                            {'screen': 0, 'show_cursor': False}, True)
    except Exception:
        pass
    item = client.get_scene_item_id('lado_a_lado', name).scene_item_id
    client.set_scene_item_enabled('lado_a_lado', item, True)
    client.set_scene_item_transform('lado_a_lado', item, dict(
        crop, positionX=x, positionY=0, boundsType='OBS_BOUNDS_NONE', scaleX=1, scaleY=1))
for i in client.get_input_list().inputs:
    if i['inputKind'] == 'xcomposite_input':
        client.remove_input(i['inputName'])
    elif i['inputKind'].startswith('pulse_'):
        client.set_input_mute(i['inputName'], True)  # sem áudio (microfone) no vídeo
client.set_record_directory(str(out))
client.set_profile_parameter('Output', 'Mode', 'Simple')
client.set_profile_parameter('SimpleOutput', 'RecFormat2', 'mp4')
client.set_profile_parameter('SimpleOutput', 'RecQuality', 'Small')
shot = client.get_source_screenshot('lado_a_lado', 'png', 1472, 850, -1)
import base64
(out / 'cena.png').write_bytes(base64.b64decode(shot.image_data.split(',', 1)[1]))
print('scene ready', flush=True)

seen = 0
while True:
    lines = log.read_text().splitlines() if log.exists() else []
    for line in lines[seen:]:
        m = re.match(r'curve (\d+): (start|rtf)', line)
        if m and m.group(2) == 'start':
            place()
            client.start_record()
            print(f'curve {m.group(1)}: recording', flush=True)
        elif m:
            path = Path(client.stop_record().output_path)
            time.sleep(2.0)
            target = out / f'curve_{m.group(1)}.mp4'
            path.rename(target)
            print(f'curve {m.group(1)}: saved {target}', flush=True)
        if line.startswith('saved'):
            sys.exit(0)
    seen = len(lines)
    time.sleep(0.2)

#!/usr/bin/env python3
"""Ver en el navegador de la laptop lo que ve la camara del robot, con las detecciones dibujadas.

    python3 ver_camara.py                 # en la Pi; luego abrir http://<IP de la Pi>:8080
    python3 ver_camara.py --puerto 8000   # otro puerto
    python3 ver_camara.py --camara 0      # otro indice de camara

Usa la MISMA vision que robot_total.py (conos por color + forma, puerta, ArUco), asi que lo que se dibuja
es lo que el robot cree ver: recuadro verde con distancia y rumbo de cada cono, linea amarilla
entre los dos conos de una puerta, y el cuadro del ArUco con su ID y distancia.

Paginas:  /  (video + botones)   /video  (stream)   /mascara  (que pixeles cuenta como naranja)
          /canal  (el "filtro" naranja R - max(G,B) con los triangulos)   /foto  (foto limpia)

METODO DE COLOR (1 dic): "Naranja" usa el canal R - max(G,B) (cuanto mas rojo que verde y azul es cada
    pixel: el cono queda blanco con sol y en sombra, el fondo negro) con un umbral, y un cono entero
    tiene que tener forma de triangulo con la punta arriba. "HSV" es el metodo de antes. Cada perfil
    guarda su metodo; los perfiles guardados antes del 1 dic siguen en HSV hasta recalibrarlos.

CALIBRAR: un perfil por zona de luz (afuera / adentro; robot_total.py usa "afuera" y luego "adentro":
    config.PERFIL_POR_PUERTA). Elegir o crear el perfil -> "1. Empezar de cero" (pasa a metodo
    Naranja) -> recuadro sobre el cuerpo de un cono -> "2. Auto" (exposicion manual que deja mas
    naranja sin quemar + color del recuadro) -> recuadro sobre cada cono que falte (el umbral baja
    hasta que entra el cono mas debil) -> la linea de diagnostico en verde con PUERTA -> "3. Guardar".
    Tambien se abre con robot_total.py corriendo (misma pagina, puerto 8080).
    Requiere v4l2-ctl en la Pi para la camara: sudo apt install v4l-utils.

DESDE LA LAPTOP SIN CABLE: conectarse a la misma red que la Pi (o a su hotspot Robot-MT9005),
    ssh fede@robo-pi-5.local   (o fede@192.168.50.1 en el hotspot)
    cd ~/Robot_Movil_Autonomo/Proyecto_Final && python3 ver_camara.py
y abrir en el navegador de la laptop la direccion que imprime. Si el puerto no se alcanza (firewall,
red de la universidad), abrir el SSH con tunel y usar http://localhost:8080 :
    ssh -L 8080:localhost:8080 fede@robo-pi-5.local

Solo una cosa puede usar la camara a la vez: cerrar robot_total.py (o ./detener.sh) y diagnostico.py camara antes.
No tiene contrasena: es para probar en tu red; cerrarlo con Ctrl+C al terminar.
"""
import argparse
import json
import math
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

import vision as V

PAGINA = r"""<!doctype html><html><head><meta charset="utf-8"><title>Camara del robot</title>
<style>body{background:#111;color:#ddd;font-family:sans-serif;margin:0;padding:8px}
button{background:#222;color:#9cf;border:1px solid #555;padding:6px 12px;cursor:pointer;font-size:15px;margin:2px}
button.p{background:#14385a;color:#fff;font-weight:bold}button.r{color:#f99}select,input{background:#222;color:#ddd;border:1px solid #555;font-size:15px;padding:3px}
.caja{background:#1b1b1b;border:1px solid #444;padding:8px 12px;margin:6px auto;max-width:1180px}
#diag{font-family:monospace;font-size:17px;margin:6px 0}#aviso{font-family:monospace;color:#f88;font-size:13px}
#msg{font-family:monospace;color:#9f9;font-size:13px;min-height:16px}#cuerpo{display:flex;gap:12px;justify-content:center;flex-wrap:wrap;align-items:flex-start}
img{max-width:100%;border:1px solid #444;cursor:crosshair;display:block}.f{margin:6px 0;font-size:14px}.f input[type=range]{width:100%}
.f b{float:right;color:#9f9;font-family:monospace}#lado{min-width:270px;max-width:330px}details{margin-top:8px}summary{cursor:pointer;color:#9cf}
.g{color:#999;font-size:13px}table.guia{border-collapse:collapse;font-size:13px;margin:6px 0}table.guia td,table.guia th{border:1px solid #444;padding:4px 6px;text-align:left;vertical-align:top}table.guia th{color:#9cf}#est{font-weight:bold;padding:2px 8px;border-radius:4px}</style></head><body>
<div class="caja">Perfil: <select id="perfil" onchange="usar()"></select> <span id="est"></span>
<button class="r" onclick="eliminar()">Eliminar perfil</button>
&nbsp; <input id="nuevo" size="12" placeholder="nombre nuevo"><button onclick="crear()">Crear perfil</button>
<div class="g" id="robot"></div></div>
<div class="caja">Metodo de color: <select id="metodo" onchange="llamar('/metodo?m='+this.value)">
<option value="naranja">Naranja: R - max(G,B) + triangulos</option><option value="hsv">HSV (metodo anterior)</option></select>
<span class="g" id="metodo_info"></span></div>
<div class="caja"><button onclick="llamar('/cero')">1. Empezar de cero</button>
<span class="g">&rarr; arrastra un recuadro sobre el cuerpo naranja de un cono &rarr;</span>
<button class="p" onclick="auto()">2. Auto</button>
<span class="g">&rarr; otro recuadro sobre cada cono que falte &rarr;</span>
<button class="p" id="bguardar" onclick="llamar('/guardar')">3. Guardar</button>
&nbsp;<button onclick="llamar('/deshacer')">Deshacer recuadro</button><button onclick="llamar('/descartar');setTimeout(cargarCtrls,400)">Descartar cambios</button>
<div id="diag">...</div><div id="aviso"></div><div id="msg"></div>
<details><summary><b>Guia de ajuste (que hacer segun lo que ves)</b></summary>
<table class="guia">
<tr><th>Lo que ves</th><th>Causa probable</th><th>Que hacer (en orden)</th></tr>
<tr><td>Metodo Naranja: en "Canal naranja" el cono se ve gris oscuro, no blanco</td><td>Cono quemado (sol) o muy oscuro</td><td>Auto (ajusta la exposicion). Luego Empezar de cero + recuadro sobre cada cono.</td></tr>
<tr><td>Metodo Naranja: el cono sale blanco en la Mascara pero sin recuadro verde</td><td>Forma: no es triangulo (pegado a otra mancha, reflejo, tapado)</td><td>Mira el triangulo en "Canal naranja": rojo = rechazado. Separar conos o mover el robot. Si lo que se pega es fondo, subir el umbral.</td></tr>
<tr><td>Metodo Naranja: piso o madera blancos en la Mascara</td><td>Umbral muy bajo</td><td>Subir "Umbral naranja" a mano (60-90) o recalibrar con recuadros solo sobre los conos.</td></tr>
<tr><td>Cono blanco o rosado palido en el video; en la Mascara no aparece o solo una franja</td><td>Sobreexpuesto (sol, piso brillante)</td><td>Auto. Si no basta: auto exposure = Manual y bajar exposure time hasta que el cono se vea naranja intenso. Luego Empezar de cero + recuadro.</td></tr>
<tr><td>Imagen oscura; en la Mascara el cono sale con huecos o no sale</td><td>Poca luz</td><td>Subir exposure time (hasta ~300). Si aun falta, subir gain de a poco (mas ruido). Despues recalibrar el color.</td></tr>
<tr><td>Un cono se detecta y el otro no</td><td>Distinta luz entre conos (sol/sombra) o el rango quedo angosto</td><td>Arrastrar un recuadro tambien sobre el cono que falta (amplia el rango). Si sigue, Auto con el recuadro sobre el cono que falta y luego recuadro sobre el otro.</td></tr>
<tr><td>Recuadro verde muy angosto o distancia absurda</td><td>Solo pasa la parte mas brillante (V min muy alto)</td><td>Bajar exposicion (Auto) y recalibrar. A mano: bajar V min hasta que el cono entero salga blanco en la Mascara.</td></tr>
<tr><td>Manchas blancas fuera de los conos en la Mascara (piel, sillas, paredes)</td><td>Rango demasiado amplio</td><td>Empezar de cero y recuadros solo sobre el cuerpo naranja. A mano: subir S min (90 a 140) y cerrar H hacia el naranja (no pasar de ~20 ni bajar de ~170).</td></tr>
<tr><td>Blanco en la Mascara pero sin recuadro verde</td><td>Color bien, forma no: conos pegados, reflejo en el piso, cono cortado</td><td>Mover el robot o los conos para que se vean separados y enteros. Aparecen como "?" celeste: el robot igual se acerca a ellas. Un cono al que el brillo le come una mitad (triangulo rectangulo) SI se acepta como cono.</td></tr>
<tr><td>2 conos pero "sin puerta"</td><td>Separacion medida fuera de rango</td><td>Revisar "Conos": alto 0.23 m y espacio libre 0.50 m. Si todas las distancias salen escaladas, el alto esta mal.</td></tr>
<tr><td>Funcionaba y de pronto no (nubes, otra hora)</td><td>Cambio la luz y la exposicion esta fija</td><td>Auto otra vez y Guardar. Con luz muy variable, auto exposure en automatico + recalibrar color tambien es valido.</td></tr>
</table>
<div class="g">Reglas: primero la camara (exposicion), despues el color. Calibrar donde va a pasar el robot y a la distancia real (1-3 m). Un perfil por zona: robot_total.py usa afuera y despues adentro. Guardar siempre al terminar (estado en verde).</div>
</details></div>
<div id="cuerpo"><div><div style="margin-bottom:4px"><button id="bv" onclick="modo('video')">Video</button><button id="bm" onclick="modo('mascara')">Mascara</button>
<button id="bc" onclick="modo('canal')">Canal naranja</button>
<a href="/foto" download="foto_robot.jpg" style="color:#9cf">Foto</a>
<span class="g">Mascara: blanco = color del perfil; verde = lo que se acepta como cono. Canal: triangulo verde = cono, rojo = rechazado.</span></div>
<div style="position:relative;display:inline-block"><img id="v" src="/video" draggable="false"><div id="sel" style="position:absolute;border:2px dashed #0ff;display:none;pointer-events:none"></div></div></div>
<div id="lado" class="caja"><b>Camara</b><div id="ctrls">...</div>
<details><summary>Mas controles</summary><div id="ctrls2"></div></details>
<button onclick="llamar('/auto');setTimeout(cargarCtrls,400)">Camara en automatico</button>
<details><summary>Umbral naranja a mano</summary>
<div class="f">Umbral <b id="vun"></b><input type="range" id="un" min="20" max="200"></div>
<div class="g">Mas alto = solo lo muy naranja. Mas bajo = entra la parte en sombra, pero tambien piso y madera (no bajar de 40).</div></details>
<details><summary>Color (HSV) a mano</summary>
<div class="f">H min <b id="vh0"></b><input type="range" id="h0" min="0" max="179"></div>
<div class="f">H max <b id="vh1"></b><input type="range" id="h1" min="0" max="179"></div>
<div class="f">S min <b id="vs0"></b><input type="range" id="s0" min="0" max="255"></div>
<div class="f">S max <b id="vs1"></b><input type="range" id="s1" min="0" max="255"></div>
<div class="f">V min <b id="vv0"></b><input type="range" id="v0" min="0" max="255"></div>
<div class="f">V max <b id="vv1"></b><input type="range" id="v1" min="0" max="255"></div>
<div class="g">H min &gt; H max: el rango cruza el rojo (ej. 170 a 10).</div></details>
<details><summary>Conos</summary><div class="f">Alto <input id="alto" size="5"> m</div>
<div class="f">Espacio libre en la puerta <input id="sep" size="5"> m</div><button onclick="ajustes()">Aplicar</button>
<div class="g" id="conos"></div></details>
</div></div>
<script>
var PRINC=['auto_exposure','exposure_time_absolute','exposure_absolute','gain','brightness'];
function $(i){return document.getElementById(i);}
function modo(m){$('v').src='/'+m+'?'+Date.now();$('bv').className=m=='video'?'p':'';$('bm').className=m=='mascara'?'p':'';$('bc').className=m=='canal'?'p':'';}
function llamar(u){return fetch(u).then(function(r){return r.json();}).then(mostrar);}
function usar(){llamar('/perfil?nombre='+encodeURIComponent($('perfil').value)).then(cargarCtrls);}
function crear(){var n=$('nuevo').value.trim();if(!n)return;$('nuevo').value='';llamar('/nuevo?nombre='+encodeURIComponent(n));}
function eliminar(){var n=$('perfil').value;if(confirm('Eliminar el perfil "'+n+'" del archivo?'))llamar('/eliminar?nombre='+encodeURIComponent(n)).then(cargarCtrls);}
function auto(){$('diag').textContent='Auto: probando exposiciones (unos segundos)...';llamar('/autocal').then(cargarCtrls);}
function ajustes(){llamar('/ajustes?alto='+$('alto').value+'&sep='+$('sep').value);}
var img=$('v'),sel=$('sel'),p0=null;
function pos(e){var r=img.getBoundingClientRect();
  return {x:Math.min(Math.max(e.clientX-r.left,0),r.width),y:Math.min(Math.max(e.clientY-r.top,0),r.height),w:r.width,h:r.height};}
img.addEventListener('mousedown',function(e){e.preventDefault();p0=pos(e);});
window.addEventListener('mousemove',function(e){if(!p0)return;var p=pos(e);
  sel.style.display='block';sel.style.left=Math.min(p0.x,p.x)+'px';sel.style.top=Math.min(p0.y,p.y)+'px';
  sel.style.width=Math.abs(p.x-p0.x)+'px';sel.style.height=Math.abs(p.y-p0.y)+'px';});
window.addEventListener('mouseup',function(e){if(!p0)return;var p=pos(e),a=p0;p0=null;sel.style.display='none';
  if(Math.abs(p.x-a.x)<6&&Math.abs(p.y-a.y)<6){llamar('/clic?x='+(p.x/p.w)+'&y='+(p.y/p.h));}
  else{llamar('/caja?x0='+(a.x/a.w)+'&y0='+(a.y/a.h)+'&x1='+(p.x/p.w)+'&y1='+(p.y/p.h));}});
var ids=['h0','h1','s0','s1','v0','v1'],arrastrando=false,t0=null;
ids.forEach(function(i){var e=$(i);
  e.addEventListener('input',function(){arrastrando=true;etiquetas();clearTimeout(t0);t0=setTimeout(enviar,60);});
  e.addEventListener('change',function(){enviar();arrastrando=false;});});
function etiquetas(){ids.forEach(function(i){$('v'+i).textContent=$(i).value;});}
var tU=null,moviendoU=false;
$('un').addEventListener('input',function(){moviendoU=true;$('vun').textContent=$('un').value;clearTimeout(tU);
  tU=setTimeout(function(){fetch('/umbral?u='+$('un').value).then(function(r){return r.json();}).then(function(j){mostrar(j,true);});},60);});
$('un').addEventListener('change',function(){moviendoU=false;});
function enviar(){var q=ids.map(function(i){return i+'='+$(i).value;}).join('&');
  fetch('/hsv?'+q).then(function(r){return r.json();}).then(function(j){mostrar(j,true);});}
var vistos='';
function mostrar(j,noSliders){
  if(!arrastrando&&!noSliders){var a=j.hsv_min,b=j.hsv_max,v=[a[0],b[0],a[1],b[1],a[2],b[2]];
    ids.forEach(function(i,k){$(i).value=v[k];});etiquetas();}
  if(!moviendoU){$('un').value=j.umbral_naranja;$('vun').textContent=j.umbral_naranja;}
  if(document.activeElement!==$('metodo'))$('metodo').value=j.metodo;
  $('metodo_info').textContent=j.metodo=='naranja'?('umbral '+j.umbral_naranja+(j.medianas?(' (de '+j.medianas+' conos)'):'')):'rango HSV';
  var lista=j.perfiles.join(',')+'|'+j.perfil;
  if(lista!=vistos){vistos=lista;var sp=$('perfil');sp.innerHTML='';j.perfiles.forEach(function(n){
    var o=document.createElement('option');o.value=o.textContent=n;if(n==j.perfil)o.selected=true;sp.appendChild(o);});}
  $('est').textContent=j.sin_guardar?'SIN GUARDAR':'Guardado';$('est').style.background=j.sin_guardar?'#7a1f1f':'#1f5a2a';
  $('bguardar').textContent='3. Guardar en "'+j.perfil+'"';$('robot').textContent=j.robot;
  if(document.activeElement!==$('alto'))$('alto').value=j.alto_cono;if(document.activeElement!==$('sep'))$('sep').value=j.separacion;
  $('conos').textContent=j.conos_info;
  $('diag').textContent=j.diagnostico;$('diag').style.color=j.puerta?'#6f6':(j.conos?'#ff6':'#f88');
  $('aviso').textContent=j.avisos;$('msg').textContent=j.mensaje;}
function control(n,c,v){var div=document.createElement('div');div.className='f';var t=n.replace(/_/g,' ');
  if(c.tipo=='menu'||c.tipo=='bool'){var op=c.tipo=='bool'?{0:'no',1:'si'}:c.opciones,s=document.createElement('select');
    Object.keys(op).forEach(function(k){var o=document.createElement('option');o.value=k;o.textContent=op[k];if(k==v)o.selected=true;s.appendChild(o);});
    s.onchange=function(){ctrl(n,s.value);};div.textContent=t+' ';div.appendChild(s);}
  else{var r=document.createElement('input'),b=document.createElement('b');r.type='range';r.min=c.min;r.max=c.max;r.step=c.step||1;r.value=v;b.textContent=v;
    r.oninput=function(){b.textContent=r.value;};r.onchange=function(){ctrl(n,r.value);};
    div.textContent=t+(c.inactivo?' (pon auto exposure en Manual)':'');div.appendChild(b);div.appendChild(r);}
  return div;}
function cargarCtrls(){fetch('/controles').then(function(r){return r.json();}).then(function(j){$('ctrls').innerHTML='';$('ctrls2').innerHTML='';
  if(j.error){$('ctrls').textContent=j.error;return;}
  Object.keys(j.controles).forEach(function(n){var c=j.controles[n],v=(n in j.perfil)?j.perfil[n]:c.value;
    (PRINC.indexOf(n)>=0?$('ctrls'):$('ctrls2')).appendChild(control(n,c,v));});});}
function ctrl(n,v){llamar('/control?nombre='+n+'&valor='+v).then(function(){setTimeout(cargarCtrls,200);});}
cargarCtrls();modo('video');setInterval(function(){fetch('/estado').then(function(r){return r.json();}).then(mostrar);},1000);
</script></body></html>"""


def componer(cuadro, resultado, fps, extra=""):
    """Cuadro con las detecciones dibujadas. No modifica el original."""
    img = cuadro.copy()
    alto, ancho = img.shape[:2]
    conos, puerta, aruco = resultado["conos"], resultado["puerta"], resultado["aruco"]
    cv2.line(img, (ancho // 2, 0), (ancho // 2, alto), (255, 255, 255), 1)   # centro de la imagen
    V.dibujar(img, conos)
    for m in resultado.get("manchas", []):            # color de cono sin forma de cono (pedazos, conos pegados)
        cv2.rectangle(img, (m["x"], m["y"]), (m["x"] + m["w"], m["y"] + m["h"]), (255, 200, 0), 1)
        cv2.putText(img, "?", (m["x"], max(12, m["y"] - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 200, 0), 1, cv2.LINE_AA)
    for i in range(len(conos)):                       # separacion medida entre cada par cercano
        for j in range(i + 1, len(conos)):
            a, b = conos[i], conos[j]
            sep = math.hypot(a["xr"] - b["xr"], a["yr"] - b["yr"])
            if sep > 1.5:
                continue
            ok = abs(sep - V.config.CONO_SEPARACION_M) <= V.config.CONO_SEPARACION_TOL_M
            color = (0, 200, 0) if ok else (0, 0, 255)
            pa = (int(a["x"] + a["w"] / 2), int(a["y"] + a["h"]))
            pb = (int(b["x"] + b["w"] / 2), int(b["y"] + b["h"]))
            cv2.line(img, pa, pb, color, 1)
            m = ((pa[0] + pb[0]) // 2 - 25, max(pa[1], pb[1]) + 18)
            cv2.putText(img, "%.2f m" % sep, m, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, "%.2f m" % sep, m, cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)
    if puerta:
        cx, cy, rumbo, dist, pares = puerta
        cajas = [c for c in conos if (c["xr"], c["yr"]) in pares]
        if len(cajas) == 2:
            p = [(int(c["x"] + c["w"] / 2), int(c["y"] + c["h"] / 2)) for c in cajas]
            cv2.line(img, p[0], p[1], (0, 255, 255), 3)
    if aruco:
        pts = aruco["esquinas"].astype(int).reshape(-1, 1, 2)
        cv2.polylines(img, [pts], True, (255, 0, 255), 3)
        u, y_arriba, y_abajo = int(pts[:, 0, 0].min()), int(pts[:, 0, 1].min()), int(pts[:, 0, 1].max())
        d = math.hypot(aruco["x"], aruco["y"])
        txt = "ArUco %d  %.2f m" % (aruco["id"], d)
        y_txt = y_arriba - 10 if y_arriba > 50 else y_abajo + 24      # debajo si se saldria por arriba
        cv2.putText(img, txt, (u, y_txt), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, txt, (u, y_txt), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2, cv2.LINE_AA)
    partes = ["%dx%d" % (ancho, alto), "%.0f fps" % fps, "conos %d" % len(conos)]
    partes.append("PUERTA %.2f m %+.0f grados" % (puerta[3], math.degrees(puerta[2])) if puerta else "sin puerta")
    partes.append("ArUco %d" % aruco["id"] if aruco else "sin ArUco")
    texto = "  |  ".join(partes)
    cv2.rectangle(img, (0, 0), (ancho, 30), (0, 0, 0), -1)               # franja oscura para leer el texto
    cv2.putText(img, texto, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
    if extra:                                                            # estado del robot (robot_total.py)
        cv2.rectangle(img, (0, 30), (ancho, 58), (0, 0, 0), -1)
        cv2.putText(img, extra, (8, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)
    return img


def diagnostico(conos, puerta, cfg):
    """Una linea: que ve y por que hay o no hay puerta."""
    if not conos:
        return "0 conos: el color no los separa del fondo. Mira la Mascara y calibra."
    lista = ", ".join("%.2f m" % c["dist"] for c in conos)
    if puerta:
        return "PUERTA a %.2f m  (%d conos: %s)" % (puerta[3], len(conos), lista)
    if len(conos) == 1:
        return "1 cono (%s): falta el otro. En la Mascara: no aparece (color) o esta pegado a otra mancha (forma)." % lista
    seps = sorted(math.hypot(a["xr"] - b["xr"], a["yr"] - b["yr"]) for i, a in enumerate(conos) for b in conos[i + 1:])
    lo = V.config.CONO_SEPARACION_M - V.config.CONO_SEPARACION_TOL_M
    hi = V.config.CONO_SEPARACION_M + V.config.CONO_SEPARACION_TOL_M
    return "%d conos (%s) sin puerta: separacion medida %s m, se acepta %.2f a %.2f m entre centros." % (
        len(conos), lista, " / ".join("%.2f" % x for x in seps[:3]), lo, hi)


def rango_incluye_rosado(hmin, hmax):
    """True si el rango de tono cubre 140-165 (rosado/magenta: la base de los conos, piel, sillas)."""
    h0, h1 = hmin[0], hmax[0]
    dentro = (lambda h: h0 <= h <= h1) if h0 <= h1 else (lambda h: h >= h0 or h <= h1)
    return any(dentro(h) for h in (145, 155, 165))


def _triangulos(img, conos, manchas=()):
    """Triangulo de cada cono aceptado por forma (verde) y de cada mancha rechazada (rojo)."""
    for c in conos:
        if c.get("vertices") is not None:
            cv2.polylines(img, [np.asarray(c["vertices"]).astype(np.int32)], True, (0, 220, 0), 2)
    for m in manchas:
        if m.get("vertices") is not None:
            cv2.polylines(img, [np.asarray(m["vertices"]).astype(np.int32)], True, (0, 0, 220), 1)


def componer_canal(cuadro, cfg, conos=()):
    """El 'filtro' naranja R - max(G,B) en gris, lo que pasa el umbral en blanco puro y los triangulos."""
    ch = V.canal_naranja(cuadro)
    img = cv2.cvtColor(ch, cv2.COLOR_GRAY2BGR)
    u = int(cfg.get("umbral_naranja", V.UMBRAL_NARANJA_DEFECTO))
    manchas = []
    if cfg.get("metodo") == "naranja":
        aceptados, _ = V.detectar_conos(cuadro, cfg, manchas)
        for m in manchas:                             # triangulo de lo rechazado, para ver por que
            cs, _ = cv2.findContours(np.ascontiguousarray(V.mascara_naranja(cuadro, cfg)[m["y"]:m["y"] + m["h"], m["x"]:m["x"] + m["w"]]),
                                     cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if cs:
                _, m["vertices"] = V.triangulo(cv2.convexHull(max(cs, key=cv2.contourArea) + (m["x"], m["y"])))
        conos = aceptados
    _triangulos(img, conos, manchas)
    for c in conos:
        cv2.rectangle(img, (c["x"], c["y"]), (c["x"] + c["w"], c["y"] + c["h"]), (0, 220, 0), 1)
        if c.get("triangulo"):
            cv2.putText(img, "%.2f" % c["triangulo"], (c["x"], max(44, c["y"] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 0), 1, cv2.LINE_AA)
    cv2.rectangle(img, (0, 0), (img.shape[1], 30), (0, 0, 0), -1)
    txt = "canal naranja R-max(G,B)  |  umbral %d%s" % (u, "" if cfg.get("metodo") == "naranja" else "  (el perfil usa HSV)")
    cv2.putText(img, txt, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
    return img


def componer_mascara(cuadro, cfg, conos=()):
    m = V.mascara_naranja(cuadro, cfg)
    img = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
    _triangulos(img, conos)
    for c in conos:                                   # lo que se acepta como cono
        cv2.rectangle(img, (c["x"], c["y"]), (c["x"] + c["w"], c["y"] + c["h"]), (0, 220, 0), 2)
    pct = 100.0 * cv2.countNonZero(m) / m.size
    cv2.rectangle(img, (0, 0), (img.shape[1], 30), (0, 0, 0), -1)
    cv2.putText(img, "%s: %.1f %% de la imagen" % ("naranja (umbral %d)" % cfg.get("umbral_naranja", 0) if cfg.get("metodo") == "naranja" else "HSV", pct), (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
    return img


def rango_hsv(muestras, margen_h=6, margen_s=20, margen_v=45):
    """(hsv_min, hsv_max) que cubre las muestras (h, s, v) de varios clics, con margen. El tono es
    circular (el rojo esta en 170-179 y en 0-10): se toma el arco mas corto que contiene todos."""
    hs = sorted(m[0] for m in muestras)
    n = len(hs)
    ini, fin = hs[0], hs[-1]
    if n > 1:
        huecos = [((hs[(i + 1) % n] - hs[i]) % 180, i) for i in range(n)]
        hueco, i = max(huecos)
        if hueco > 0:
            ini, fin = hs[(i + 1) % n], hs[i]
    if (fin - ini) % 180 + 2 * margen_h >= 170:
        h0, h1 = 0, 179
    else:
        h0, h1 = (ini - margen_h) % 180, (fin + margen_h) % 180
    s0 = max(90, min(m[1] for m in muestras) - margen_s)
    v0 = max(40, min(m[2] for m in muestras) - margen_v)
    return [int(h0), int(s0), int(v0)], [int(h1), 255, 255]


def jpeg(img, calidad=75):
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, calidad])
    return buf.tobytes() if ok else b""


def sorted_mediana(parche):
    """Mediana por canal de un parche de pixeles Nx3."""
    return [sorted(parche[:, c])[len(parche) // 2] for c in range(3)]


class Servidor:
    """Reparte las imagenes de una Vision en marcha."""

    def __init__(self, vision, fps_maximo=10):
        self.v = vision
        self.espera = 1.0 / fps_maximo
        self.muestras = []                                  # (h, s, v) de cada clic
        self.original = (list(vision.cfg["hsv_min"]), list(vision.cfg["hsv_max"]))
        self._msg, self._t_msg = "", 0.0
        self.extra = ""                                     # texto de estado extra (lo pone robot_total.py)
        self.manual = False                                 # ajustado con sliders
        self.pila = []                                      # cuantas muestras aporto cada seleccion
        self.ultima_caja = None                             # (xa, ya, xb, yb) del ultimo recuadro
        self.medianas = []                                  # canal naranja de cada seleccion (None = sin dato), alineado con pila
        self.original_n = (vision.cfg.get("metodo", "hsv"), vision.cfg.get("umbral_naranja", V.UMBRAL_NARANJA_DEFECTO))
        self._lock = threading.Lock()

    @property
    def mensaje(self):
        """El ultimo mensaje se muestra 12 s y desaparece (no queda texto viejo en pantalla)."""
        return self._msg if time.monotonic() - self._t_msg < 12 else ""

    @mensaje.setter
    def mensaje(self, texto):
        self._msg, self._t_msg = texto, time.monotonic()

    def _guardado(self):
        """Perfil tal como esta en el archivo, o None si nunca se guardo."""
        return self.v.cfg["perfiles"].get(self.v.cfg["perfil"])

    def _esperar_cuadros(self, n=3, limite=1.5):
        """Espera n cuadros nuevos de la vision (tras cambiar la exposicion, los primeros traen la
        anterior). Antes se esperaba 0.4 s fijos y a veces se media un cuadro viejo."""
        t, vistos, t0 = self.v.resultado["t"], 0, time.monotonic()
        while vistos < n and time.monotonic() - t0 < limite:
            time.sleep(0.02)
            if self.v.resultado["t"] != t:
                t, vistos = self.v.resultado["t"], vistos + 1

    # ---- calibracion de color por clics (x, y normalizados 0..1 sobre la imagen)
    def estado(self):
        r = self.v.resultado
        cfg = self.v.cfg
        avisos = []
        naranja = cfg.get("metodo") == "naranja"
        if naranja:
            if cfg.get("umbral_naranja", 0) < 45:
                avisos.append("umbral naranja < 45: puede entrar piso o madera; mira la Mascara")
        else:
            if cfg["hsv_min"][1] < 60:
                avisos.append("S min < 60 acepta blancos y grises (reflejos, paredes): baja la exposicion")
            if rango_incluye_rosado(cfg["hsv_min"], cfg["hsv_max"]):
                avisos.append("el rango incluye rosado/magenta (la base de los conos puede unirlos)")
            if cfg["hsv_min"][2] >= 220:
                avisos.append("V min >= 220: solo pasa lo mas brillante del cono; usa Auto para bajar la exposicion")
        guardado = self._guardado()
        sin_guardar = (guardado is None or guardado.get("hsv_min") != cfg["hsv_min"] or guardado.get("hsv_max") != cfg["hsv_max"]
                       or guardado.get("controles", {}) != cfg.get("controles", {})
                       or guardado.get("metodo", "hsv") != cfg.get("metodo", "hsv")
                       or (naranja and guardado.get("umbral_naranja") != cfg.get("umbral_naranja")))
        usa = {"afuera": ["P1", "P2", "P3"], "adentro": ["P4", "P5", "ArUco"]}     # robot_total.py (--perfil / --perfil-adentro)
        robot = "robot_total.py usa: " + "; ".join("%s en %s%s" % (n, ", ".join(ps), "" if n in cfg["perfiles"] else " (NO EXISTE)")
                                                    for n, ps in usa.items())
        return {"hsv_min": cfg["hsv_min"], "hsv_max": cfg["hsv_max"], "clics": len(self.muestras), "selecciones": len(self.pila),
                "metodo": cfg.get("metodo", "hsv"), "umbral_naranja": int(cfg.get("umbral_naranja", V.UMBRAL_NARANJA_DEFECTO)),
                "medianas": len([m for m in self.medianas if m is not None]),
                "conos": len(r["conos"]), "puerta": bool(r["puerta"]), "mensaje": self.mensaje,
                "avisos": ("OJO: " + " | ".join(avisos)) if avisos else "",
                "perfil": cfg["perfil"], "perfiles": sorted(set(cfg["perfiles"]) | {cfg["perfil"]}),
                "guardados": sorted(cfg["perfiles"]), "sin_guardar": sin_guardar, "robot": robot,
                "conos_info": "Se acepta como puerta: %.2f a %.2f m entre centros (alto y espacio son para todos los perfiles)." % (
                    V.config.CONO_SEPARACION_M - V.config.CONO_SEPARACION_TOL_M, V.config.CONO_SEPARACION_M + V.config.CONO_SEPARACION_TOL_M),
                "alto_cono": cfg["alto_cono_m"], "separacion": round(V.config.CONO_SEPARACION_M - V.config.CONO_BASE_M, 3),
                "manchas": len(r.get("manchas", [])),
                "diagnostico": diagnostico(r["conos"], r["puerta"], cfg)}

    def controles(self):
        ctr = V.listar_controles(self.v.indice)
        if not ctr:
            return {"error": "sin controles: instalar v4l2-ctl en la Pi (sudo apt install v4l-utils) o revisar la camara",
                    "controles": {}, "perfil": {}}
        return {"controles": ctr, "perfil": self.v.cfg.get("controles", {})}

    def control(self, nombre, valor):
        ok, msg = V.fijar_controles(self.v.indice, {nombre: valor})
        if ok:
            self.v.cfg.setdefault("controles", {})[nombre] = int(valor)
        self.mensaje = ("%s = %d (guardar para dejarlo en el perfil)" % (nombre, valor)) if ok else msg
        return self.estado()

    def automatico(self):
        ctr = V.listar_controles(self.v.indice)
        vuelta = {n: c["default"] for n, c in ctr.items() if "default" in c and n in
                  ("auto_exposure", "white_balance_automatic", "gain", "brightness", "exposure_dynamic_framerate")}
        ok, msg = V.fijar_controles(self.v.indice, vuelta)
        self.v.cfg["controles"] = {}
        self.mensaje = "camara en automatico (guardar para dejarlo asi en el perfil)" if ok else msg
        return self.estado()

    def _umbral(self):
        """Umbral naranja que deja pasar el cono mas debil de los calibrados (40 % de su mediana)."""
        vals = [m for m in self.medianas if m is not None]
        return V.umbral_de_muestras([min(vals)]) if vals else None

    def metodo(self, m):
        if m not in V.METODOS:
            self.mensaje = "metodo desconocido: " + m
            return self.estado()
        self.v.cfg["metodo"] = m
        self.mensaje = ("metodo Naranja: R - max(G,B) + triangulos (guardar para dejarlo en el perfil)" if m == "naranja"
                        else "metodo HSV (el anterior; guardar para dejarlo en el perfil)")
        return self.estado()

    def umbral(self, u):
        self.v.cfg["umbral_naranja"] = max(1, min(255, int(u)))
        self.v.cfg["metodo"] = "naranja"
        self.mensaje = "umbral naranja %d (a mano)" % self.v.cfg["umbral_naranja"]
        return self.estado()

    def _mediana_canal(self, cuadro, xa, ya, xb, yb):
        """Mediana del canal naranja de los pixeles claramente naranjas del recuadro, o None."""
        ch = V.canal_naranja(cuadro)[ya:yb + 1, xa:xb + 1].reshape(-1)
        ch = ch[ch >= 30]
        return int(np.median(ch)) if len(ch) >= 20 else None

    def cero(self):
        """Empieza un rango nuevo con el metodo Naranja: el proximo recuadro o clic lo define desde cero."""
        with self._lock:
            self.muestras, self.pila, self.medianas = [], [], []
            self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = [0, 255, 255], [0, 255, 255]   # no detecta nada
            self.v.cfg["metodo"], self.v.cfg["umbral_naranja"] = "naranja", 255
            self.manual = True
        self.mensaje = "rango vacio: arrastra un recuadro sobre el cuerpo naranja de cada cono"
        return self.estado()

    def descartar(self):
        """Vuelve al perfil tal como esta guardado: color Y camara."""
        if self._guardado() is None:
            self.mensaje = "este perfil todavia no esta guardado: no hay a que volver"
            return self.estado()
        return self.usar(self.v.cfg["perfil"], "cambios descartados")

    def eliminar(self, nombre):
        with self._lock:
            ok = V.eliminar_perfil(self.v.cfg, nombre)
        if not ok:
            self.mensaje = "'%s' no estaba guardado" % nombre
            if self.v.cfg["perfil"] == nombre and self.v.cfg["perfiles"]:
                return self.usar(next(iter(sorted(self.v.cfg["perfiles"]))), "perfil sin guardar quitado")
            return self.estado()
        if self.v.cfg["perfil"] == nombre:
            if self.v.cfg["perfiles"]:
                return self.usar(next(iter(sorted(self.v.cfg["perfiles"]))), "perfil '%s' eliminado" % nombre)
            self.v.cfg["perfil"] = "general"
        self.mensaje = "perfil '%s' eliminado" % nombre
        return self.estado()

    def nuevo(self, nombre):
        """Perfil nuevo con el rango y la camara actuales; queda sin guardar hasta "Guardar"."""
        nombre = "".join(ch for ch in nombre.strip() if ch.isalnum() or ch in "_-")[:30]
        if not nombre:
            self.mensaje = "nombre vacio"
        else:
            self.v.cfg["perfil"] = nombre
            self.muestras, self.pila, self.medianas = [], [], []
            self.mensaje = "perfil '%s' (sin guardar): calibra y pulsa Guardar" % nombre
        return self.estado()

    def usar(self, nombre, texto=None):
        with self._lock:
            ok = V.usar_perfil(self.v.cfg, nombre)
            if ok and self.v.cfg.get("controles"):
                V.fijar_controles(self.v.indice, self.v.cfg["controles"])
            self.muestras, self.pila, self.medianas, self.manual = [], [], [], False
            self.original = (list(self.v.cfg["hsv_min"]), list(self.v.cfg["hsv_max"]))
            self.original_n = (self.v.cfg.get("metodo", "hsv"), self.v.cfg.get("umbral_naranja", V.UMBRAL_NARANJA_DEFECTO))
        self.mensaje = (texto or ("perfil " + nombre)) if ok else ("no existe el perfil " + nombre)
        return self.estado()

    def ajustes(self, alto, sep):
        if 0.05 <= alto <= 1.0:
            self.v.cfg["alto_cono_m"] = alto
        if 0.1 <= sep <= 2.0:                              # espacio libre -> entre centros
            V.config.CONO_SEPARACION_M = sep + V.config.CONO_BASE_M
        self.mensaje = "alto %.3f m (se guarda al Guardar), espacio libre %.2f m (solo esta sesion; el fijo esta en config.py)" % (
            self.v.cfg["alto_cono_m"], V.config.CONO_SEPARACION_M - V.config.CONO_BASE_M)
        return self.estado()

    def clic(self, xn, yn):
        cuadro = self.v.ultimo_cuadro
        if cuadro is None:
            self.mensaje = "aun no hay imagen"
            return self.estado()
        alto, ancho = cuadro.shape[:2]
        x, y = int(min(max(xn, 0), 0.999) * ancho), int(min(max(yn, 0), 0.999) * alto)
        parche = cv2.cvtColor(cuadro[max(0, y - 5):y + 6, max(0, x - 5):x + 6], cv2.COLOR_BGR2HSV).reshape(-1, 3)
        h, sat, val = (int(c) for c in sorted_mediana(parche))
        n = int(np.median(V.canal_naranja(cuadro)[max(0, y - 5):y + 6, max(0, x - 5):x + 6]))
        with self._lock:
            self.muestras.append((h, sat, val))
            self.pila.append(1)
            self.medianas.append(n if n >= 30 else None)
            self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = rango_hsv(self.muestras, 5, 12, 25)
            if self._umbral() is not None:
                self.v.cfg["umbral_naranja"] = self._umbral()
        self.mensaje = "clic en (%d,%d): H=%d S=%d V=%d  naranja %d" % (x, y, h, sat, val, n)
        return self.estado()

    def autocalibrar(self):
        """Con el ultimo recuadro (sobre un cono): exposicion manual, ganancia minima, y busca la
        exposicion que deja MAS pixeles naranjas sin quemar dentro del recuadro (con sol el cono sale
        blanco: S baja y V 255, y ningun rango de color lo separa del fondo). Despues calcula el rango
        HSV de ese recuadro con esa exposicion. Tarda unos segundos."""
        if not self.ultima_caja:
            self.mensaje = "primero arrastra un recuadro sobre el cuerpo de un cono"
            return self.estado()
        ctr = V.listar_controles(self.v.indice)
        nombre_exp = next((n for n in ("exposure_time_absolute", "exposure_absolute") if n in ctr), None)
        if not nombre_exp or "auto_exposure" not in ctr:
            self.mensaje = "la camara no expone exposicion manual por v4l2-ctl (sudo apt install v4l-utils)"
            return self.estado()
        manual = next((k for k, t in ctr["auto_exposure"]["opciones"].items() if "anual" in t), 1)
        fijos = {"auto_exposure": manual}
        if "gain" in ctr:
            fijos["gain"] = ctr["gain"]["min"]
        if "exposure_dynamic_framerate" in ctr:
            fijos["exposure_dynamic_framerate"] = 0
        if "brightness" in ctr:
            fijos["brightness"] = ctr["brightness"].get("default", 0)
        V.fijar_controles(self.v.indice, fijos)
        lo, hi = ctr[nombre_exp]["min"], ctr[nombre_exp]["max"]
        hi = min(hi, 650)                       # a 15 fps no hay mas de ~66 ms (unidades de 100 us)

        def puntaje(e):
            V.fijar_controles(self.v.indice, {nombre_exp: e})
            self._esperar_cuadros(3)            # que lleguen cuadros con la exposicion nueva
            cuadro = self.v.ultimo_cuadro
            xa, ya, xb, yb = self.ultima_caja
            hsv = cv2.cvtColor(cuadro[ya:yb + 1, xa:xb + 1], cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(int)
            naranja = ((hsv[:, 0] <= 25) | (hsv[:, 0] >= 165)) & (hsv[:, 1] >= 100) & (hsv[:, 2] >= 60) & (hsv[:, 2] <= 245)
            return int(naranja.sum())
        valores, e = [], max(lo, 1)
        while e <= hi:
            valores.append(e)
            e = e * 2
        notas = {e: puntaje(e) for e in valores}
        mejor = max(notas, key=notas.get)
        for e in (int(mejor * 0.7), int(mejor * 1.4)):          # afinar alrededor del mejor
            if lo <= e <= hi and e not in notas:
                notas[e] = puntaje(e)
        mejor = max(notas, key=notas.get)
        if notas[mejor] < 30:
            self.mensaje = "no encontre naranja en el recuadro con ninguna exposicion: encierra solo el cuerpo del cono"
            return self.estado()
        V.fijar_controles(self.v.indice, {nombre_exp: mejor})
        self._esperar_cuadros(3)
        self.v.cfg["controles"] = dict(fijos, **{nombre_exp: mejor})
        with self._lock:
            self.muestras, self.pila, self.medianas = [], [], []
        xa, ya, xb, yb = self.ultima_caja
        alto, ancho = self.v.ultimo_cuadro.shape[:2]
        self.caja(xa / ancho, ya / alto, xb / ancho, yb / alto)
        self.mensaje = "Auto: exposicion %d. Si falta un cono, arrastra un recuadro sobre el. Luego Guardar." % mejor
        return self.estado()

    def caja(self, x0, y0, x1, y1):
        """Recuadro alrededor de un cono: usa solo los pixeles naranja/rojos intensos de adentro
        (descarta franja blanca y fondo) y suma sus extremos (tono 5-95%, S 25%, V 20%) al rango."""
        cuadro = self.v.ultimo_cuadro
        if cuadro is None:
            self.mensaje = "aun no hay imagen"
            return self.estado()
        alto, ancho = cuadro.shape[:2]
        xa, xb = sorted((int(min(max(x0, 0), 1) * ancho), int(min(max(x1, 0), 1) * ancho)))
        ya, yb = sorted((int(min(max(y0, 0), 1) * alto), int(min(max(y1, 0), 1) * alto)))
        self.ultima_caja = (xa, ya, xb, yb)
        med_n = self._mediana_canal(cuadro, xa, ya, xb, yb)
        nuevas, txt = self._caja_hsv(cuadro, xa, ya, xb, yb)
        if not nuevas and med_n is None:
            self.mensaje = "recuadro sin color intenso: encierra el cono"
            return self.estado()
        with self._lock:
            self.muestras.extend(nuevas)
            self.pila.append(len(nuevas))
            self.medianas.append(med_n)
            if self.muestras:
                self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = rango_hsv(self.muestras, 5, 12, 25)
            if self._umbral() is not None:
                self.v.cfg["umbral_naranja"] = self._umbral()
        self.mensaje = "cono: naranja %s -> umbral %d  |  %s" % (med_n if med_n is not None else "-",
                                                                  self.v.cfg["umbral_naranja"], txt)
        return self.estado()

    def _caja_hsv(self, cuadro, xa, ya, xb, yb):
        """Muestras HSV del recuadro (tono 5-95 %, S 25 %, V 20 % de los pixeles intensos), o []."""
        px = cv2.cvtColor(cuadro[ya:yb + 1, xa:xb + 1], cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(int)
        px = px[(px[:, 1] >= 80) & (px[:, 2] >= 40)]                  # fuera blanco/gris/negro
        if len(px) < 20:
            return [], "HSV: sin color intenso"
        t = (px[:, 0] + 90) % 180                                      # el rojo queda en el centro (90)
        med = int(sorted(t)[len(t) // 2])
        ok = abs(t - med) <= 15                                        # solo el tono dominante (el cono)
        px, t = px[ok], t[ok]
        ms = int(sorted(px[:, 1])[len(px) // 2])
        mv = int(sorted(px[:, 2])[len(px) // 2])
        ok = (px[:, 1] >= 0.6 * ms) & (px[:, 2] >= 0.6 * mv)          # descarta mezclas con el fondo/piso oscuro
        px, t = px[ok], t[ok]
        if len(px) < 20:
            return [], "HSV: sin color intenso"
        q = lambda a, p: int(sorted(a)[min(len(a) - 1, int(len(a) * p))])
        h_lo, h_hi = (q(t, 0.05) - 90) % 180, (q(t, 0.95) - 90) % 180
        s_lo, v_lo = q(px[:, 1], 0.25), q(px[:, 2], 0.20)
        return [(h_lo, s_lo, v_lo), (h_hi, s_lo, v_lo)], "HSV %d px, H %d-%d S>=%d V>=%d" % (len(px), h_lo, h_hi, s_lo, v_lo)

    def deshacer(self):
        with self._lock:
            if self.pila:
                n = self.pila.pop()
                if n:
                    del self.muestras[len(self.muestras) - n:]
            if self.medianas:
                self.medianas.pop()
            if self.muestras:
                self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = rango_hsv(self.muestras, 5, 12, 25)
            else:
                self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = list(self.original[0]), list(self.original[1])
            u = self._umbral()
            if u is not None:
                self.v.cfg["umbral_naranja"] = u
            elif not self.pila:
                self.v.cfg["metodo"], self.v.cfg["umbral_naranja"] = self.original_n
        self.mensaje = "deshecho"
        return self.estado()

    def hsv(self, h0, h1, s0, s1, v0, v1):
        c = lambda x, m: max(0, min(m, int(x)))
        with self._lock:
            self.v.cfg["hsv_min"] = [c(h0, 179), c(s0, 255), c(v0, 255)]
            self.v.cfg["hsv_max"] = [c(h1, 179), c(s1, 255), c(v1, 255)]
            self.manual = True
        self.mensaje = "ajuste manual"
        return self.estado()

    def borrar(self):
        with self._lock:
            self.muestras = []
            self.pila = []
            self.medianas = []
            self.manual = False
            self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = list(self.original[0]), list(self.original[1])
            self.v.cfg["metodo"], self.v.cfg["umbral_naranja"] = self.original_n
        self.mensaje = "volvio al rango del archivo"
        return self.estado()

    def guardar(self, nombre=None):
        nombre = (nombre or "").strip() or self.v.cfg["perfil"]
        nombre = "".join(ch for ch in nombre if ch.isalnum() or ch in "_-")[:30] or "general"
        V.guardar_config(self.v.cfg, nombre)
        self.original = (list(self.v.cfg["hsv_min"]), list(self.v.cfg["hsv_max"]))
        self.original_n = (self.v.cfg.get("metodo", "hsv"), self.v.cfg.get("umbral_naranja", V.UMBRAL_NARANJA_DEFECTO))
        self.manual = False
        self.mensaje = "guardado en '%s'" % nombre
        return self.estado()

    def imagen(self, modo):
        """JPEG de 'video' | 'mascara' | 'foto', o None si aun no hay cuadro."""
        cuadro = self.v.ultimo_cuadro
        if cuadro is None:
            return None
        if modo == "foto":
            return jpeg(cuadro, 92)
        if modo == "mascara":
            return jpeg(componer_mascara(cuadro, self.v.cfg, self.v.resultado["conos"]))
        if modo == "canal":
            return jpeg(componer_canal(cuadro, self.v.cfg, self.v.resultado["conos"]))
        return jpeg(componer(cuadro, self.v.resultado, self.v.fps, self.extra))

    def manejador(self):
        srv = self

        class Manejador(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _enviar(self, codigo, tipo, cuerpo):
                self.send_response(codigo)
                self.send_header("Content-Type", tipo)
                self.send_header("Content-Length", str(len(cuerpo)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(cuerpo)

            def do_GET(self):
                ruta = self.path.split("?")[0]
                try:
                    if ruta == "/":
                        self._enviar(200, "text/html; charset=utf-8", PAGINA.encode())
                    elif ruta == "/foto":
                        img = srv.imagen("foto")
                        if img is None:
                            self._enviar(503, "text/plain", b"la camara aun no entrega imagen")
                        else:
                            self._enviar(200, "image/jpeg", img)
                    elif ruta in ("/video", "/mascara", "/canal"):
                        self._stream(ruta[1:])
                    elif ruta in ("/estado", "/clic", "/borrar", "/guardar", "/hsv", "/caja", "/deshacer",
                                  "/cero", "/perfil", "/ajustes", "/controles", "/control", "/auto", "/autocal", "/nuevo",
                                  "/descartar", "/eliminar", "/metodo", "/umbral"):
                        q = parse_qs(urlparse(self.path).query)
                        if ruta == "/descartar":
                            est = srv.descartar()
                        elif ruta == "/metodo":
                            est = srv.metodo(q.get("m", [""])[0])
                        elif ruta == "/umbral":
                            est = srv.umbral(float(q.get("u", ["60"])[0]))
                        elif ruta == "/eliminar":
                            est = srv.eliminar(q.get("nombre", [""])[0])
                        elif ruta == "/nuevo":
                            est = srv.nuevo(q.get("nombre", [""])[0])
                        elif ruta == "/autocal":
                            est = srv.autocalibrar()
                        elif ruta == "/controles":
                            est = srv.controles()
                        elif ruta == "/control":
                            est = srv.control(q.get("nombre", [""])[0], int(float(q.get("valor", ["0"])[0])))
                        elif ruta == "/auto":
                            est = srv.automatico()
                        elif ruta == "/guardar":
                            est = srv.guardar(q.get("nombre", [""])[0])
                        elif ruta == "/perfil":
                            est = srv.usar(q.get("nombre", [""])[0])
                        elif ruta == "/ajustes":
                            est = srv.ajustes(float(q.get("alto", ["0"])[0] or 0), float(q.get("sep", ["0"])[0] or 0))
                        elif ruta == "/clic":
                            est = srv.clic(float(q.get("x", ["0.5"])[0]), float(q.get("y", ["0.5"])[0]))
                        elif ruta == "/caja":
                            est = srv.caja(*(float(q.get(k, ["0"])[0]) for k in ("x0", "y0", "x1", "y1")))
                        elif ruta == "/hsv":
                            est = srv.hsv(*(float(q.get(k, ["0"])[0]) for k in ("h0", "h1", "s0", "s1", "v0", "v1")))
                        else:
                            est = {"/estado": srv.estado, "/borrar": srv.borrar, "/deshacer": srv.deshacer, "/cero": srv.cero}[ruta]()
                        self._enviar(200, "application/json", json.dumps(est).encode())
                    else:
                        self._enviar(404, "text/plain", b"no existe")
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass

            def _stream(self, modo):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                while True:
                    img = srv.imagen(modo)
                    if img:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(img))
                        self.wfile.write(img + b"\r\n")
                    time.sleep(srv.espera)

        return Manejador


def direcciones():
    try:
        r = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=2).stdout.split()
        return [ip for ip in r if "." in ip]
    except Exception:
        try:
            return [socket.gethostbyname(socket.gethostname())]
        except OSError:
            return []


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--puerto", type=int, default=8080)
    p.add_argument("--camara", type=int, default=None, help="indice de la camara (por defecto config_conos.json)")
    p.add_argument("--fps", type=float, default=10, help="cuadros por segundo del stream")
    p.add_argument("--perfil", default=None, help="perfil de color con el que arranca (se cambia en la pagina)")
    a = p.parse_args()
    try:
        v = V.Vision(None, a.camara).iniciar()
    except RuntimeError as e:
        raise SystemExit("%s. Cierra robot_total.py (./detener.sh) / diagnostico.py camara si estan abiertos, o prueba --camara N." % e)
    v.buscar_aruco_siempre = True
    if a.perfil and not v.usar_perfil(a.perfil):
        print("No existe el perfil %s; se crea al guardar. Perfiles: %s" % (a.perfil, ", ".join(v.cfg["perfiles"])))
        v.cfg["perfil"] = a.perfil
    httpd = ThreadingHTTPServer(("0.0.0.0", a.puerto), Servidor(v, a.fps).manejador())
    httpd.daemon_threads = True
    print("Camara lista. Abre en el navegador de tu laptop:")
    for ip in direcciones() or ["<IP de la Pi>"]:
        print("    http://%s:%d" % (ip, a.puerto))
    print("Ctrl+C para terminar.")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        v.detener()
        httpd.server_close()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Ver en el navegador de la laptop lo que ve la camara del robot, con las detecciones dibujadas.

    python3 ver_camara.py                 # en la Pi; luego abrir http://<IP de la Pi>:8080
    python3 ver_camara.py --puerto 8000   # otro puerto
    python3 ver_camara.py --camara 0      # otro indice de camara

Usa la MISMA vision que robot.py (conos por color + forma, puerta, ArUco), asi que lo que se dibuja
es lo que el robot cree ver: recuadro verde con distancia y rumbo de cada cono, linea amarilla
entre los dos conos de una puerta, y el cuadro del ArUco con su ID y distancia.

Paginas:  /  (video + botones)   /video  (stream)   /mascara  (que pixeles cuenta como naranja)
          /foto  (una foto limpia para guardar)

CALIBRAR EL COLOR DE LOS CONOS (con la luz del lugar donde se va a probar):
    1. Pon un cono a ~1 m de la camara.
    2. Haz clic sobre la parte naranja del cono en el video; luego sobre una parte en sombra y otra
       muy iluminada (3 o 4 clics bastan). El rango se ajusta solo y la deteccion cambia al instante.
    3. Mira "Mascara de color": el cono debe verse blanco y el resto negro. Si se cuela algo rojo
       del fondo, quita ese objeto o haz clic solo en las zonas mas saturadas del cono.
    3b. O mueve los sliders HSV de la derecha hasta que detecte (se aplican en vivo).
    4. "Guardar" escribe el rango en config_conos.json (lo usan robot.py y las demas herramientas).

Solo una cosa puede usar la camara a la vez: cerrar robot.py y diagnostico.py camara antes.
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

import vision as V

PAGINA = """<!doctype html><html><head><meta charset="utf-8"><title>Camara del robot</title>
<style>body{background:#111;color:#ddd;font-family:sans-serif;text-align:center;margin:0;padding:12px}
img{max-width:100%;border:1px solid #444;cursor:crosshair}a,button{color:#9cf;margin:5px;font-size:16px}
button{background:#222;border:1px solid #555;padding:6px 12px;cursor:pointer}
#estado{font-family:monospace;color:#9f9;margin:8px}
#caja{display:flex;justify-content:center;align-items:flex-start;gap:16px;flex-wrap:wrap}
#panel{background:#1b1b1b;border:1px solid #444;padding:10px 14px;text-align:left;min-width:230px}
#panel h4{margin:4px 0 8px;text-align:center}
.f{margin:7px 0;font-size:14px}.f input{width:100%;margin:2px 0}
.f b{float:right;color:#9f9;font-family:monospace}</style></head><body>
<h3>Camara del robot</h3>
<div><button onclick="modo('video')">Video con detecciones</button>
<button onclick="modo('mascara')">Mascara de color</button>
<button onclick="llamar('/deshacer')">Deshacer ultimo</button>
<button onclick="llamar('/borrar')">Borrar todo</button>
<button onclick="guardar()">Guardar color</button>
<a href="/foto" download="foto_robot.jpg">Descargar foto</a></div>
<div id="estado">...</div>
<div id="caja">
<div style="position:relative;display:inline-block"><img id="v" src="/video" draggable="false"><div id="sel" style="position:absolute;border:2px dashed #0ff;display:none;pointer-events:none"></div></div>
<div id="panel"><h4>Ajuste manual HSV</h4>
<div class="f">H min <b id="vh0"></b><input type="range" id="h0" min="0" max="179"></div>
<div class="f">H max <b id="vh1"></b><input type="range" id="h1" min="0" max="179"></div>
<div class="f">S min <b id="vs0"></b><input type="range" id="s0" min="0" max="255"></div>
<div class="f">S max <b id="vs1"></b><input type="range" id="s1" min="0" max="255"></div>
<div class="f">V min <b id="vv0"></b><input type="range" id="v0" min="0" max="255"></div>
<div class="f">V max <b id="vv1"></b><input type="range" id="v1" min="0" max="255"></div>
<button onclick="guardar()">Guardar color</button>
<div style="font-size:12px;color:#999">Si H min &gt; H max el rango cruza el rojo (ej. 170 a 10). Mira la &laquo;Mascara de color&raquo;: el cono blanco, todo lo demas negro.</div>
</div></div>
<p><b>Arrastra un recuadro alrededor de cada cono</b> (o haz clic sobre su parte naranja). Repite con varios conos, cerca, lejos, en sombra:
el rango se amplia para cubrirlos a todos. Si te equivocas: &laquo;Deshacer ultimo&raquo;.<br>
Verde: conos (distancia, rumbo) &middot; amarillo: puerta &middot; magenta: ArUco</p>
<script>
function modo(m){document.getElementById('v').src='/'+m+'?'+Date.now();}
function llamar(u){fetch(u).then(r=>r.json()).then(mostrar);}
var img=document.getElementById('v'),sel=document.getElementById('sel'),p0=null;
function pos(e){var r=img.getBoundingClientRect();
  return {x:Math.min(Math.max(e.clientX-r.left,0),r.width),y:Math.min(Math.max(e.clientY-r.top,0),r.height),w:r.width,h:r.height};}
img.addEventListener('mousedown',function(e){e.preventDefault();p0=pos(e);});
window.addEventListener('mousemove',function(e){if(!p0)return;var p=pos(e);
  sel.style.display='block';sel.style.left=Math.min(p0.x,p.x)+'px';sel.style.top=Math.min(p0.y,p.y)+'px';
  sel.style.width=Math.abs(p.x-p0.x)+'px';sel.style.height=Math.abs(p.y-p0.y)+'px';});
window.addEventListener('mouseup',function(e){if(!p0)return;var p=pos(e),a=p0;p0=null;sel.style.display='none';
  if(Math.abs(p.x-a.x)<6&&Math.abs(p.y-a.y)<6){llamar('/clic?x='+(p.x/p.w)+'&y='+(p.y/p.h));}
  else{llamar('/caja?x0='+(a.x/a.w)+'&y0='+(a.y/a.h)+'&x1='+(p.x/p.w)+'&y1='+(p.y/p.h));}});
function guardar(){fetch('/guardar').then(r=>r.json()).then(function(j){mostrar(j);alert(j.mensaje||'guardado');});}
var ids=['h0','h1','s0','s1','v0','v1'],arrastrando=false,t0=null;
ids.forEach(function(i){var e=document.getElementById(i);
  e.addEventListener('input',function(){arrastrando=true;etiquetas();clearTimeout(t0);t0=setTimeout(enviar,60);});
  e.addEventListener('change',function(){enviar();arrastrando=false;});});
function etiquetas(){ids.forEach(function(i){document.getElementById('v'+i).textContent=document.getElementById(i).value;});}
function enviar(){var q=ids.map(function(i){return i+'='+document.getElementById(i).value;}).join('&');
  fetch('/hsv?'+q).then(r=>r.json()).then(function(j){mostrar(j,true);});}
function mostrar(j,noSliders){
  if(!arrastrando&&!noSliders){var a=j.hsv_min,b=j.hsv_max,v=[a[0],b[0],a[1],b[1],a[2],b[2]];
    ids.forEach(function(i,k){document.getElementById(i).value=v[k];});etiquetas();}
  document.getElementById('estado').textContent=
  'HSV min '+JSON.stringify(j.hsv_min)+'  max '+JSON.stringify(j.hsv_max)+'  selecciones '+j.selecciones+
  '  |  conos '+j.conos+'  '+(j.puerta?'PUERTA':'sin puerta')+(j.mensaje?'  |  '+j.mensaje:'');}
setInterval(function(){fetch('/estado').then(r=>r.json()).then(mostrar);},1000);
</script>
</body></html>"""


def componer(cuadro, resultado, fps, extra=""):
    """Cuadro con las detecciones dibujadas. No modifica el original."""
    img = cuadro.copy()
    alto, ancho = img.shape[:2]
    conos, puerta, aruco = resultado["conos"], resultado["puerta"], resultado["aruco"]
    cv2.line(img, (ancho // 2, 0), (ancho // 2, alto), (255, 255, 255), 1)   # centro de la imagen
    V.dibujar(img, conos)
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
    if extra:                                                            # estado del robot (buscar_conos.py)
        cv2.rectangle(img, (0, 30), (ancho, 58), (0, 0, 0), -1)
        cv2.putText(img, extra, (8, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)
    return img


def componer_mascara(cuadro, cfg):
    m = V.mascara_naranja(cuadro, cfg)
    img = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
    pct = 100.0 * cv2.countNonZero(m) / m.size
    cv2.rectangle(img, (0, 0), (img.shape[1], 30), (0, 0, 0), -1)
    cv2.putText(img, "naranja: %.1f %% de la imagen" % pct, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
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
        self.mensaje = ""
        self.extra = ""                                     # texto de estado extra (lo pone buscar_conos.py)
        self.manual = False                                 # ajustado con sliders
        self.pila = []                                      # cuantas muestras aporto cada seleccion
        self._lock = threading.Lock()

    # ---- calibracion de color por clics (x, y normalizados 0..1 sobre la imagen)
    def estado(self):
        r = self.v.resultado
        return {"hsv_min": self.v.cfg["hsv_min"], "hsv_max": self.v.cfg["hsv_max"], "clics": len(self.muestras), "selecciones": len(self.pila),
                "conos": len(r["conos"]), "puerta": bool(r["puerta"]), "mensaje": self.mensaje}

    def clic(self, xn, yn):
        cuadro = self.v.ultimo_cuadro
        if cuadro is None:
            self.mensaje = "aun no hay imagen"
            return self.estado()
        alto, ancho = cuadro.shape[:2]
        x, y = int(min(max(xn, 0), 0.999) * ancho), int(min(max(yn, 0), 0.999) * alto)
        parche = cv2.cvtColor(cuadro[max(0, y - 5):y + 6, max(0, x - 5):x + 6], cv2.COLOR_BGR2HSV).reshape(-1, 3)
        h, sat, val = (int(c) for c in sorted_mediana(parche))
        with self._lock:
            self.muestras.append((h, sat, val))
            self.pila.append(1)
            self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = rango_hsv(self.muestras, 4, 8, 15)
        self.mensaje = "clic en (%d,%d): H=%d S=%d V=%d" % (x, y, h, sat, val)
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
        px = cv2.cvtColor(cuadro[ya:yb + 1, xa:xb + 1], cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(int)
        px = px[(px[:, 1] >= 80) & (px[:, 2] >= 40)]                  # fuera blanco/gris/negro
        if len(px) < 20:
            self.mensaje = "recuadro sin color intenso: encierra el cono"
            return self.estado()
        t = (px[:, 0] + 90) % 180                                      # el rojo queda en el centro (90)
        med = int(sorted(t)[len(t) // 2])
        ok = abs(t - med) <= 15                                        # solo el tono dominante (el cono)
        px, t = px[ok], t[ok]
        ms = int(sorted(px[:, 1])[len(px) // 2])
        mv = int(sorted(px[:, 2])[len(px) // 2])
        ok = (px[:, 1] >= 0.6 * ms) & (px[:, 2] >= 0.6 * mv)          # descarta mezclas con el fondo/piso oscuro
        px, t = px[ok], t[ok]
        if len(px) < 20:
            self.mensaje = "recuadro sin color intenso: encierra el cono"
            return self.estado()
        q = lambda a, p: int(sorted(a)[min(len(a) - 1, int(len(a) * p))])
        h_lo, h_hi = (q(t, 0.05) - 90) % 180, (q(t, 0.95) - 90) % 180
        s_lo, v_lo = q(px[:, 1], 0.25), q(px[:, 2], 0.20)
        nuevas = [(h_lo, s_lo, v_lo), (h_hi, s_lo, v_lo)]
        with self._lock:
            self.muestras.extend(nuevas)
            self.pila.append(len(nuevas))
            self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = rango_hsv(self.muestras, 4, 8, 15)
        self.mensaje = "cono: %d px, H %d-%d S>=%d V>=%d" % (len(px), h_lo, h_hi, s_lo, v_lo)
        return self.estado()

    def deshacer(self):
        with self._lock:
            if self.pila:
                del self.muestras[len(self.muestras) - self.pila.pop():]
            if self.muestras:
                self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = rango_hsv(self.muestras, 4, 8, 15)
            else:
                self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = list(self.original[0]), list(self.original[1])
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
            self.manual = False
            self.v.cfg["hsv_min"], self.v.cfg["hsv_max"] = list(self.original[0]), list(self.original[1])
        self.mensaje = "volvio al rango del archivo"
        return self.estado()

    def guardar(self):
        if not self.muestras and not self.manual:
            self.mensaje = "ajusta los sliders o haz un clic sobre un cono antes de guardar"
        else:
            V.guardar_config(self.v.cfg)
            self.original = (list(self.v.cfg["hsv_min"]), list(self.v.cfg["hsv_max"]))
            self.manual = False
            self.mensaje = "guardado en config_conos.json"
        return self.estado()

    def imagen(self, modo):
        """JPEG de 'video' | 'mascara' | 'foto', o None si aun no hay cuadro."""
        cuadro = self.v.ultimo_cuadro
        if cuadro is None:
            return None
        if modo == "foto":
            return jpeg(cuadro, 92)
        if modo == "mascara":
            return jpeg(componer_mascara(cuadro, self.v.cfg))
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
                    elif ruta in ("/video", "/mascara"):
                        self._stream(ruta[1:])
                    elif ruta in ("/estado", "/clic", "/borrar", "/guardar", "/hsv", "/caja", "/deshacer"):
                        q = parse_qs(urlparse(self.path).query)
                        if ruta == "/clic":
                            est = srv.clic(float(q.get("x", ["0.5"])[0]), float(q.get("y", ["0.5"])[0]))
                        elif ruta == "/caja":
                            est = srv.caja(*(float(q.get(k, ["0"])[0]) for k in ("x0", "y0", "x1", "y1")))
                        elif ruta == "/hsv":
                            est = srv.hsv(*(float(q.get(k, ["0"])[0]) for k in ("h0", "h1", "s0", "s1", "v0", "v1")))
                        else:
                            est = {"/estado": srv.estado, "/borrar": srv.borrar, "/deshacer": srv.deshacer, "/guardar": srv.guardar}[ruta]()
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
    a = p.parse_args()
    try:
        v = V.Vision(None, a.camara).iniciar()
    except RuntimeError as e:
        raise SystemExit("%s. Cierra robot.py / diagnostico.py camara si estan abiertos, o prueba --camara N." % e)
    v.buscar_aruco_siempre = True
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

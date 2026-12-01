#!/usr/bin/env python3
r"""
FASE 6 - SUITE COMPLETA EN UN SOLO ARCHIVO (CP 6.1 y CP 6.2). SOLO LEE las tarjetas, nunca escribe.

USO EN VS CODE: abre este archivo, elige el interprete de Python y pulsa "Run Python File".
Para leer la MicroSD directo, abre VS Code COMO ADMINISTRADOR (Windows). Aparece un menu:
  [1] Extraer una tarjeta (o un .bin) -> nodoN_colocalizacion_fase6.csv / .npy / _diag.json
  [2] Analizar el ensayo con ambos nodos -> tablas, reporte .txt, .csv y todas las figuras
  [3] Explorar una ventana de tiempo (cualquier t0 y ancho) -> figura, con zoom si hay pantalla
  [4] TODO: extraer Nodo 1, extraer Nodo 2 y analizar
  [5] Visor interactivo con deslizadores (t0 y ancho); tecla 'w' guarda la ventana actual como PNG
Tambien por linea de comandos:
  python fase6_completo.py extraer --disco 1 --nodo 1      (o --bin ruta.bin)
  python fase6_completo.py analizar
  python fase6_completo.py visor
  python fase6_completo.py ventana --t0 300 --ancho 30 [--principal]
  python fase6_completo.py todo --bin1 nodo1.bin --bin2 nodo2.bin

Requiere: numpy y matplotlib  (pip install numpy matplotlib)

Archivos que genera (en la carpeta de salida):
  nodo1_/nodo2_colocalizacion_fase6.csv .npy _diag.json   series calibradas (g) y contadores del DIAG
  colocalizacion_alineada_fase6.csv / .npy                ambos nodos alineados por timestamp
  resumen_fase6.json                                      metricas y veredicto en formato maquina
  eventos_fase6.csv, ventanas_fase6.csv                   tablas de impactos y de ventanas
  reporte_fase6.txt                                       todo lo que imprime el analisis
  fig_py_colocalizacion.png   superposicion X,Y,Z de ambos nodos (ventana de 30 s)
  fig_py_crosscorr.png        correlacion cruzada normalizada r(tau)
  fig_py_validacion_ventanas.png, fig_py_eventos.png, fig_py_resumen_ensayo.png
  ventana_fase6_<t0>s_<t1>s.png   una por ventana explorada
"""
import os
import sys
import csv
import json
import struct
import argparse
import platform
import subprocess
import numpy as np

# ================================== CONFIGURACION ==================================
CARPETA_SALIDA = ""         # "" = carpeta de este script
SECTOR_INICIAL = 8192       # el mismo SECTOR_INICIAL del firmware (el DIAG esta en SECTOR_INICIAL-1)
FS_DEFECTO = 125.0          # Hz; se toma del propio sector (campo pulsos/s) si existe
ESCALA_2G = 256000.0        # LSB/g con rango +-2 g
UMBRAL_RECORTE_G = 2.03     # |a| >= este valor = muestra en el tope digital del sensor (2.048 g)
UMBRAL_EVENTO_G = 0.25      # desviacion vectorial minima para contar un impacto
SILENCIO_EVENTO_S = 1.0     # sin actividad durante este tiempo = fin del evento
EMPAREJAR_S = 0.5           # tolerancia para emparejar el mismo impacto en ambos nodos
PERIODO_ESPERADO_S = 5.0    # periodo nominal de los impactos
VENTANA_S = 20.0            # ventanas deslizantes de la auditoria
PASO_S = 10.0
LAG_ANCHO_MS = 250.0        # busqueda ancha de retardo
LAG_ESTRECHO_MUESTRAS = 3   # busqueda estrecha: un retardo real entre nodos seria de pocas muestras
UMBRAL_R_LAG = 0.5          # un retardo solo cuenta si la correlacion maxima de esa ventana/eje es >= este valor
                            # (sin senal comun, el "mejor retardo" es ruido y daria falsas alertas)
CORTES_HZ = (10.0, 20.0, 30.0)
VENTANA_FIGURA_S = 30.0     # ancho de la figura principal
CRIT_EVENTOS_PAREADOS = 0.95    # criterio propuesto: fraccion de impactos vistos por ambos nodos
CRIT_DENTRO_1_MUESTRA = 0.90    # criterio propuesto: fraccion de impactos con diferencia <= 1 muestra
MOSTRAR_VENTANAS = True     # en el modo interactivo abre la figura (zoom/pan) si hay pantalla
# ====================================================================================

SECTOR = 512
TERNAS_SECTOR = 54
CABECERA = b"\xaa\x55\xaa\x55"
FONDO_ESCALA_G = 524287.0 / ESCALA_2G

CAMPOS_DIAG = ["sector_actual", "pulsos_INT1", "sectores_llenados", "sectores_escritos", "overflow_bufer",
               "errores_SD", "tramas_validas", "errores_checksum", "discrepancias_pulso_trama",
               "saltos_ts_tramas", "bytes_fuera_trama", "tramas_truncadas", "errores_UART",
               "ocupacion_max_bufer", "t_escritura_min_us", "t_escritura_max_us", "t_escritura_prom_us",
               "t_escritura_ultimo_us", "escrituras_medidas", "ternas_totales", "ternas_repetidas",
               "desalineaciones_FIFO", "veces_FIFO_casi_lleno", "pulsos_por_segundo", "ODR_ADXL355_Hz"]

LOG = []


def p(*args):
    """print que ademas guarda la linea para el reporte .txt"""
    linea = " ".join(str(a) for a in args)
    print(linea)
    LOG.append(linea)


def carpeta_salida():
    c = CARPETA_SALIDA or os.path.dirname(os.path.abspath(__file__))
    os.makedirs(c, exist_ok=True)
    return c


class ErrorDisco(Exception):
    pass


# =====================================================================================
#  ACCESO A LA TARJETA
# =====================================================================================
def es_administrador():
    if platform.system() == "Windows":
        try:
            import ctypes
            return bool(ctypes.windll.shell32.IsUserAnAdmin())
        except Exception:
            return False
    return hasattr(os, "geteuid") and os.geteuid() == 0


def ruta_disco(arg):
    return r"\\.\PhysicalDrive" + arg if (platform.system() == "Windows" and arg.isdigit()) else arg


def listar_discos():
    so = platform.system()
    if so == "Windows":
        cmd = ["powershell", "-NoProfile", "-Command",
               "Get-Disk | Select-Object Number,FriendlyName,BusType,"
               "@{n='GB';e={[math]::Round($_.Size/1GB,1)}} | Format-Table -AutoSize"]
    elif so == "Darwin":
        cmd = ["diskutil", "list"]
    else:
        cmd = ["lsblk", "-o", "NAME,SIZE,MODEL,TRAN,RM"]
    try:
        print(subprocess.run(cmd, capture_output=True, text=True).stdout)
    except Exception as ex:
        print("No pude listar los discos (%s)." % ex)
    print("Elige el disco de la MicroSD por su TAMANO (BusType USB). El script solo lee.")


def abrir_origen(ruta):
    try:
        return open(ruta, "rb", buffering=0)
    except PermissionError:
        raise ErrorDisco("Sin permiso para abrir %s. Abre VS Code COMO ADMINISTRADOR "
                         "(o usa un .bin volcado con HxD)." % ruta)
    except OSError as ex:
        raise ErrorDisco("No pude abrir %s: %s" % (ruta, ex))


# =====================================================================================
#  EXTRACTOR (CP 6.1)
# =====================================================================================
def _tabla_crc():
    tabla = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
        tabla.append(c)
    return tabla


_TABLA_CRC = _tabla_crc()


def crc16_ccitt_false(datos):
    crc = 0xFFFF
    for b in datos:
        crc = ((crc << 8) & 0xFFFF) ^ _TABLA_CRC[((crc >> 8) ^ b) & 0xFF]
    return crc


def decodificar_20bit(b0, b1, b2):
    """3 bytes (20 bits justificados a la izquierda) -> g"""
    v = (((b0 << 16) | (b1 << 8) | b2) >> 4) & 0xFFFFF
    if v & 0x80000:
        v -= 0x100000
    return v / ESCALA_2G


def leer_diag(s):
    if len(s) < SECTOR or s[:4] != b"DIAG" or s[510:512] != b"\x55\xAA":
        return None
    vals = struct.unpack(">25I", s[6:106])
    d = {k: int(v) for k, v in zip(CAMPOS_DIAG, vals)}
    d["id_nodo"] = struct.unpack(">H", s[4:6])[0]
    d["ids_sensor"] = s[106:110].hex().upper()
    return d


def mostrar_diag(d):
    p("\n--- Bloque DIAG (nodo %d) ---" % d["id_nodo"])
    p("  IDs del ADXL355: 0x%s (esperado 0xAD1DED01)" % d["ids_sensor"])
    p("  Pulsos INT1: %d | tramas validas: %d | pulsos/s: %d | ODR: %d Hz"
      % (d["pulsos_INT1"], d["tramas_validas"], d["pulsos_por_segundo"], d["ODR_ADXL355_Hz"]))
    p("  Sectores escritos: %d | overflow de bufer: %d | errores SD: %d | errores checksum: %d"
      % (d["sectores_escritos"], d["overflow_bufer"], d["errores_SD"], d["errores_checksum"]))
    p("  Discrepancias pulso/trama: %d | saltos de ts en tramas: %d" % (d["discrepancias_pulso_trama"], d["saltos_ts_tramas"]))
    p("  Escritura SD [ms]: min %.1f / prom %.1f / max %.1f | ocupacion max. de bufer: %d"
      % (d["t_escritura_min_us"] / 1000, d["t_escritura_prom_us"] / 1000, d["t_escritura_max_us"] / 1000,
         d["ocupacion_max_bufer"]))
    p("  Ternas totales: %d (repetidas %d, desalineaciones FIFO %d, FIFO casi lleno %d)"
      % (d["ternas_totales"], d["ternas_repetidas"], d["desalineaciones_FIFO"], d["veces_FIFO_casi_lleno"]))


def _iter_sectores(f, n_limite):
    """Entrega sectores de 512 bytes leyendo en bloques de 128 sectores (alineado, apto para disco fisico)."""
    entregados = 0
    while n_limite is None or entregados < n_limite:
        k = 128 if n_limite is None else min(128, n_limite - entregados)
        blk = f.read(k * SECTOR)
        if not blk:
            return
        for i in range(len(blk) // SECTOR):
            yield blk[i * SECTOR:(i + 1) * SECTOR]
            entregados += 1
        if len(blk) < k * SECTOR:
            return


def extraer_fuente(f, id_esperado=None):
    """Lee DIAG + sectores de datos de un archivo/unidad abierta. Devuelve un dict con la serie y estadisticas."""
    b0 = f.read(SECTOR)
    if len(b0) < SECTOR:
        raise ErrorDisco("Archivo o unidad demasiado pequena.")
    diag, inicio = None, 0
    if b0[:4] == b"DIAG":
        diag, inicio = leer_diag(b0), SECTOR
    elif b0[:4] == CABECERA:
        diag, inicio = None, 0
    else:
        f.seek((SECTOR_INICIAL - 1) * SECTOR)
        diag, inicio = leer_diag(f.read(SECTOR)), SECTOR_INICIAL * SECTOR

    n_limite = None
    if diag:
        mostrar_diag(diag)
        n = diag["sector_actual"] - SECTOR_INICIAL
        if 0 < n <= 400000:
            n_limite = n
            p("  Se leeran exactamente %d sectores de datos (segun sector_actual del DIAG)." % n)
        else:
            p("  [Aviso] sector_actual del DIAG incoherente (%d); se leera hasta el primer sector sin cabecera."
              % diag["sector_actual"])
    else:
        p("\n[Aviso] No hay bloque DIAG; se leen sectores con cabecera AA55AA55 hasta que cambie el patron.")

    f.seek(inicio)
    ts_l, acc_l = [], []
    est = dict(leidos=0, ok=0, crc=0, inconsistentes=0, marcadores=0, saltos=0, faltantes=0, retrocesos=0,
               relleno_descartado=0)
    node_id, fs_hz, prev_ult = id_esperado, FS_DEFECTO, None
    for buf in _iter_sectores(f, n_limite):
        est["leidos"] += 1
        if buf[:4] != CABECERA:
            if n_limite is None:
                break
            est["crc"] += 1
            p("  [!] Sector #%d sin cabecera AA55AA55 (se omite)" % (est["leidos"] - 1))
            continue
        nid, ts_ini, flags, ts_ult, pps, odr, nv, rep = struct.unpack(">HI B I H H B H", buf[4:22])
        crc_leido, cierre = struct.unpack(">HH", buf[508:512])
        if crc_leido != crc16_ccitt_false(buf[:508]) or cierre != 0x55AA:
            est["crc"] += 1
            p("  [!] Error de CRC16/cierre en sector #%d (se omite)" % (est["leidos"] - 1))
            continue
        if not (1 <= nv <= TERNAS_SECTOR) or (ts_ult - ts_ini) != nv - 1:
            est["inconsistentes"] += 1
            p("  [!] Sector #%d inconsistente (ternas=%d, ts %d..%d)" % (est["leidos"] - 1, nv, ts_ini, ts_ult))
            continue
        if prev_ult is not None and ts_ini != prev_ult + 1:
            if ts_ini <= prev_ult:                      # el tiempo retrocede: datos de un ensayo anterior
                est["retrocesos"] += 1
                p("  [!] El timestamp retrocede en el sector #%d (%d tras %d): datos de un ensayo anterior."
                  % (est["leidos"] - 1, ts_ini, prev_ult))
                if n_limite is None:
                    break
                continue
            est["saltos"] += 1
            est["faltantes"] += ts_ini - prev_ult - 1
        prev_ult = ts_ult
        node_id = nid
        if pps > 0:
            fs_hz = float(pps)
        for i in range(nv):
            b = struct.unpack_from("9B", buf, 22 + i * 9)
            if est["ok"] == 0 and i == 0 and not any(b) and (flags & 0x04):
                # Terna inicial (0,0,0) de relleno del firmware anterior (primera terna del primer sector con la
                # bandera "terna repetida"): no es una medicion. Se descarta para no crear un impacto falso.
                est["relleno_descartado"] = 1
                continue
            if (b[2] & 3) != 1 or (b[5] & 3) != 0 or (b[8] & 3) != 0:
                est["marcadores"] += 1
            ts_l.append(ts_ini + i)
            acc_l.append((decodificar_20bit(b[0], b[1], b[2]),
                          decodificar_20bit(b[3], b[4], b[5]),
                          decodificar_20bit(b[6], b[7], b[8])))
        est["ok"] += 1
    if not ts_l:
        raise ErrorDisco("No se encontraron sectores validos con cabecera AA55AA55.")
    return dict(id=int(node_id) if node_id else (id_esperado or 0), fs=fs_hz, diag=diag, stats=est,
                ts=np.array(ts_l, dtype=np.int64), acc=np.array(acc_l, dtype=np.float64))


def guardar_nodo(res, carpeta):
    n = res["id"]
    ts, acc, fs = res["ts"], res["acc"], res["fs"]
    t = (ts - ts[0]) / fs
    base = os.path.join(carpeta, "nodo%d_colocalizacion_fase6" % n)
    with open(base + ".csv", "w", newline="") as fcsv:
        w = csv.writer(fcsv)
        w.writerow(["timestamp", "tiempo_s", "x_g", "y_g", "z_g"])
        for k in range(len(ts)):
            w.writerow([int(ts[k]), "%.4f" % t[k], "%.6f" % acc[k, 0], "%.6f" % acc[k, 1], "%.6f" % acc[k, 2]])
    arr = np.column_stack([ts.astype(np.float64), t, acc])
    np.save(base + ".npy", arr)
    with open(base + "_diag.json", "w") as fj:
        json.dump({"id": n, "fs_hz": fs, "diag": res["diag"], "stats": res["stats"]}, fj, indent=1)
    e = res["stats"]
    faltan = int(ts[-1] - ts[0] + 1 - len(ts))
    p("\n--- Resumen de extraccion: Nodo %d ---" % n)
    p("  Sectores leidos: %d | validos: %d | con error CRC/cabecera: %d | inconsistentes: %d | retrocesos: %d"
      % (e["leidos"], e["ok"], e["crc"], e["inconsistentes"], e["retrocesos"]))
    p("  Muestras: %d (%.2f s a %.0f Hz) | timestamps %d -> %d" % (len(ts), len(ts) / fs, fs, ts[0], ts[-1]))
    p("  Saltos de timestamp entre sectores: %d | muestras faltantes: %d | marcadores FIFO incorrectos: %d"
      % (e["saltos"], faltan, e["marcadores"]))
    if e.get("relleno_descartado"):
        p("  Terna inicial de relleno (0,0,0) descartada: no es una medicion (el DIAG si la cuenta).")
    if res["diag"]:
        dt = res["diag"]["ternas_totales"]
        n_ext = len(ts) + int(e.get("relleno_descartado", 0))
        p("  Ternas del DIAG: %d -> %s con las extraidas (%d%s)"
          % (dt, "coinciden" if dt == n_ext else "NO coinciden", n_ext, " incl. relleno" if e.get("relleno_descartado") else ""))
    p("  Guardado: %s.csv / .npy / _diag.json" % os.path.basename(base))
    return base


def extraer_de_origen(disco=None, ruta_bin=None, id_esperado=None):
    if disco is not None:
        if str(disco).strip() == "0":
            raise ErrorDisco("Por seguridad se bloquea el disco 0 (sistema operativo).")
        f = abrir_origen(ruta_disco(str(disco).strip()))
    else:
        f = abrir_origen(ruta_bin)
    with f:
        res = extraer_fuente(f, id_esperado)
    if id_esperado and res["id"] != id_esperado:
        p("  [AVISO] Se esperaba el nodo %d pero la tarjeta dice nodo %d; se guarda como nodo %d."
          % (id_esperado, res["id"], res["id"]))
    guardar_nodo(res, carpeta_salida())
    return res


# =====================================================================================
#  ANALISIS (CP 6.2)
# =====================================================================================
def cargar_nodo(carpeta, n):
    ruta = os.path.join(carpeta, "nodo%d_colocalizacion_fase6.npy" % n)
    if not os.path.exists(ruta):
        raise ErrorDisco("No encuentro %s. Extrae primero el nodo %d (opcion [1])." % (ruta, n))
    arr = np.load(ruta)
    info = {}
    rj = os.path.join(carpeta, "nodo%d_colocalizacion_fase6_diag.json" % n)
    if os.path.exists(rj):
        with open(rj) as fj:
            info = json.load(fj)
    return dict(ts=np.rint(arr[:, 0]).astype(np.int64), acc=arr[:, 2:5].astype(np.float64),
                fs=float(info.get("fs_hz", FS_DEFECTO)), diag=info.get("diag"),
                relleno=int(info.get("stats", {}).get("relleno_descartado", 0)))


def pearson(a, b):
    a = a - a.mean()
    b = b - b.mean()
    n = np.linalg.norm(a) * np.linalg.norm(b)
    return float(np.dot(a, b) / n) if n > 0 else 0.0


def xcorr(a, b, max_lag):
    """Correlacion cruzada normalizada para |lag| <= max_lag muestras. Devuelve (lags, corr)."""
    a = a - a.mean()
    b = b - b.mean()
    norm = np.linalg.norm(a) * np.linalg.norm(b)
    if norm == 0:
        return np.array([0]), np.array([0.0])
    na, nb = len(a), len(b)
    nfft = 1 << (na + nb - 1).bit_length()
    full = np.fft.irfft(np.fft.rfft(b, nfft) * np.conj(np.fft.rfft(a, nfft)), nfft)
    corr = np.concatenate((full[-(na - 1):], full[:nb])) / norm
    lags = np.arange(-(na - 1), nb)
    m = np.abs(lags) <= max_lag
    return lags[m], corr[m]


def mejor_lag(a, b, max_lag):
    lags, corr = xcorr(a, b, max_lag)
    i = int(np.argmax(corr))
    return float(corr[i]), int(lags[i])


def pasabajos(x, fc, fs):
    X = np.fft.rfft(x - x.mean())
    X[np.fft.rfftfreq(len(x), 1.0 / fs) > fc] = 0
    return np.fft.irfft(X, len(x))


def detectar_eventos(ts, acc, fs, umbral=None):
    d = np.linalg.norm(acc - np.median(acc, axis=0), axis=1)
    idx = np.nonzero(d >= (UMBRAL_EVENTO_G if umbral is None else umbral))[0]
    if len(idx) == 0:
        return dict(onset=np.array([], dtype=np.int64), pico=np.array([], dtype=np.int64),
                    amp=np.array([]), recorte=np.array([], dtype=bool)), d
    cortes = np.nonzero(np.diff(ts[idx]) > SILENCIO_EVENTO_S * fs)[0] + 1
    ini, onset, pico, amp, rec = 0, [], [], [], []
    for fin in list(cortes) + [len(idx)]:
        g = idx[ini:fin]
        k = g[int(np.argmax(d[g]))]
        onset.append(ts[g[0]])
        pico.append(ts[k])
        amp.append(d[k])
        rec.append(bool(np.any(np.abs(acc[g[0]:g[-1] + 1]) >= UMBRAL_RECORTE_G)))
        ini = fin
    return dict(onset=np.array(onset, dtype=np.int64), pico=np.array(pico, dtype=np.int64),
                amp=np.array(amp), recorte=np.array(rec)), d


def continuidad(nombre, ts, fs):
    dd = np.diff(ts)
    saltos = dd[dd > 1]
    faltan = int(np.sum(saltos - 1))
    retro = int(np.sum(dd <= 0))
    p("  %-7s %6d muestras | ts %d -> %d (%.2f s) | saltos: %d | faltantes: %d | repetidos/retrocesos: %d"
      % (nombre, len(ts), ts[0], ts[-1], len(ts) / fs, len(saltos), faltan, retro))
    for i in np.nonzero(dd > 1)[0][:5]:
        p("          salto en ts=%d (t=%.2f s): faltan %d muestras" % (ts[i], (ts[i] - ts[0]) / fs, dd[i] - 1))
    return faltan == 0 and retro == 0


def _plt():
    try:
        import matplotlib.pyplot as plt
        return plt
    except ImportError:
        return None


def fig_ventana(t, A, B, t0, ancho, ruta, fs, mostrar=False):
    plt = _plt()
    if plt is None:
        p("(sin matplotlib: pip install matplotlib)")
        return None
    t1 = min(t[-1], t0 + ancho)
    m = (t >= t0) & (t <= t1)
    if np.sum(m) < 10:
        p("Ventana fuera de rango o con muy pocas muestras (el registro dura %.1f s)." % t[-1])
        return None
    tw = t[m]
    a = A[m] - A[m].mean(axis=0)
    b = B[m] - B[m].mean(axis=0)
    fig, axs = plt.subplots(3, 1, figsize=(10.5, 7.2), sharex=True)
    for i, eje in enumerate("XYZ"):
        r0 = pearson(a[:, i], b[:, i])
        rn, ln = mejor_lag(a[:, i], b[:, i], LAG_ESTRECHO_MUESTRAS)
        axs[i].plot(tw, a[:, i], lw=1.0, color="#1f77b4", label="Nodo A (Nodo 1)")
        axs[i].plot(tw, b[:, i], lw=1.0, ls="--", color="#ff7f0e", label="Nodo B (Nodo 2)")
        axs[i].set_ylabel("$\\Delta a_%s$ [g]" % eje, fontsize=9.5)
        axs[i].set_title("Canal %s — Ventana [%.1f s a %.1f s] | $r(0) = %.3f$, $r_{\\max}(\\pm%d\\,m) = %.3f$, "
                         "retardo = %d muestras (%.0f ms)" % (eje, t0, t1, r0, LAG_ESTRECHO_MUESTRAS, rn, ln, ln * 1000.0 / fs),
                         fontsize=9.5)
        axs[i].grid(True, alpha=0.3)
        if i == 0:
            axs[i].legend(loc="upper right", fontsize=8.5)
    axs[-1].set_xlabel("Tiempo [s]", fontsize=9.5)
    fig.tight_layout()
    fig.savefig(ruta, dpi=300)
    if mostrar and "agg" not in plt.get_backend().lower():
        plt.show()
    plt.close(fig)
    p("  -> Figura guardada: %s" % os.path.basename(ruta))
    return ruta


def fig_crosscorr(A, B, fs, ruta):
    plt = _plt()
    if plt is None:
        return
    max_lag = int(round(LAG_ANCHO_MS * fs / 1000.0))
    fig, ax = plt.subplots(figsize=(9.5, 4.5))
    col = {"X": "#1f77b4", "Y": "#2ca02c", "Z": "#d62728"}
    for i, eje in enumerate("XYZ"):
        lags, corr = xcorr(A[:, i], B[:, i], max_lag)
        k = int(np.argmax(corr))
        ax.plot(lags * 1000.0 / fs, corr, lw=1.25, color=col[eje],
                label="Eje %s: $r_{\\max} = %.3f$ ($\\Delta t = %.1f$ ms)" % (eje, corr[k], lags[k] * 1000.0 / fs))
    ax.axvline(0, color="black", ls=":", lw=1.1, label="Sincronismo ideal ($\\tau = 0$ ms)")
    ax.set_title("Correlación cruzada normalizada $r(\\tau)$ — Ensayo de co-localización", fontsize=10.5)
    ax.set_xlabel("Retardo temporal $\\tau$ [ms]")
    ax.set_ylabel("Coeficiente de correlación $r(\\tau)$")
    ax.set_ylim(-0.4, 1.08)
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8.5)
    fig.tight_layout()
    fig.savefig(ruta, dpi=300)
    plt.close(fig)
    p("  -> Figura guardada: %s" % os.path.basename(ruta))


def ventana_mas_activa(t, A, t_ev, ancho, fs):
    """Inicio [s] de la ventana de `ancho` s con mas impactos emparejados (si no hay, la de mas energia)."""
    if t[-1] <= ancho:
        return 0.0
    if len(t_ev):
        mejor, n_mejor = 0.0, -1
        for c in t_ev:
            t0 = float(max(0.0, min(c - 2.0, t[-1] - ancho)))
            n = int(np.sum((t_ev >= t0) & (t_ev <= t0 + ancho)))
            if n > n_mejor:
                mejor, n_mejor = t0, n
        return float(int(mejor))
    dv = np.linalg.norm(A - np.median(A, axis=0), axis=1) ** 2
    n = max(1, int(round(ancho * fs)))
    cs = np.concatenate(([0.0], np.cumsum(dv)))
    e = cs[n:] - cs[:-n]
    return float(int(t[int(np.argmax(e))]))


def analizar(carpeta):
    LOG.clear()
    d1, d2 = cargar_nodo(carpeta, 1), cargar_nodo(carpeta, 2)
    fs = d1["fs"]
    if abs(d1["fs"] - d2["fs"]) > 1e-6:
        p("[AVISO] Los dos nodos tienen distinta frecuencia de muestreo (%.1f / %.1f Hz)." % (d1["fs"], d2["fs"]))
    ts1, a1, ts2, a2 = d1["ts"], d1["acc"], d2["ts"], d2["acc"]
    veredicto = []

    p("=" * 94)
    p("  FASE 6 - ANALISIS DEL ENSAYO DE CO-LOCALIZACION (CP 6.2)")
    p("=" * 94)

    # ---------- [1] continuidad ----------
    p("\n[1] Continuidad por nodo (perdida de muestras)")
    ok1 = continuidad("Nodo 1", ts1, fs)
    ok2 = continuidad("Nodo 2", ts2, fs)
    ts, i1, i2 = np.intersect1d(ts1, ts2, return_indices=True)
    if len(ts) < 100:
        raise ErrorDisco("Menos de 100 timestamps comunes entre los dos nodos.")
    A, B = a1[i1], a2[i2]
    t = (ts - ts[0]) / fs
    p("  Comunes: %d (%.2f s, %.2f min) | solo en Nodo 1: %d | solo en Nodo 2: %d"
      % (len(ts), t[-1], t[-1] / 60, len(ts1) - len(ts), len(ts2) - len(ts)))
    diag_ok, diag_txt = True, []
    for nom, d, ts_n in (("Nodo 1", d1, ts1), ("Nodo 2", d2, ts2)):
        dg = d["diag"]
        if dg:
            malo = dg["overflow_bufer"] or dg["errores_SD"] or dg["errores_checksum"] or dg["desalineaciones_FIFO"] \
                or dg["discrepancias_pulso_trama"] or dg["saltos_ts_tramas"]
            coincide = dg["ternas_totales"] == len(ts_n) + d["relleno"]
            p("  DIAG %s: overflow=%d, errores SD=%d, checksum=%d, desalineaciones=%d, discrepancias=%d | ternas %d vs %d -> %s"
              % (nom, dg["overflow_bufer"], dg["errores_SD"], dg["errores_checksum"], dg["desalineaciones_FIFO"],
                 dg["discrepancias_pulso_trama"], dg["ternas_totales"], len(ts_n) + d["relleno"], "coinciden" if coincide else "NO coinciden"))
            diag_ok &= (not malo) and coincide
        else:
            diag_txt.append(nom)
    if diag_txt:
        p("  (sin DIAG para: %s; esa comprobacion no se pudo hacer)" % ", ".join(diag_txt))
    sin_perdidas = ok1 and ok2 and diag_ok
    veredicto.append(("Sin perdida de muestras", sin_perdidas,
                      "timestamps continuos en ambos nodos%s" % (" y DIAG sin errores" if not diag_txt else "")
                      if sin_perdidas else "hay saltos de timestamp o el DIAG reporta errores (ver [1])"))

    # ---------- [2] saturacion ----------
    p("\n[2] Saturacion del sensor (|a| >= %.2f g; tope digital = +-%.3f g)" % (UMBRAL_RECORTE_G, FONDO_ESCALA_G))
    hay_recorte = False
    for nom, acc in (("Nodo 1", a1), ("Nodo 2", a2)):
        c = np.sum(np.abs(acc) >= UMBRAL_RECORTE_G, axis=0)
        hay_recorte |= bool(c.sum())
        p("  %-7s muestras recortadas  X: %d  Y: %d  Z: %d  (|a| maximo = %.3f g)" % (nom, c[0], c[1], c[2], np.max(np.abs(acc))))

    # ---------- [3] impactos ----------
    umbral_ev = UMBRAL_EVENTO_G
    ev1, dev1 = detectar_eventos(ts1, a1, fs, umbral_ev)
    ev2, dev2 = detectar_eventos(ts2, a2, fs, umbral_ev)
    if len(ev1["onset"]) == 0 and len(ev2["onset"]) == 0:        # toques muy suaves: se baja el umbral
        for u in (0.15, 0.10, 0.05):
            ev1, dev1 = detectar_eventos(ts1, a1, fs, u)
            ev2, dev2 = detectar_eventos(ts2, a2, fs, u)
            umbral_ev = u
            if len(ev1["onset"]) or len(ev2["onset"]):
                break
    p("\n[3] Impactos (desviacion vectorial >= %.2f g; un evento termina tras %.1f s sin actividad)"
      % (umbral_ev, SILENCIO_EVENTO_S))
    if umbral_ev != UMBRAL_EVENTO_G:
        p("  [Aviso] con el umbral %.2f g no se detecto ningun impacto; se uso %.2f g (toques muy suaves)."
          % (UMBRAL_EVENTO_G, umbral_ev))
    p("  Eventos: Nodo 1 = %d | Nodo 2 = %d" % (len(ev1["onset"]), len(ev2["onset"])))
    filas_ev, d_on, d_pk, t_ev = [], [], [], []
    sin1 = 0
    usados2 = set()
    for k, on in enumerate(ev1["onset"]):
        if len(ev2["onset"]) == 0:
            sin1 += 1
            continue
        j = int(np.argmin(np.abs(ev2["onset"] - on)))
        if abs(int(ev2["onset"][j]) - int(on)) <= EMPAREJAR_S * fs:
            usados2.add(j)
            d_on.append(int(ev2["onset"][j] - on))
            d_pk.append(int(ev2["pico"][j] - ev1["pico"][k]))
            t_ev.append((on - ts[0]) / fs)
            filas_ev.append([k + 1, "%.2f" % ((on - ts[0]) / fs), int(on), int(ev2["onset"][j]), d_on[-1],
                             int(ev1["pico"][k]), int(ev2["pico"][j]), d_pk[-1], "%.3f" % ev1["amp"][k],
                             "%.3f" % ev2["amp"][j], int(ev1["recorte"][k]), int(ev2["recorte"][j])])
        else:
            sin1 += 1
    sin2 = len(ev2["onset"]) - len(usados2)
    d_on, d_pk = np.array(d_on), np.array(d_pk)
    n_par = len(d_on)
    pct_par = n_par / max(1, max(len(ev1["onset"]), len(ev2["onset"])))
    frac1 = float(np.mean(np.abs(d_on) <= 1)) if n_par else 0.0
    if n_par:
        p("  Emparejados: %d | sin pareja: Nodo 1 = %d, Nodo 2 = %d" % (n_par, sin1, sin2))
        p("  Diferencia del INSTANTE DE INICIO del impacto (Nodo 2 - Nodo 1): media %.2f muestras | max |dif| = %d muestras (%.0f ms)"
          % (d_on.mean(), int(np.abs(d_on).max()), np.abs(d_on).max() * 1000 / fs))
        p("     exactamente 0: %.1f %% | dentro de +-1 muestra (%.0f ms): %.1f %% | dentro de +-3 muestras: %.1f %%"
          % (100 * np.mean(d_on == 0), 1000 / fs, 100 * frac1, 100 * np.mean(np.abs(d_on) <= 3)))
        p("  Diferencia del INSTANTE DEL PICO: media %.2f muestras | max |dif| = %d | dentro de +-1 muestra: %.1f %%"
          % (d_pk.mean(), int(np.abs(d_pk).max()), 100 * np.mean(np.abs(d_pk) <= 1)))
        p("     (el pico es menos fiable que el inicio en rafagas de varios golpes o con saturacion)")
    per = np.diff(ev1["onset"]) / fs if len(ev1["onset"]) > 1 else np.array([])
    if len(per):
        p("  Intervalo entre impactos (Nodo 1): mediana %.2f s | min %.2f | max %.2f | esperado ~%.1f s"
          % (np.median(per), per.min(), per.max(), PERIODO_ESPERADO_S))
        for k in np.nonzero(per > 1.5 * PERIODO_ESPERADO_S)[0][:8]:
            t_k = (ev1["onset"][k] - ts1[0]) / fs
            p("     intervalo largo de %.1f s tras el impacto de t = %.1f s (si falta en AMBOS nodos es un toque omitido, no perdida)"
              % (per[k], t_k))
    p("  Impactos con muestras recortadas: Nodo 1 = %d, Nodo 2 = %d" % (int(ev1["recorte"].sum()), int(ev2["recorte"].sum())))
    ok_ev = n_par > 0 and pct_par >= CRIT_EVENTOS_PAREADOS and frac1 >= CRIT_DENTRO_1_MUESTRA
    veredicto.append(("Los picos coinciden en el tiempo", ok_ev,
                      "%d impactos emparejados (%.0f %%), %.0f %% dentro de +-1 muestra, max |dif| = %d muestras"
                      % (n_par, 100 * pct_par, 100 * frac1, int(np.abs(d_on).max()) if n_par else 0)))

    # ---------- [4] ventanas ----------
    p("\n[4] Ventanas deslizantes de %.0f s (paso %.0f s)" % (VENTANA_S, PASO_S))
    p("  r0 = r en retardo 0 | Ln = retardo con |lag| <= %d muestras | Lw = retardo con |lag| <= %.0f ms"
      % (LAG_ESTRECHO_MUESTRAS, LAG_ANCHO_MS))
    p("  (~ = ese eje no tiene senal comun en la ventana: r max < %.2f; su retardo se ignora)" % UMBRAL_R_LAG)
    p("  %-14s %7s | %-17s | %-17s | %-17s | %s" % ("Ventana [s]", "RMSz mg", "X: r0  Ln  Lw", "Y: r0  Ln  Lw", "Z: r0  Ln  Lw", "Estado"))
    p("  " + "-" * 102)
    tc, rms, R0, RM, LN, LW, filas_v = [], [], [], [], [], [], []
    ln_malas = lw_solo = sin_senal = 0
    max_ancho = int(round(LAG_ANCHO_MS * fs / 1000.0))
    t0 = 0.0
    while t0 + VENTANA_S <= t[-1] + 0.01:
        m = (t >= t0) & (t <= t0 + VENTANA_S)
        aw, bw = A[m], B[m]
        rms.append(float(np.sqrt(np.mean((aw[:, 2] - aw[:, 2].mean()) ** 2)) * 1000))
        r0e, rme, lne, lwe, txt, sig = [], [], [], [], [], []
        for e in range(3):
            r0 = pearson(aw[:, e], bw[:, e])
            rn, ln = mejor_lag(aw[:, e], bw[:, e], LAG_ESTRECHO_MUESTRAS)
            rw, lw = mejor_lag(aw[:, e], bw[:, e], max_ancho)
            hay_senal = rn >= UMBRAL_R_LAG
            if not hay_senal:                      # sin senal comun el retardo es ruido: no cuenta
                ln, lw = 0, 0
            sig.append(hay_senal)
            r0e.append(r0); rme.append(rw); lne.append(ln); lwe.append(lw)
            txt.append("%5.3f %3d %4d%s" % (r0, ln, lw, "" if hay_senal else "~"))
        hay_ln, hay_lw = any(x != 0 for x in lne), any(x != 0 for x in lwe)
        if not any(sig):
            estado = "sin senal comun (~)"
            sin_senal += 1
        else:
            estado = "OK" if not hay_ln and not hay_lw else (
                "ALERTA (retardo real <= %d muestras)" % LAG_ESTRECHO_MUESTRAS if hay_ln else "lobulo lateral (Ln = 0)")
        ln_malas += int(hay_ln)
        lw_solo += int(hay_lw and not hay_ln)
        p("  [%5.1f-%5.1f] %7.1f | %-17s | %-17s | %-17s | %s" % (t0, t0 + VENTANA_S, rms[-1], txt[0], txt[1], txt[2], estado))
        tc.append(t0 + VENTANA_S / 2); R0.append(r0e); RM.append(rme); LN.append(lne); LW.append(lwe)
        filas_v.append([t0, t0 + VENTANA_S, "%.2f" % rms[-1]] + ["%.4f" % x for x in r0e] + lne + lwe)
        t0 += PASO_S
    R0, RM, LN, LW = map(np.array, (R0, RM, LN, LW))
    nv = len(tc)
    p("  " + "-" * 102)
    p("  Ventanas: %d | con retardo estrecho != 0: %d | solo lobulo lateral en el rango ancho: %d | sin senal comun: %d | limpias: %d"
      % (nv, ln_malas, lw_solo, sin_senal, nv - ln_malas - lw_solo - sin_senal))
    p("  r0 medio por eje  X: %.3f  Y: %.3f  Z: %.3f  (minimo %.3f)" % (*R0.mean(axis=0), R0.min()))
    # deriva: primer y ultimo minuto en el eje con mayor correlacion global
    r_glob = [pearson(A[:, e], B[:, e]) for e in range(3)]
    ed = int(np.argmax(r_glob))
    mi = t <= min(60.0, t[-1] / 2)
    mf = t >= max(0.0, t[-1] - 60.0)
    r_i, lag_i = mejor_lag(A[mi, ed] - A[mi, ed].mean(), B[mi, ed] - B[mi, ed].mean(), LAG_ESTRECHO_MUESTRAS)
    r_f, lag_f = mejor_lag(A[mf, ed] - A[mf, ed].mean(), B[mf, ed] - B[mf, ed].mean(), LAG_ESTRECHO_MUESTRAS)
    deriva_ok = (r_i >= UMBRAL_R_LAG) and (r_f >= UMBRAL_R_LAG)
    if not deriva_ok:
        lag_i = lag_f = 0
    p("  Deriva (eje %s, busqueda +-%d muestras): primer minuto %d muestras | ultimo minuto %d muestras | variacion %d muestras (%.0f ms)"
      % ("XYZ"[ed], LAG_ESTRECHO_MUESTRAS, lag_i, lag_f, lag_f - lag_i, (lag_f - lag_i) * 1000 / fs))
    if not deriva_ok:
        p("  (el primer o el ultimo minuto no tiene senal comun suficiente: r = %.2f / %.2f < %.2f; deriva no evaluable)"
          % (r_i, r_f, UMBRAL_R_LAG))
    ok_lag = (ln_malas == 0) and (lag_f == lag_i)
    veredicto.append(("Sin desfase acumulativo", ok_lag,
                      "ninguna ventana con retardo real y deriva de %d muestras entre el primer y el ultimo minuto%s"
                      % (lag_f - lag_i, "" if deriva_ok else " (deriva no evaluable: poca senal en esos minutos)")
                      if ok_lag else "%d ventanas con retardo real (ver [4]) o deriva de %d muestras" % (ln_malas, lag_f - lag_i)))
    if lw_solo:
        p("  Nota: %d ventanas solo tienen retardo en el rango ancho con Ln = 0: es el maximo secundario de la correlacion"
          " (lobulo lateral), no un desfase real." % lw_solo)

    # ---------- [5] diagnostico ----------
    p("\n[5] Correlacion global en retardo 0 (registro completo)")
    p("  %-22s %8s %8s %8s" % ("Filtro pasabajos", "X", "Y", "Z"))
    p("  %-22s %8.3f %8.3f %8.3f" % ("sin filtrar", *r_glob))
    for fc in CORTES_HZ:
        p("  %-22s %8.3f %8.3f %8.3f" % ("<= %.0f Hz" % fc, *[pearson(pasabajos(A[:, e], fc, fs), pasabajos(B[:, e], fc, fs)) for e in range(3)]))
    p("  Si r sube al filtrar: la diferencia esta en las frecuencias altas (aliasing/jitter de muestreo).")
    p("  Si sigue baja: montaje/orientacion de ejes, o poca energia bajo el corte (domina el ruido). Interpretalo con cuidado.")
    dA = np.linalg.norm(A - np.median(A, axis=0), axis=1)
    dB = np.linalg.norm(B - np.median(B, axis=0), axis=1)
    r_vec0 = pearson(dA, dB)
    r_vec, lag_vec = mejor_lag(dA, dB, LAG_ESTRECHO_MUESTRAS)
    p("  Magnitud vectorial |Delta a| (no depende de como esten orientados los ejes): r(0) = %.3f | r max (+-%d muestras) = %.3f en retardo %d muestras"
      % (r_vec0, LAG_ESTRECHO_MUESTRAS, r_vec, lag_vec))

    # ---------- veredicto ----------
    p("\n" + "=" * 94)
    p("  VEREDICTO CP 6.2 (criterios propuestos; los umbrales se ajustan en la configuracion)")
    p("=" * 94)
    for nombre, ok, detalle in veredicto:
        p("  [%s] %s: %s" % ("OK     " if ok else "REVISAR", nombre, detalle))
    p("  [INFO   ] Correlacion r(0) media X/Y/Z = %.2f / %.2f / %.2f: %s"
      % (*R0.mean(axis=0), "alta" if R0.mean() >= 0.9 else "moderada: no se debe afirmar que las formas de onda son identicas"))
    if hay_recorte:
        p("  [AVISO  ] Hay muestras saturadas en +-2 g: las amplitudes de los picos mayores no son fiables;"
          " la coincidencia se afirma en el TIEMPO, no en la amplitud.")

    # ---------- exportes ----------
    p("\nArchivos generados:")
    with open(os.path.join(carpeta, "colocalizacion_alineada_fase6.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["timestamp", "tiempo_s", "x1_g", "y1_g", "z1_g", "x2_g", "y2_g", "z2_g"])
        for k in range(len(ts)):
            w.writerow([int(ts[k]), "%.4f" % t[k]] + ["%.6f" % v for v in A[k]] + ["%.6f" % v for v in B[k]])
    p("  colocalizacion_alineada_fase6.csv")
    np.save(os.path.join(carpeta, "colocalizacion_alineada_fase6.npy"), np.column_stack([ts.astype(np.float64), t, A, B]))
    p("  colocalizacion_alineada_fase6.npy  (columnas: timestamp, t_s, x1, y1, z1, x2, y2, z2 en g)")
    with open(os.path.join(carpeta, "eventos_fase6.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["evento", "t_s", "inicio_n1_ts", "inicio_n2_ts", "dif_inicio_muestras", "pico_n1_ts", "pico_n2_ts",
                    "dif_pico_muestras", "amp_n1_g", "amp_n2_g", "recorte_n1", "recorte_n2"])
        w.writerows(filas_ev)
    p("  eventos_fase6.csv")
    with open(os.path.join(carpeta, "ventanas_fase6.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_ini_s", "t_fin_s", "rms_z_mg", "r0_x", "r0_y", "r0_z", "lag_estrecho_x", "lag_estrecho_y",
                    "lag_estrecho_z", "lag_ancho_x", "lag_ancho_y", "lag_ancho_z"])
        w.writerows(filas_v)
    p("  ventanas_fase6.csv")
    resumen = dict(
        fs_hz=fs, muestras_comunes=int(len(ts)), duracion_s=float(t[-1]), umbral_evento_g=float(umbral_ev),
        nodo1=dict(muestras=int(len(ts1)), ts_ini=int(ts1[0]), ts_fin=int(ts1[-1]), impactos=int(len(ev1["onset"]))),
        nodo2=dict(muestras=int(len(ts2)), ts_ini=int(ts2[0]), ts_fin=int(ts2[-1]), impactos=int(len(ev2["onset"]))),
        impactos_emparejados=int(n_par), fraccion_emparejados=float(pct_par), fraccion_dentro_1_muestra=float(frac1),
        max_dif_inicio_muestras=int(np.abs(d_on).max()) if n_par else None,
        r0_medio_xyz=[float(x) for x in R0.mean(axis=0)], r_magnitud_vectorial_0=float(r_vec0),
        ventanas=int(nv), ventanas_con_retardo=int(ln_malas), ventanas_sin_senal=int(sin_senal),
        deriva_muestras=int(lag_f - lag_i), deriva_evaluable=bool(deriva_ok),
        veredicto=[dict(criterio=n_, ok=bool(o_), detalle=d_) for n_, o_, d_ in veredicto])
    with open(os.path.join(carpeta, "resumen_fase6.json"), "w", encoding="utf-8") as fj:
        json.dump(resumen, fj, indent=1, ensure_ascii=False)
    p("  resumen_fase6.json")

    # ---------- figuras ----------
    plt = _plt()
    if plt is None:
        p("  (sin matplotlib: pip install matplotlib para generar las figuras)")
    else:
        # figura principal: la ventana de 30 s con mas impactos (donde se aprecia mejor la coincidencia)
        t_ini = ventana_mas_activa(t, A, np.array(t_ev), VENTANA_FIGURA_S, fs)
        fig_ventana(t, A, B, t_ini, VENTANA_FIGURA_S, os.path.join(carpeta, "ventana_fase6_%ds_%ds.png" % (
            int(t_ini), int(min(t[-1], t_ini + VENTANA_FIGURA_S)))), fs)
        # la misma ventana, con el nombre que usa el informe
        fig_ventana(t, A, B, t_ini, VENTANA_FIGURA_S, os.path.join(carpeta, "fig_py_colocalizacion.png"), fs)
        t_fin_v = max(0.0, t[-1] - VENTANA_FIGURA_S)
        if t_fin_v > t_ini + VENTANA_FIGURA_S:
            fig_ventana(t, A, B, float(int(t_fin_v)), VENTANA_FIGURA_S, os.path.join(carpeta, "ventana_fase6_%ds_%ds.png" % (
                int(t_fin_v), int(min(t[-1], int(t_fin_v) + VENTANA_FIGURA_S)))), fs)
        fig_crosscorr(A, B, fs, os.path.join(carpeta, "fig_py_crosscorr.png"))

        tc = np.array(tc)
        fig, ax = plt.subplots(3, 1, figsize=(10.5, 8.2), sharex=True)
        ax[0].plot(tc, rms, "o-", ms=3.5, lw=1.2, color="#333333")
        ax[0].set_ylabel("RMS $\\Delta a_Z$ [mg]")
        ax[0].grid(alpha=0.3)
        ax[0].set_title("Validación por ventanas deslizantes de %.0f s (paso %.0f s)" % (VENTANA_S, PASO_S), fontsize=10.5)
        col = ["#1f77b4", "#2ca02c", "#d62728"]
        for e, nm in enumerate("XYZ"):
            ax[1].plot(tc, R0[:, e], "o-", ms=3.5, lw=1.2, color=col[e], label="r(0) eje " + nm)
            ax[1].plot(tc, RM[:, e], "--", lw=0.8, color=col[e], alpha=0.6)
            ax[2].plot(tc, LN[:, e], "o-", ms=3.5, lw=1.2, color=col[e], label="eje %s (±%d muestras)" % (nm, LAG_ESTRECHO_MUESTRAS))
            ax[2].plot(tc, LW[:, e], "s", ms=6, mfc="none", color=col[e], alpha=0.8)
        ax[1].set_ylabel("Correlación\n(r(0) lleno, r máx. ancho discontinuo)")
        ax[1].set_ylim(0, 1.05)
        ax[1].grid(alpha=0.3)
        ax[1].legend(loc="lower right", fontsize=8)
        ax[2].axhline(0, color="k", ls=":", lw=1)
        ax[2].set_ylabel("Retardo [muestras]\n(○ = búsqueda ±%.0f ms)" % LAG_ANCHO_MS)
        ax[2].set_xlabel("Tiempo central de ventana [s]")
        ax[2].grid(alpha=0.3)
        ax[2].legend(loc="upper right", fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(carpeta, "fig_py_validacion_ventanas.png"), dpi=300)
        plt.close(fig)
        p("  -> Figura guardada: fig_py_validacion_ventanas.png")

        if n_par:
            fig, ax = plt.subplots(2, 1, figsize=(10.5, 6.2))
            ax[0].axhspan(-1000 / fs, 1000 / fs, color="#cccccc", alpha=0.5, label="±1 muestra (%.0f ms)" % (1000 / fs))
            ax[0].stem(t_ev, d_on * 1000 / fs, basefmt=" ")
            ax[0].set_ylabel("Δt del inicio, Nodo 2 − Nodo 1 [ms]")
            ax[0].set_xlabel("Tiempo del impacto [s]")
            ax[0].grid(alpha=0.3)
            ax[0].legend(fontsize=8)
            ax[0].set_title("Coincidencia temporal de los impactos entre nodos (%d impactos emparejados)" % n_par, fontsize=10.5)
            if len(per):
                ax[1].plot((ev1["onset"][1:] - ts1[0]) / fs, per, "o-", ms=3.5, lw=1)
                ax[1].axhline(PERIODO_ESPERADO_S, color="k", ls=":", lw=1, label="periodo esperado")
                ax[1].set_ylabel("Intervalo entre impactos [s]")
                ax[1].set_xlabel("Tiempo [s]")
                ax[1].grid(alpha=0.3)
                ax[1].legend(fontsize=8)
            fig.tight_layout()
            fig.savefig(os.path.join(carpeta, "fig_py_eventos.png"), dpi=300)
            plt.close(fig)
            p("  -> Figura guardada: fig_py_eventos.png")

        # resumen del ensayo completo
        def bloque_max(x, n):
            m_ = len(x) // n * n
            return x[:m_].reshape(-1, n).max(axis=1)
        nb = max(1, int(round(fs / 10)))
        fig, ax = plt.subplots(figsize=(11, 4.2))
        for ts_n, dev, c, ls_, nom in ((ts1, dev1, "#1f77b4", "-", "Nodo A (Nodo 1)"), (ts2, dev2, "#ff7f0e", "--", "Nodo B (Nodo 2)")):
            ax.plot(((ts_n[:len(dev) // nb * nb:nb] - ts[0]) / fs) / 60.0, bloque_max(dev, nb), lw=0.9, ls=ls_, color=c, label=nom)
        if len(ev1["onset"]):
            ax.plot(((ev1["onset"] - ts[0]) / fs) / 60.0, np.full(len(ev1["onset"]), UMBRAL_EVENTO_G), "kv", ms=4, label="impactos detectados")
        ax.set_xlabel("Tiempo [min]")
        ax.set_ylabel("Desviación vectorial máx. por 0.1 s [g]")
        ax.set_title("Ensayo de co-localización completo: actividad de ambos nodos", fontsize=10.5)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="upper right")
        fig.tight_layout()
        fig.savefig(os.path.join(carpeta, "fig_py_resumen_ensayo.png"), dpi=300)
        plt.close(fig)
        p("  -> Figura guardada: fig_py_resumen_ensayo.png")

    with open(os.path.join(carpeta, "reporte_fase6.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(LOG) + "\n")
    print("\nReporte guardado: reporte_fase6.txt")
    return 0


def preparar_alineado(carpeta):
    d1, d2 = cargar_nodo(carpeta, 1), cargar_nodo(carpeta, 2)
    ts, i1, i2 = np.intersect1d(d1["ts"], d2["ts"], return_indices=True)
    return (ts - ts[0]) / d1["fs"], d1["acc"][i1], d2["acc"][i2], d1["fs"]


def visor_interactivo(carpeta, mostrar=True):
    """Visor con deslizadores: t0 y ancho de la ventana. Tecla 'w' = guardar la ventana actual como PNG."""
    plt = _plt()
    if plt is None:
        p("(sin matplotlib: pip install matplotlib)")
        return None
    from matplotlib.widgets import Slider
    t, A, B, fs = preparar_alineado(carpeta)
    A0 = A - np.median(A, axis=0)
    B0 = B - np.median(B, axis=0)
    T = float(t[-1])
    fig, axs = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    fig.subplots_adjust(bottom=0.17, top=0.93, hspace=0.5)
    la, lb = [], []
    for i, eje in enumerate("XYZ"):
        a_, = axs[i].plot([], [], lw=1.0, color="#1f77b4", label="Nodo A (Nodo 1)")
        b_, = axs[i].plot([], [], lw=1.0, ls="--", color="#ff7f0e", label="Nodo B (Nodo 2)")
        la.append(a_)
        lb.append(b_)
        axs[i].set_ylabel("$\\Delta a_%s$ [g]" % eje)
        axs[i].grid(True, alpha=0.3)
    axs[0].legend(loc="upper right", fontsize=8.5)
    axs[-1].set_xlabel("Tiempo [s]")
    s_t0 = Slider(fig.add_axes([0.12, 0.085, 0.76, 0.025]), "t0 [s]", 0.0, max(1.0, T - 1.0), valinit=0.0)
    s_w = Slider(fig.add_axes([0.12, 0.04, 0.76, 0.025]), "ancho [s]", 1.0, max(2.0, min(300.0, T)),
                 valinit=max(1.0, min(VENTANA_FIGURA_S, T)))
    estado = {}

    def actualizar(_=None):
        t0, w = float(s_t0.val), float(s_w.val)
        t1 = min(T, t0 + w)
        m = (t >= t0) & (t <= t1)
        if int(m.sum()) < 10:
            return
        tw = t[m]
        for i, eje in enumerate("XYZ"):
            a_, b_ = A0[m, i], B0[m, i]
            la[i].set_data(tw, a_)
            lb[i].set_data(tw, b_)
            lo, hi = min(a_.min(), b_.min()), max(a_.max(), b_.max())
            pad = 0.06 * (hi - lo) + 1e-6
            axs[i].set_xlim(tw[0], tw[-1])
            axs[i].set_ylim(lo - pad, hi + pad)
            r0 = pearson(a_, b_)
            rn, ln = mejor_lag(a_, b_, LAG_ESTRECHO_MUESTRAS)
            axs[i].set_title("Canal %s | [%.1f s a %.1f s] | $r(0) = %.3f$, $r_{\\max}(\\pm%d\\,m) = %.3f$, "
                             "retardo = %d muestras (%.0f ms)" % (eje, t0, t1, r0, LAG_ESTRECHO_MUESTRAS, rn, ln, ln * 1000.0 / fs),
                             fontsize=9)
        estado["t0"], estado["t1"] = t0, t1
        fig.canvas.draw_idle()

    def tecla(ev):
        if ev.key == "w" and "t0" in estado:
            ruta = os.path.join(carpeta, "ventana_fase6_%ds_%ds.png" % (int(estado["t0"]), int(estado["t1"])))
            fig.savefig(ruta, dpi=300)
            print("  -> Figura guardada: %s" % os.path.basename(ruta))

    s_t0.on_changed(actualizar)
    s_w.on_changed(actualizar)
    fig.canvas.mpl_connect("key_press_event", tecla)
    actualizar()
    print("Visor: mueve los deslizadores (t0 / ancho); tecla 'w' guarda la ventana actual como PNG; cierra la ventana para volver.")
    if mostrar:
        plt.show()
    return fig, s_t0, s_w


def ventana_interactiva(carpeta):
    t, A, B, fs = preparar_alineado(carpeta)
    print("\nRegistro alineado: %.1f s (%.2f min). Ventana tipica: 30 s." % (t[-1], t[-1] / 60))
    while True:
        try:
            t0 = float(input("  Tiempo inicial t0 [0 a %.1f s]: " % max(0.0, t[-1] - 1)).strip())
            ancho = float(input("  Ancho de la ventana en segundos [30]: ").strip() or "30")
        except ValueError:
            print("  Entrada invalida: escribe numeros.")
            continue
        t1 = min(t[-1], t0 + ancho)
        ruta = os.path.join(carpeta, "ventana_fase6_%ds_%ds.png" % (int(t0), int(t1)))
        r = fig_ventana(t, A, B, t0, ancho, ruta, fs, mostrar=MOSTRAR_VENTANAS)
        if r and input("  ¿Guardar tambien como figura principal del informe (fig_py_colocalizacion.png)? (s/n): ").strip().lower() == "s":
            fig_ventana(t, A, B, t0, ancho, os.path.join(carpeta, "fig_py_colocalizacion.png"), fs)
        if input("  ¿Otra ventana? (s/n): ").strip().lower() != "s":
            break


# =====================================================================================
#  MENU Y LINEA DE COMANDOS
# =====================================================================================
def pedir_extraccion(nodo=None):
    if nodo:
        print("\n--- Extraccion del NODO %d ---" % nodo)
    origen = input("Origen: [u] unidad USB MicroSD  /  [b] archivo .bin : ").strip().lower()
    if nodo is None:
        t = input("Numero de nodo que vas a extraer (1 o 2, Enter = deducirlo de la tarjeta): ").strip()
        nodo = int(t) if t.isdigit() else None
    if origen == "u":
        listar_discos()
        idx = input("Numero de disco de la MicroSD (columna Number): ").strip()
        return extraer_de_origen(disco=idx, id_esperado=nodo)
    ruta = input("Ruta al archivo .bin: ").strip().strip('"')
    return extraer_de_origen(ruta_bin=ruta, id_esperado=nodo)


def menu():
    print("=" * 70)
    print("  FASE 6 - SUITE COMPLETA (extraccion + analisis + figuras)")
    print("=" * 70)
    if not es_administrador():
        print("AVISO: no estas como administrador; para leer la MicroSD directo abre VS Code con\n"
              "'Ejecutar como administrador' (o usa archivos .bin).\n")
    carpeta = carpeta_salida()
    while True:
        print("\n  [1] Extraer una tarjeta o .bin  -> .csv / .npy")
        print("  [2] Analizar el ensayo (ambos nodos): validacion, tablas y figuras")
        print("  [3] Explorar una ventana de tiempo (interactivo)")
        print("  [4] TODO: extraer Nodo 1, extraer Nodo 2 y analizar")
        print("  [5] Visor interactivo con deslizadores (t0 y ancho)")
        print("  [0] Salir")
        op = input("\nOpcion: ").strip()
        try:
            if op == "1":
                pedir_extraccion()
            elif op == "2":
                analizar(carpeta)
            elif op == "3":
                ventana_interactiva(carpeta)
            elif op == "4":
                pedir_extraccion(1)
                input("\nAhora inserta la tarjeta del NODO 2 (o prepara su .bin) y pulsa Enter...")
                pedir_extraccion(2)
                analizar(carpeta)
            elif op == "5":
                visor_interactivo(carpeta)
            elif op == "0":
                break
            else:
                print("Opcion no valida.")
        except ErrorDisco as ex:
            print("ERROR:", ex)
        except Exception as ex:
            print("ERROR inesperado: %s: %s" % (type(ex).__name__, ex))
    input("\nPresiona Enter para salir...")
    return 0


def main():
    if len(sys.argv) == 1:
        return menu()
    ap = argparse.ArgumentParser(description="Fase 6: suite completa (solo lectura)")
    sub = ap.add_subparsers(dest="cmd")
    e = sub.add_parser("extraer")
    e.add_argument("--bin")
    e.add_argument("--disco")
    e.add_argument("--nodo", type=int)
    sub.add_parser("analizar")
    sub.add_parser("visor")
    v = sub.add_parser("ventana")
    v.add_argument("--t0", type=float, required=True)
    v.add_argument("--ancho", type=float, default=30.0)
    v.add_argument("--principal", action="store_true")
    t = sub.add_parser("todo")
    t.add_argument("--bin1", required=True)
    t.add_argument("--bin2", required=True)
    a = ap.parse_args()
    carpeta = carpeta_salida()
    try:
        if a.cmd == "extraer":
            if not a.bin and a.disco is None:
                ap.error("indica --bin o --disco")
            extraer_de_origen(disco=a.disco, ruta_bin=a.bin, id_esperado=a.nodo)
        elif a.cmd == "analizar":
            analizar(carpeta)
        elif a.cmd == "visor":
            visor_interactivo(carpeta)
        elif a.cmd == "ventana":
            tt, A, B, fs = preparar_alineado(carpeta)
            t1 = min(tt[-1], a.t0 + a.ancho)
            fig_ventana(tt, A, B, a.t0, a.ancho, os.path.join(carpeta, "ventana_fase6_%ds_%ds.png" % (int(a.t0), int(t1))), fs)
            if a.principal:
                fig_ventana(tt, A, B, a.t0, a.ancho, os.path.join(carpeta, "fig_py_colocalizacion.png"), fs)
        elif a.cmd == "todo":
            extraer_de_origen(ruta_bin=a.bin1, id_esperado=1)
            extraer_de_origen(ruta_bin=a.bin2, id_esperado=2)
            analizar(carpeta)
        else:
            ap.print_help()
            return 2
    except ErrorDisco as ex:
        print("ERROR:", ex)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
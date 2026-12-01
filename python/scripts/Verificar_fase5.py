#!/usr/bin/env python3
"""
Verificador de la Fase 5 (ADXL355 + ping-pong): lee la microSD directo o un volcado .bin. SOLO LECTURA.

USO EN VS CODE: abrir VS Code COMO ADMINISTRADOR, abrir este archivo y pulsar "Run Python File".
Pregunta numero de disco, ID del nodo y tipo de ensayo (reposo / dinamico). Tambien por linea de comandos:
    python verificar_fase5.py --disco 1 --id 1 --ensayo reposo
    python verificar_fase5.py volcado.bin --id 1

Trama de datos (512 bytes, big-endian): 0-3 AA55AA55 | 4-5 ID | 6-9 ts primera terna | 10 banderas |
11-14 ts ultima terna | 15-16 pulsos/s | 17-18 ODR | 19 ternas validas | 20-21 repetidas |
22-507 54 ternas x 9 bytes (X3 X2 X1 Y3 Y2 Y1 Z3 Z2 Z1, 20 bits a la izquierda) | 508-509 CRC16 | 510-511 55AA.
Comprueba: cabecera, ID, CRC16, marcador, ternas validas, ts_ultima - ts_primera = ternas-1, continuidad
de timestamps entre sectores, marcadores del FIFO, y contrasta con el sector de diagnostico (SECTOR_INICIAL-1).
Genera un CSV (ts, tiempo, X, Y, Z en g) y, si hay matplotlib, un PNG con las curvas.

TERNA INICIAL DE RELLENO: con el firmware anterior al arreglo de la siembra, la primera terna del primer
sector era (0,0,0) (terna repetida de arranque, bandera bit2 = 1). Se acepta SOLO si es la primera terna del
primer sector, es toda ceros y el sector trae la bandera de terna repetida. Se avisa y se EXCLUYE del
analisis, del CSV y de la grafica. Cualquier otra terna con marcadores incorrectos sigue siendo un error.
"""
import sys, os, argparse, platform, subprocess, struct, statistics, math, csv

# ============================== CONFIGURACION (VS Code) ==============================
DISCO = ""                 # "" = preguntar. Windows: numero del disco, ej. "1"
ID_NODO = None             # None = preguntar
SECTOR_INICIAL = 8192      # el mismo SECTOR_INICIAL del firmware del nodo
CUENTAS_POR_G = 256000.0   # +-2 g (3.9 ug/LSB)
GUARDAR_CSV = True         # guarda nodo<ID>_<ensayo>_fase5.csv junto a este script
GRAFICAR = True            # guarda nodo<ID>_<ensayo>_fase5.png (requiere: pip install matplotlib)
# =====================================================================================

SECTOR = 512
TERNAS = 54
OFFSET = 22

class ErrorDisco(Exception):
    pass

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

def leer_sectores(ruta, primero, cantidad):
    try:
        f = open(ruta, "rb", buffering=0)
    except PermissionError:
        raise ErrorDisco("Sin permiso para abrir %s. Abre VS Code COMO ADMINISTRADOR." % ruta)
    except OSError as ex:
        raise ErrorDisco("No pude abrir %s: %s" % (ruta, ex))
    datos = bytearray()
    with f:
        f.seek(primero * SECTOR)
        resta = cantidad
        while resta > 0:
            blk = f.read(min(resta, 128) * SECTOR)
            if not blk:
                break
            datos += blk
            resta -= len(blk) // SECTOR
    return bytes(datos)

def _tabla_crc():
    tabla = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
        tabla.append(c)
    return tabla

_TABLA_CRC = _tabla_crc()

def crc16(data, crc=0xFFFF):
    """CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF), por tabla (rapido)."""
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _TABLA_CRC[((crc >> 8) ^ b) & 0xFF]
    return crc

def eje20(b0, b1, b2):
    v = (b0 << 12) | (b1 << 4) | (b2 >> 4)
    return v - (1 << 20) if v & (1 << 19) else v

CAMPOS_DIAG = [("sector_actual", 6), ("pulsos INT1", 10), ("sectores llenados", 14), ("sectores escritos", 18),
               ("overflow de bufer", 22), ("errores SD", 26), ("tramas validas", 30), ("errores checksum", 34),
               ("discrepancias pulso/trama", 38), ("saltos de ts en tramas", 42), ("bytes fuera de trama", 46),
               ("tramas truncadas", 50), ("errores UART", 54), ("ocupacion maxima (1..2)", 58),
               ("t escritura min (us)", 62), ("t escritura max (us)", 66), ("t escritura prom (us)", 70),
               ("t escritura ultimo (us)", 74), ("escrituras medidas", 78), ("ternas totales", 82),
               ("ternas repetidas", 86), ("desalineaciones FIFO", 90), ("veces FIFO casi lleno", 94),
               ("pulsos por segundo", 98), ("ODR ADXL355 (Hz)", 102)]

def leer_diag(s):
    if s[:4] != b'DIAG' or s[510:512] != b'\x55\xAA':
        return None
    d = {n: struct.unpack('>I', s[o:o+4])[0] for n, o in CAMPOS_DIAG}
    d["ID"] = struct.unpack('>H', s[4:6])[0]
    d["IDs sensor"] = s[106:110]
    return d

def mostrar_diag(d):
    print("--- Sector de diagnostico (nodo %d) ---" % d["ID"])
    for n, _ in CAMPOS_DIAG:
        print("  %-28s %d" % (n, d[n]))
    print("  %-28s %s  (esperado AD 1D ED)" % ("DEVID_AD/MST, PARTID, REVID", d["IDs sensor"].hex(" ").upper()))

def analizar(sectores, id_esp, ensayo, d, base, nombre_csv, nombre_png):
    n = len(sectores)
    print("\nSectores de datos analizados: %d" % n)
    if n == 0:
        return 1
    err = []                      # (indice, texto)
    flags_cont = [0, 0, 0, 0]
    muestras = []                 # (ts, x, y, z) en cuentas, TODAS las ternas leidas
    ids, pps_set, odr_set = set(), set(), set()
    ts_ult_prev = None
    marc_mal = 0
    n_parciales = 0
    relleno = False               # hay terna inicial de relleno (0,0,0) en el primer sector
    rep_sectores = 0              # suma de ternas repetidas segun los sectores
    for i, s in enumerate(sectores):
        e = []
        if s[0:4] != b'\xAA\x55\xAA\x55': e.append("cabecera")
        nid = struct.unpack('>H', s[4:6])[0]; ids.add(nid)
        if id_esp is not None and nid != id_esp: e.append("ID %d" % nid)
        if s[510:512] != b'\x55\xAA': e.append("marcador de fin")
        if struct.unpack('>H', s[508:510])[0] != crc16(s[0:508]): e.append("CRC16")
        ts_ini = struct.unpack('>I', s[6:10])[0]
        fl = s[10]
        ts_ult = struct.unpack('>I', s[11:15])[0]
        pps = struct.unpack('>H', s[15:17])[0]; odr = struct.unpack('>H', s[17:19])[0]
        nv = s[19]
        rep_sectores += struct.unpack('>H', s[20:22])[0]
        pps_set.add(pps); odr_set.add(odr)
        for b in range(4):
            if fl & (1 << b): flags_cont[b] += 1
        if nv < 1 or nv > TERNAS:
            e.append("ternas validas = %d" % nv)
            nv = max(0, min(nv, TERNAS))
        elif nv < TERNAS:
            n_parciales += 1
            if i != n - 1: e.append("sector parcial (%d ternas) que no es el ultimo" % nv)
        if nv and (ts_ult - ts_ini) != nv - 1:
            e.append("ts_ultima-ts_primera = %d (esperado %d)" % (ts_ult - ts_ini, nv - 1))
        if ts_ult_prev is not None and ts_ini != ts_ult_prev + 1:
            if ts_ini > ts_ult_prev:
                e.append("salto de timestamp entre sectores: %d -> %d (faltan %d pulsos)" %
                         (ts_ult_prev, ts_ini, ts_ini - ts_ult_prev - 1))
            else:
                e.append("el timestamp retrocede o se repite entre sectores: %d -> %d" % (ts_ult_prev, ts_ini))
        ts_ult_prev = ts_ult
        for k in range(nv):
            m = s[OFFSET + k * 9: OFFSET + k * 9 + 9]
            if i == 0 and k == 0 and not any(m) and (fl & 0x04):
                relleno = True            # terna de relleno esperada: se acepta y se excluye mas abajo
            elif (m[2] & 3) != 1 or (m[5] & 3) != 0 or (m[8] & 3) != 0:
                marc_mal += 1
            muestras.append((ts_ini + k, eje20(m[0], m[1], m[2]), eje20(m[3], m[4], m[5]), eje20(m[6], m[7], m[8])))
        if e: err.append((i, e))

    util = muestras[1:] if relleno else muestras      # ternas realmente medidas
    pps = sorted(pps_set)[0] if pps_set else 0
    print("IDs presentes: %s | pulsos/s: %s | ODR: %s Hz" % (sorted(ids), sorted(pps_set), sorted(odr_set)))
    print("Ternas: %d  (sector parcial final: %s)" % (len(muestras), "si" if n_parciales else "no"))
    print("Timestamp: %d -> %d" % (muestras[0][0], muestras[-1][0]))
    if pps:
        print("Duracion registrada: %.1f s (%.2f min)" % (len(muestras) / pps, len(muestras) / pps / 60))
    print("Banderas por sector: FIFO casi lleno=%d  desalineado=%d  terna repetida=%d  pulso perdido=%d" % tuple(flags_cont))
    print("Marcadores del FIFO incorrectos en las ternas: %d" % marc_mal)
    if relleno:
        print("Terna inicial de relleno (0,0,0) en ts=%d: ESPERADA (terna repetida de arranque del firmware anterior);"
              " excluida del analisis, del CSV y de la grafica." % muestras[0][0])
    if err:
        print("\nSECTORES CON ERROR: %d" % len(err))
        for i, e in err[:30]:
            print("  sector #%d (%d): %s" % (i, base + i, "; ".join(e)))
    else:
        print("Cabecera, ID, CRC16, marcador, timestamps y continuidad entre sectores: sin alteraciones.")

    # ---- aceleracion (solo ternas medidas) ----
    g = [[m[1] / CUENTAS_POR_G for m in util], [m[2] / CUENTAS_POR_G for m in util],
         [m[3] / CUENTAS_POR_G for m in util]]
    print("\n--- Aceleracion (g), %d ternas medidas, rango +-2 g ---" % len(util))
    print("  %-4s %10s %10s %10s %10s %10s" % ("eje", "media", "desv[mg]", "min", "max", "pico-pico"))
    med, pp_eje = [], []
    for nombre, v in zip("XYZ", g):
        mu = statistics.mean(v); med.append(mu)
        sd = statistics.pstdev(v) * 1000
        pp_eje.append(max(v) - min(v))
        print("  %-4s %10.4f %10.3f %10.4f %10.4f %10.4f" % (nombre, mu, sd, min(v), max(v), pp_eje[-1]))
    mod = [math.sqrt(a * a + b * b + c * c) for a, b, c in zip(*g)]
    print("  |a|  %10.4f %10.3f %10.4f %10.4f" % (statistics.mean(mod), statistics.pstdev(mod) * 1000, min(mod), max(mod)))
    satur = sum(1 for m in util if max(abs(m[1]), abs(m[2]), abs(m[3])) >= 524000)
    print("  Muestras saturadas (|eje| >= ~2 g): %d" % satur)

    # medias por tramo (estabilidad en el tiempo)
    if pps and len(util) > pps * 60:
        tramo = int(pps * 60)
        nt = (len(util) + tramo - 1) // tramo
        paso = max(1, nt // 15)
        print("\n  Medias por minuto (g):  min      X        Y        Z")
        for t in range(0, nt, paso):
            a, b = t * tramo, min((t + paso) * tramo, len(util))
            print("                         %4d  %8.4f %8.4f %8.4f" % (t, statistics.mean(g[0][a:b]),
                  statistics.mean(g[1][a:b]), statistics.mean(g[2][a:b])))

    # ---- contraste con el diagnostico ----
    ok_diag = True
    if d:
        print("\n--- Contraste con el diagnostico ---")
        def lin(ok, txt):
            nonlocal ok_diag
            ok_diag &= ok
            print("  [%s] %s" % ("OK " if ok else "FALLA", txt))
        for c in ["overflow de bufer", "errores SD", "errores checksum", "discrepancias pulso/trama",
                  "saltos de ts en tramas", "bytes fuera de trama", "tramas truncadas", "errores UART",
                  "desalineaciones FIFO", "veces FIFO casi lleno"]:
            lin(d[c] == 0, "%s = %d (esperado 0)" % (c, d[c]))
        lin(d["ternas totales"] == len(muestras), "ternas del diagnostico (%d) == ternas leidas (%d)" % (d["ternas totales"], len(muestras)))
        lin(d["sectores escritos"] == n, "sectores escritos (%d) == sectores analizados (%d)" % (d["sectores escritos"], n))
        lin(d["sector_actual"] == base + n, "sector_actual (%d) == %d + sectores" % (d["sector_actual"], base))
        lin(d["pulsos INT1"] == d["tramas validas"], "pulsos INT1 (%d) == tramas validas (%d)" % (d["pulsos INT1"], d["tramas validas"]))
        lin(d["ternas repetidas"] == rep_sectores, "ternas repetidas del diagnostico (%d) == suma en los sectores (%d)" % (d["ternas repetidas"], rep_sectores))
        print("  (ternas repetidas = %d: es normal 1 al arrancar; mas indicaria pulsos sin dato nuevo del sensor)" % d["ternas repetidas"])
        print("  escritura SD: min %.1f / prom %.1f / max %.1f ms; ocupacion maxima de bufer: %d"
              % (d["t escritura min (us)"] / 1000, d["t escritura prom (us)"] / 1000,
                 d["t escritura max (us)"] / 1000, d["ocupacion maxima (1..2)"]))
        if pps:
            periodo_ms = TERNAS * 1000.0 / pps
            print("  margen de escritura: el peor caso (%.1f ms) es %.1f %% del periodo de un sector (%.0f ms)"
                  % (d["t escritura max (us)"] / 1000, 100.0 * d["t escritura max (us)"] / 1000 / periodo_ms, periodo_ms))

    # ---- veredicto fisico ----
    print("\n--- Veredicto fisico ---")
    incl = math.degrees(math.acos(max(-1, min(1, med[2] / statistics.mean(mod))))) if statistics.mean(mod) else 0
    ok_fis = True
    if ensayo == "reposo":
        c1 = abs(med[2] - 1.0) < 0.05 and abs(med[0]) < 0.05 and abs(med[1]) < 0.05
        c2 = max(statistics.pstdev(v) for v in g) * 1000 < 5.0
        print("  Z ~ +1 g (+-0.05), X y Y ~ 0 (+-0.05): %s  (inclinacion %.1f grados)" % ("OK" if c1 else "FALLA", incl))
        print("  Ruido < 5 mg por eje (mesa quieta):    %s" % ("OK" if c2 else "REVISAR (hubo vibracion o movimiento)"))
        mz = statistics.median(g[2])
        picos = sum(1 for v in g[2] if abs(v - mz) > 0.010)
        print("  (info) muestras de Z a mas de 10 mg de la mediana: %d (%.3f %%) -> vibraciones puntuales de la mesa"
              % (picos, 100.0 * picos / len(g[2])))
        ok_fis = c1 and c2
    elif ensayo == "dinamico":
        resp = [p > 0.05 for p in pp_eje]      # ruido en reposo ~0.2 mg: 50 mg pico-pico ya es movimiento real
        print("  Respuesta activa (pico-pico > 0.05 g) en X/Y/Z: %s / %s / %s" % tuple("OK" if r else "NO" for r in resp))
        print("  |a| entre %.3f y %.3f g (en inclinaciones lentas ronda 1 g; picos mayores = movimiento brusco)" % (min(mod), max(mod)))
        pct_sat = 100.0 * satur / len(util)
        ok_fis = all(resp) and pct_sat <= 0.1       # hasta 0.1 % de muestras saturadas se tolera con aviso
        if satur:
            print("  %s %d muestras saturadas (%.3f %%): el movimiento supero el rango de +-2 g y esas muestras"
                  " estan recortadas (no son aceleracion real)." % ("AVISO:" if pct_sat <= 0.1 else "FALLA:", satur, pct_sat))
            print("  Para evitarlo: movimientos mas suaves, o usar rango +-4 g en el firmware (CUENTAS_POR_G = 128000).")
    else:
        print("  (ensayo no indicado: revisa las medias y picos de arriba)")

    # ---- exportes (solo ternas medidas) ----
    if nombre_csv and pps:
        t0 = util[0][0]
        with open(nombre_csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["timestamp", "tiempo_s", "x_g", "y_g", "z_g"])
            for (ts, x, y, z) in util:
                w.writerow([ts, "%.4f" % ((ts - t0) / pps), "%.6f" % (x / CUENTAS_POR_G),
                            "%.6f" % (y / CUENTAS_POR_G), "%.6f" % (z / CUENTAS_POR_G)])
        print("\nCSV guardado: %s" % nombre_csv)
    if nombre_png and pps:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            t = [(m[0] - util[0][0]) / pps for m in util]
            fig, ax = plt.subplots(figsize=(11, 4.5))
            for v, nm in zip(g, "XYZ"):
                ax.plot(t, v, lw=0.7, label=nm)
            ax.set_xlabel("tiempo [s]"); ax.set_ylabel("aceleracion [g]"); ax.grid(alpha=0.3); ax.legend()
            fig.tight_layout(); fig.savefig(nombre_png, dpi=130); plt.close(fig)
            print("Grafica guardada: %s" % nombre_png)
        except ImportError:
            print("(sin matplotlib: para la grafica ejecuta  pip install matplotlib)")

    bueno = (not err) and marc_mal == 0 and ok_diag and ok_fis
    print("\nRESULTADO: %s" % ("OK" if bueno else "HAY PROBLEMAS (revisa los puntos marcados arriba)"))
    return 0 if bueno else 1

def ejecutar(disco=None, archivo=None, id_esp=None, ensayo=None, guardar=None, png=None, csv_path=None):
    d = None
    if disco:
        ruta = ruta_disco(disco)
        s = leer_sectores(ruta, SECTOR_INICIAL - 1, 1)
        if len(s) < SECTOR:
            raise ErrorDisco("No pude leer el sector %d de %s." % (SECTOR_INICIAL - 1, ruta))
        d = leer_diag(s)
        if d:
            mostrar_diag(d)
            n = d["sector_actual"] - SECTOR_INICIAL
            if not (0 < n <= 200000):
                raise ErrorDisco("El diagnostico trae sector_actual=%d (incoherente)." % d["sector_actual"])
            datos = leer_sectores(ruta, SECTOR_INICIAL, n)
        else:
            print("AVISO: no hay sector de diagnostico en %d (el tren no termino). Se leen hasta 5000 sectores." % (SECTOR_INICIAL - 1))
            datos = leer_sectores(ruta, SECTOR_INICIAL, 5000)
        if guardar:
            open(guardar, "wb").write((s if d else b"") + datos)
            print("Volcado guardado en %s" % guardar)
    else:
        datos = open(archivo, "rb").read()
        if datos[:4] == b'DIAG':
            d = leer_diag(datos[:SECTOR])
            if d: mostrar_diag(d)
            datos = datos[SECTOR:]
    sect = [datos[i:i+SECTOR] for i in range(0, len(datos) - len(datos) % SECTOR, SECTOR)]
    while sect and (not any(sect[-1]) or all(b == 0xFF for b in sect[-1])):
        sect.pop()
    return analizar(sect, id_esp, ensayo, d, SECTOR_INICIAL, csv_path, png)

def modo_vscode():
    print("=== Verificador Fase 5 (solo lectura) ===")
    if not es_administrador():
        print("AVISO: no estas como administrador; abre VS Code con 'Ejecutar como administrador'.\n")
    primera = True
    carpeta = os.path.dirname(os.path.abspath(__file__))
    while True:
        disco = DISCO if (primera and DISCO) else ""
        if not disco:
            listar_discos()
            disco = input("Numero de disco de la tarjeta (columna Number): ").strip()
        if primera and ID_NODO is not None:
            id_esp = ID_NODO
        else:
            t = input("ID del nodo de esta tarjeta (1 o 2, Enter = no comprobar): ").strip()
            id_esp = int(t) if t.isdigit() else None
        e = input("Tipo de ensayo: [r] reposo, [d] dinamico, Enter = sin evaluar: ").strip().lower()
        ensayo = "reposo" if e.startswith("r") else "dinamico" if e.startswith("d") else None
        tag = "nodo%s_%s" % (id_esp if id_esp is not None else "X", ensayo or "ensayo")
        csv_path = os.path.join(carpeta, tag + "_fase5.csv") if GUARDAR_CSV else None
        png = os.path.join(carpeta, tag + "_fase5.png") if GRAFICAR else None
        print()
        try:
            ejecutar(disco=disco, id_esp=id_esp, ensayo=ensayo, png=png, csv_path=csv_path)
        except ErrorDisco as ex:
            print("ERROR:", ex)
        primera = False
        if input("\n¿Verificar otra tarjeta? (s/n): ").strip().lower() != "s":
            break
    input("\nPresiona Enter para salir...")
    return 0

def main():
    if len(sys.argv) == 1:
        return modo_vscode()
    ap = argparse.ArgumentParser(description="Verificador Fase 5 (solo lectura)")
    ap.add_argument("archivo", nargs="?")
    ap.add_argument("--disco"); ap.add_argument("--id", type=int)
    ap.add_argument("--ensayo", choices=["reposo", "dinamico"])
    ap.add_argument("--listar", action="store_true")
    ap.add_argument("--guardar"); ap.add_argument("--csv"); ap.add_argument("--png")
    a = ap.parse_args()
    if a.listar:
        listar_discos(); return 0
    if not a.disco and not a.archivo:
        ap.print_help(); return 2
    try:
        return ejecutar(a.disco, a.archivo, a.id, a.ensayo, a.guardar, a.png, a.csv)
    except ErrorDisco as ex:
        print("ERROR:", ex); return 1

if __name__ == "__main__":
    sys.exit(main())
"""Interpretación de lo que manda el firmware por el puerto serie.

No depende de tkinter: se puede probar sola (python protocolo.py <archivo.log>).
Los textos que se buscan acá salen de armarMsg() y formatearCampo() en src/main.cpp:
si se cambian los mensajes del firmware, hay que actualizar este archivo.
"""
import re
from dataclasses import dataclass, field
from typing import Optional

BAUDIOS = 250000
ML_POR_VUELTA = 8.1
SP_MIN, SP_MAX = 1050, 1350
TECLA_PWM = {50: "5", 65: "6", 70: "7", 80: "8"}   # PWM del ensayo -> tecla

_NUM = re.compile(r"^-?\d+(\.\d+)?$")


def _num(s: str) -> Optional[float]:
    return None if s == "---" else float(s)


@dataclass
class Fila:
    """Una ventana de datos (vista rápida/lenta del PID o fila del ensayo)."""
    tipo: str                    # "pid" o "ensayo"
    t_pc: float                  # s, reloj de la PC
    v: Optional[float]           # RPM promedio (None = ventana inválida)
    vmin: Optional[float]
    vmax: Optional[float]
    pwm: float
    ref: Optional[float] = None  # RPM
    e: Optional[float] = None
    p: Optional[float] = None
    i: Optional[float] = None
    d: Optional[float] = None
    crudo: list = field(default_factory=list)


@dataclass
class Resumen:
    pwm: Optional[int] = None
    duracion: Optional[float] = None
    rpm: Optional[float] = None
    vueltas: Optional[float] = None
    errores: Optional[int] = None


class Estado:
    """Lo que la interfaz sabe del firmware, deducido de los mensajes."""

    def __init__(self):
        self.modo_ensayo = False
        self.pid_activo = False
        self.vista_rapida = False
        self.sp = 1200
        self.ens = "parado"          # parado / espera / midiendo / frenando
        self.pwm_elegido = 0
        self.alarma = ""
        self.visto_ahora = False     # llegó la línea "Ahora: ..." (estado completo)
        self.ultima: Optional[Fila] = None
        self.resultados: list[Resumen] = []
        self.avisos: list[tuple[str, bool]] = []   # (texto, es_error) para mostrar al usuario
        self._resumen: Optional[Resumen] = None

    # Devuelve la Fila si la línea era de datos, o None si era un mensaje.
    def procesar(self, linea: str, t_pc: float) -> Optional[Fila]:
        tk = linea.split()
        if tk and _NUM.match(tk[0]) and all(_NUM.match(x) or x == "---" for x in tk):
            if len(tk) == 12:
                return self._fila_pid(tk, t_pc)
            if len(tk) == 5 and self.modo_ensayo:
                return self._fila_ensayo(tk, t_pc)
        self._mensaje(linea)
        return None

    def _fila_pid(self, tk, t_pc):
        t, sp, ref, vmin, v, vmax, q, e, pwm, p, i, d = map(_num, tk)
        self.modo_ensayo = False
        self.pid_activo = True
        self.sp = int(sp)
        f = Fila("pid", t_pc, v, vmin, vmax, pwm, ref, e, p, i, d, tk)
        self.ultima = f
        return f

    def _fila_ensayo(self, tk, t_pc):
        t, vmin, v, vmax, pwm = map(_num, tk)
        self.ens = "midiendo" if pwm > 0 else "frenando"
        f = Fila("ensayo", t_pc, v, vmin, vmax, pwm, crudo=tk)
        self.ultima = f
        return f

    def _mensaje(self, l: str):
        m = re.match(r"^Ahora: modo (PID|ensayo), (.*)$", l)
        if m:
            self.visto_ahora = True
            self.modo_ensayo = m[1] == "ensayo"
            r = m[2]
            if not self.modo_ensayo:
                self.pid_activo = "PID andando" in r
                self.vista_rapida = "vista rapida" in r
                s = re.search(r"setpoint (\d+)", r)
                if s:
                    self.sp = int(s[1])
            else:
                self.ens = ("parado" if "detenido" in r else "espera" if "espera" in r
                            else "midiendo" if "midiendo" in r else "frenando")
                s = re.search(r"PWM (\d+)", r)
                if s:
                    self.pwm_elegido = int(s[1])
            return
        if l.startswith("Modo ensayo"):
            self.modo_ensayo, self.pid_activo, self.ens, self.pwm_elegido = True, False, "parado", 0
        elif m := re.match(r"^Modo PID\. Setpoint: (\d+)", l):
            self.modo_ensayo, self.pid_activo, self.sp = False, False, int(m[1])
        elif m := re.match(r"^PID iniciado\. Setpoint: (\d+)", l):
            self.pid_activo, self.sp, self.alarma = True, int(m[1]), ""
        elif l.startswith("PID detenido"):
            self.pid_activo = False
        elif l.startswith("AVISO:"):
            self.pid_activo = False
            self.alarma = l[len("AVISO:"):].strip()
        elif m := re.match(r"^Setpoint: (\d+) ml/min", l):
            self.sp = int(m[1])
            self.avisos.append((f"Setpoint aplicado: {m[1]} ml/min", False))
        elif re.match(r"^(Setpoint fuera de rango|Falta el valor|Comando S incompleto)", l):
            self.avisos.append((l, True))
        elif l.startswith("Vista rapida"):
            self.vista_rapida = True
        elif l.startswith("Vista lenta"):
            self.vista_rapida = False
        elif m := re.match(r"^PWM elegido: (\d+)", l):
            self.pwm_elegido = int(m[1])
        elif m := re.match(r"^Motor encendido al (\d+)", l):
            self.ens, self.pwm_elegido = "espera", int(m[1])
        elif re.match(r"^Ensayo (cancelado|cortado)", l):
            self.ens, self.pwm_elegido = "parado", 0
        elif re.match(r"^-+ Resumen -+$", l):
            self._resumen = Resumen()
        elif self._resumen is not None:
            self._linea_resumen(l)

    def _linea_resumen(self, l: str):
        r = self._resumen
        if m := re.match(r"^PWM del ensayo:\s+(\d+)", l):
            r.pwm = int(m[1])
        elif m := re.match(r"^Duracion medida:\s+([\d.]+)", l):
            r.duracion = float(m[1])
        elif m := re.match(r"^Velocidad promedio:\s+(-?[\d.]+)", l):
            r.rpm = float(m[1])
        elif m := re.match(r"^Vueltas totales:\s+(-?[\d.]+)", l):
            r.vueltas = float(m[1])
        elif m := re.match(r"^Errores de lectura I2C:\s+(\d+)", l):
            r.errores = int(m[1])
        elif re.match(r"^-+$", l):
            self.resultados.append(r)
            self._resumen = None
            self.ens, self.pwm_elegido = "parado", 0
            self.avisos.append(("Ensayo terminado", False))


if __name__ == "__main__":      # prueba rápida con un log del monitor serie
    import sys
    est = Estado()
    filas = 0
    for n, linea in enumerate(open(sys.argv[1], encoding="latin-1").read().splitlines()):
        if est.procesar(linea, n * 0.01):
            filas += 1
    print(f"filas de datos: {filas}")
    print({k: v for k, v in vars(est).items() if not k.startswith("_")})

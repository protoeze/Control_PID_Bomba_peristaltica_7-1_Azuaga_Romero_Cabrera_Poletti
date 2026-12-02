"""Panel gráfico (modo oscuro) para el control PID de la bomba peristáltica.

Requisitos: Python 3.10+ con tkinter (el instalador de python.org lo trae) y pyserial:
    pip install pyserial
Uso:
    python panel_bomba.py

Cerrá el monitor serie de PlatformIO antes de conectar: el puerto no se puede abrir dos veces.
"""
import bisect
import os
import queue
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, ttk

import serial
import serial.tools.list_ports

from protocolo import BAUDIOS, ML_POR_VUELTA, SP_MAX, SP_MIN, TECLA_PWM, Estado

# ================================ Colores ================================
BG, PANEL, PANEL2, BORDE = "#0e1116", "#161b22", "#1c232d", "#2a323d"
TEXTO, TENUE, ACENTO = "#e6edf3", "#8b949e", "#4ea1ff"
VERDE, ROJO, SP_COL, PWM_COL = "#238636", "#b62324", "#f0883e", "#bc8cff"
BANDA = "#1a3149"      # tkinter no tiene transparencia: azul oscuro en lugar de azul translúcido
GRILLA = "#232a33"
FUENTE = "Segoe UI"
MONO = "Consolas"

PTS_MAX = 40000
LOG_MAX = 600
HUECO = 2.5            # s sin datos -> se corta la línea del gráfico


class Panel(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Control PID · Bomba peristáltica")
        self.geometry("1320x860")
        self.minsize(1050, 700)
        self.configure(bg=BG)

        self.est = Estado()
        self.ser = None
        self.cola = queue.Queue()
        self.parar_lectura = threading.Event()
        self.t0 = time.perf_counter()

        self.ts, self.pts = [], []          # tiempos (para bisect) y filas
        self.filas_pid, self.filas_ens = [], []
        self.pausado, self.t_pausa, self.sucio = False, 0.0, True
        self.unidad_q = tk.BooleanVar(value=True)
        self.ventana = tk.StringVar(value="30 s")
        self.ocultar_datos = tk.BooleanVar(value=True)
        self.puerto = tk.StringVar()
        self.sp_var = tk.IntVar(value=1200)
        self.editando_sp = False
        self._toast_id = None

        self._estilos()
        self._armar()
        self.refrescar_puertos()
        self.refrescar_ui()
        self.protocol("WM_DELETE_WINDOW", self.cerrar)
        self.after(30, self._bucle_cola)
        self.after(100, self._bucle_dibujo)

    # ============================== Estilos ==============================
    def _estilos(self):
        s = ttk.Style(self)
        s.theme_use("clam")
        s.configure(".", background=PANEL, foreground=TEXTO, fieldbackground=BG,
                    bordercolor=BORDE, lightcolor=PANEL, darkcolor=PANEL, font=(FUENTE, 10))
        s.configure("TFrame", background=PANEL)
        s.configure("Fondo.TFrame", background=BG)
        s.configure("TLabel", background=PANEL, foreground=TEXTO)
        s.configure("Fondo.TLabel", background=BG)
        s.configure("Tenue.TLabel", foreground=TENUE, font=(FUENTE, 9))
        s.configure("Titulo.TLabel", foreground=TENUE, font=(FUENTE, 9, "bold"))
        s.configure("Valor.TLabel", font=(FUENTE, 22, "bold"))
        s.configure("TButton", background=PANEL2, foreground=TEXTO, bordercolor=BORDE,
                    focuscolor=PANEL2, padding=(10, 6))
        s.map("TButton", background=[("disabled", PANEL), ("pressed", "#2b3542"), ("active", "#253040")],
              foreground=[("disabled", "#4b535d")], bordercolor=[("active", ACENTO)])
        for nombre, color, activo in (("Prim", "#1f6feb", "#388bfd"), ("Verde", VERDE, "#2ea043"),
                                      ("Rojo", ROJO, "#da3633"), ("Sel", "#1d3557", "#24426b")):
            s.configure(f"{nombre}.TButton", background=color, bordercolor=color)
            s.map(f"{nombre}.TButton", background=[("disabled", PANEL), ("active", activo)],
                  foreground=[("disabled", "#4b535d")])
        s.configure("Grande.Verde.TButton", font=(FUENTE, 12, "bold"), padding=(10, 10))
        s.configure("Grande.Rojo.TButton", font=(FUENTE, 12, "bold"), padding=(10, 10))
        s.configure("TCombobox", fieldbackground=BG, background=PANEL2, foreground=TEXTO,
                    arrowcolor=TEXTO, selectbackground=BG, selectforeground=TEXTO)
        s.map("TCombobox", fieldbackground=[("readonly", BG)], foreground=[("readonly", TEXTO)])
        s.configure("TEntry", fieldbackground=BG, foreground=TEXTO, insertcolor=TEXTO)
        s.configure("TCheckbutton", background=PANEL, foreground=TENUE, indicatorbackground=BG)
        s.map("TCheckbutton", background=[("active", PANEL)])
        s.configure("Horizontal.TScale", background=SP_COL, troughcolor=BG)
        s.configure("Treeview", background=BG, fieldbackground=BG, foreground=TEXTO, rowheight=20,
                    font=(FUENTE, 9))
        s.configure("Treeview.Heading", background=PANEL2, foreground=TENUE, font=(FUENTE, 9, "bold"))
        s.configure("Vertical.TScrollbar", background=PANEL2, troughcolor=BG, arrowcolor=TENUE)
        self.option_add("*TCombobox*Listbox.background", PANEL2)
        self.option_add("*TCombobox*Listbox.foreground", TEXTO)
        self.option_add("*TCombobox*Listbox.selectBackground", "#1f6feb")

    def _card(self, padre, titulo):
        f = ttk.Frame(padre, padding=12)
        f.configure(style="TFrame")
        if titulo:
            ttk.Label(f, text=titulo.upper(), style="Titulo.TLabel").pack(anchor="w", pady=(0, 8))
        return f

    # =============================== Armado ==============================
    def _armar(self):
        # --- Barra superior ---
        top = ttk.Frame(self, padding=(14, 8))
        top.pack(fill="x")
        self.punto = tk.Canvas(top, width=12, height=12, bg=PANEL, highlightthickness=0)
        self.punto.pack(side="left")
        self.punto_id = self.punto.create_oval(1, 1, 11, 11, fill=TENUE, outline="")
        ttk.Label(top, text="Control PID · Bomba peristáltica", font=(FUENTE, 12, "bold")).pack(side="left", padx=10)
        self.lbl_con = ttk.Label(top, text="Desconectado", style="Tenue.TLabel")
        self.lbl_con.pack(side="left")
        self.b_con = ttk.Button(top, text="Conectar", style="Prim.TButton", command=self.alternar_conexion)
        self.b_con.pack(side="right")
        ttk.Button(top, text="↻", width=3, command=self.refrescar_puertos).pack(side="right", padx=6)
        self.cb_puerto = ttk.Combobox(top, textvariable=self.puerto, state="readonly", width=34)
        self.cb_puerto.pack(side="right")
        ttk.Label(top, text="Puerto:", style="Tenue.TLabel").pack(side="right", padx=6)

        cuerpo = ttk.Frame(self, style="Fondo.TFrame", padding=10)
        cuerpo.pack(fill="both", expand=True)
        cuerpo.columnconfigure(1, weight=1)
        cuerpo.rowconfigure(0, weight=1)

        izq = ttk.Frame(cuerpo, style="Fondo.TFrame", width=310)
        izq.grid(row=0, column=0, sticky="ns", padx=(0, 10))
        der = ttk.Frame(cuerpo, style="Fondo.TFrame")
        der.grid(row=0, column=1, sticky="nsew")

        self._armar_controles(izq)
        self._armar_principal(der)

        self.toast = tk.Label(self, text="", bg=PANEL2, fg=TEXTO, font=(FUENTE, 10), padx=16, pady=8,
                              highlightthickness=1, highlightbackground=BORDE)

    def _armar_controles(self, izq):
        # --- Modo ---
        c = self._card(izq, "Modo")
        c.pack(fill="x", pady=(0, 10))
        fila = ttk.Frame(c); fila.pack(fill="x")
        self.b_modo_pid = ttk.Button(fila, text="PID", command=lambda: self.est.modo_ensayo and self.enviar("E"))
        self.b_modo_ens = ttk.Button(fila, text="Ensayo (lazo abierto)",
                                     command=lambda: (not self.est.modo_ensayo) and self.enviar("E"))
        self.b_modo_pid.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.b_modo_ens.pack(side="left", fill="x", expand=True, padx=(3, 0))
        self.card_modo = c

        # --- PID ---
        c = self._card(izq, "Control PID")
        c.pack(fill="x", pady=(0, 10))
        self.b_pid = ttk.Button(c, text="Iniciar PID", style="Grande.Verde.TButton", command=lambda: self.enviar("B"))
        self.b_pid.pack(fill="x")
        fila = ttk.Frame(c); fila.pack(fill="x", pady=(14, 2))
        ttk.Label(fila, text="Setpoint").pack(side="left")
        ttk.Label(fila, text="ml/min", style="Tenue.TLabel").pack(side="right")
        self.lbl_sp = ttk.Label(fila, text="1200", foreground=SP_COL, font=(FUENTE, 14, "bold"))
        self.lbl_sp.pack(side="right", padx=4)
        self.escala = ttk.Scale(c, from_=SP_MIN, to=SP_MAX, orient="horizontal", command=self._mover_escala)
        self.escala.set(1200)
        self.escala.pack(fill="x", pady=4)
        self.escala.bind("<ButtonPress-1>", lambda e: setattr(self, "editando_sp", True))
        self.escala.bind("<ButtonRelease-1>", self._soltar_escala)
        fila = ttk.Frame(c); fila.pack(fill="x", pady=4)
        ttk.Button(fila, text="−10", width=4, command=lambda: self._paso_sp(-10)).pack(side="left")
        self.e_sp = ttk.Entry(fila, textvariable=self.sp_var, width=7, justify="center")
        self.e_sp.pack(side="left", padx=4)
        self.e_sp.bind("<Return>", lambda e: self.enviar_sp())
        ttk.Button(fila, text="+10", width=4, command=lambda: self._paso_sp(10)).pack(side="left")
        ttk.Button(fila, text="Enviar", style="Prim.TButton", command=self.enviar_sp).pack(side="left", fill="x",
                                                                                           expand=True, padx=(6, 0))
        ttk.Label(c, text=f"Rango {SP_MIN}–{SP_MAX} ml/min · ref = SP / 8,1 RPM", style="Tenue.TLabel").pack(anchor="w")
        ttk.Label(c, text="Vista del monitor", style="Tenue.TLabel").pack(anchor="w", pady=(12, 2))
        fila = ttk.Frame(c); fila.pack(fill="x")
        self.b_lenta = ttk.Button(fila, text="Lenta (1 s)", command=lambda: self.est.vista_rapida and self.enviar("V"))
        self.b_rapida = ttk.Button(fila, text="Rápida (10 ms)",
                                   command=lambda: (not self.est.vista_rapida) and self.enviar("V"))
        self.b_lenta.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.b_rapida.pack(side="left", fill="x", expand=True, padx=(3, 0))
        self.card_pid = c

        # --- Ensayo ---
        c = self._card(izq, "Ensayo a lazo abierto")
        c.pack(fill="x", pady=(0, 10))
        ttk.Label(c, text="PWM del escalón", style="Tenue.TLabel").pack(anchor="w")
        fila = ttk.Frame(c); fila.pack(fill="x", pady=(2, 8))
        self.b_pwm = {}
        for pwm, tecla in TECLA_PWM.items():
            b = ttk.Button(fila, text=f"{pwm} %", width=6, command=lambda t=tecla: self.enviar(t))
            b.pack(side="left", fill="x", expand=True, padx=2)
            self.b_pwm[pwm] = b
        self.lbl_ens = ttk.Label(c, text="Estado: detenido")
        self.lbl_ens.pack(anchor="w")
        self.b_u = ttk.Button(c, text="Elegí un PWM", style="Grande.Verde.TButton", command=lambda: self.enviar("U"))
        self.b_u.pack(fill="x", pady=(6, 4))
        ttk.Label(c, text="5 s de espera antes de medir · al terminar mide 1 s de frenado",
                  style="Tenue.TLabel", wraplength=280).pack(anchor="w")
        ttk.Label(c, text="RESULTADOS", style="Titulo.TLabel").pack(anchor="w", pady=(10, 4))
        cols = ("PWM %", "RPM prom.", "Dur. s", "Vueltas", "Err")
        self.tabla = ttk.Treeview(c, columns=cols, show="headings", height=5)
        for col, ancho in zip(cols, (50, 72, 55, 60, 35)):
            self.tabla.heading(col, text=col)
            self.tabla.column(col, width=ancho, anchor="e")
        self.tabla.pack(fill="x")
        self.card_ens = c

        # --- Diagnóstico ---
        c = self._card(izq, "Diagnóstico y datos")
        c.pack(fill="x")
        fila = ttk.Frame(c); fila.pack(fill="x")
        self.b_estado = ttk.Button(fila, text="Estado (C)", command=lambda: self.enviar("C"))
        self.b_ayuda = ttk.Button(fila, text="Ayuda (?)", command=lambda: self.enviar("?"))
        self.b_estado.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.b_ayuda.pack(side="left", fill="x", expand=True, padx=(3, 0))
        fila = ttk.Frame(c); fila.pack(fill="x", pady=(6, 0))
        ttk.Button(fila, text="Guardar CSV", command=self.guardar_csv).pack(side="left", fill="x", expand=True,
                                                                           padx=(0, 3))
        ttk.Button(fila, text="Borrar datos", command=self.borrar_datos).pack(side="left", fill="x", expand=True,
                                                                             padx=(3, 0))
        self.lbl_cuenta = ttk.Label(c, text="0 filas registradas", style="Tenue.TLabel")
        self.lbl_cuenta.pack(anchor="w", pady=(6, 0))

    def _armar_principal(self, der):
        # --- Alarma ---
        self.f_alarma = tk.Frame(der, bg="#3d1214", highlightthickness=1, highlightbackground="#f85149")
        self.lbl_alarma = tk.Label(self.f_alarma, text="", bg="#3d1214", fg="#ffb3ad", font=(FUENTE, 11, "bold"),
                                   anchor="w", padx=12, pady=8)
        self.lbl_alarma.pack(side="left", fill="x", expand=True)
        ttk.Button(self.f_alarma, text="OK", command=self._ok_alarma).pack(side="right", padx=8, pady=6)

        # --- Lecturas ---
        self.f_lect = ttk.Frame(der, style="Fondo.TFrame")
        self.f_lect.pack(fill="x", pady=(0, 10))
        self.lect = {}
        for k, (et, un) in enumerate((("Caudal Q", "ml/min"), ("Velocidad", "RPM"), ("Referencia", "RPM"),
                                      ("Error", "RPM"), ("PWM", "%"), ("P · I · D", ""))):
            f = ttk.Frame(self.f_lect, padding=(12, 8))
            f.grid(row=0, column=k, sticky="nsew", padx=(0 if k == 0 else 5, 0))
            self.f_lect.columnconfigure(k, weight=1, uniform="l")
            ttk.Label(f, text=et, style="Tenue.TLabel").pack(anchor="w")
            fila = ttk.Frame(f); fila.pack(anchor="w")
            lbl = ttk.Label(fila, text="—", style="Valor.TLabel" if un else "TLabel",
                            font=None if un else (FUENTE, 12, "bold"))
            lbl.pack(side="left", pady=(0 if un else 8, 0))
            if un:
                ttk.Label(fila, text=un, style="Tenue.TLabel").pack(side="left", padx=4, pady=(10, 0))
            self.lect[et] = lbl

        # --- Barra del gráfico ---
        barra = ttk.Frame(der, style="Fondo.TFrame")
        barra.pack(fill="x", pady=(0, 4))
        self.b_uq = ttk.Button(barra, text="Caudal", command=lambda: self._unidad(True))
        self.b_urpm = ttk.Button(barra, text="RPM", command=lambda: self._unidad(False))
        self.b_uq.pack(side="left")
        self.b_urpm.pack(side="left", padx=(4, 14))
        for texto, color in (("medido (prom.)", ACENTO), ("mín–máx", BANDA), ("setpoint", SP_COL), ("PWM", PWM_COL)):
            tk.Frame(barra, bg=color, width=14, height=4).pack(side="left", padx=(8, 4))
            ttk.Label(barra, text=texto, style="Fondo.TLabel", foreground=TENUE, font=(FUENTE, 9)).pack(side="left")
        self.b_pausa = ttk.Button(barra, text="Pausar", command=self._pausa)
        self.b_pausa.pack(side="right")
        cb = ttk.Combobox(barra, textvariable=self.ventana, values=("10 s", "30 s", "1 min", "5 min"),
                          state="readonly", width=7)
        cb.pack(side="right", padx=6)
        cb.bind("<<ComboboxSelected>>", lambda e: self._marcar())

        # --- Gráficos y consola (con proporciones fijas) ---
        graf = ttk.Frame(der, style="Fondo.TFrame")
        graf.pack(fill="both", expand=True)
        graf.columnconfigure(0, weight=1)
        graf.rowconfigure(0, weight=22)
        graf.rowconfigure(1, weight=10)
        graf.rowconfigure(2, weight=0)
        self.c_top = tk.Canvas(graf, bg=PANEL, highlightthickness=1, highlightbackground=BORDE)
        self.c_pwm = tk.Canvas(graf, bg=PANEL, highlightthickness=1, highlightbackground=BORDE)
        self.c_top.grid(row=0, column=0, sticky="nsew")
        self.c_pwm.grid(row=1, column=0, sticky="nsew", pady=(6, 10))
        for cv in (self.c_top, self.c_pwm):
            cv.bind("<Configure>", lambda e: self._marcar())

        cons = self._card(graf, "")
        cons.grid(row=2, column=0, sticky="nsew")
        fila = ttk.Frame(cons); fila.pack(fill="x")
        ttk.Label(fila, text="MONITOR SERIE", style="Titulo.TLabel").pack(side="left")
        ttk.Checkbutton(fila, text="ocultar filas de datos", variable=self.ocultar_datos).pack(side="right")
        fl = ttk.Frame(cons); fl.pack(fill="both", expand=True, pady=6)
        self.log = tk.Text(fl, height=9, bg=BG, fg="#c9d1d9", insertbackground=TEXTO, relief="flat",
                           font=(MONO, 9), wrap="none", state="disabled", padx=8, pady=4)
        sb = ttk.Scrollbar(fl, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.log.pack(side="left", fill="both", expand=True)
        self.log.tag_configure("tx", foreground=ACENTO)
        self.log.tag_configure("av", foreground="#f85149")
        self.log.tag_configure("sys", foreground=TENUE, font=(MONO, 9, "italic"))
        fila = ttk.Frame(cons); fila.pack(fill="x")
        self.e_cmd = ttk.Entry(fila)
        self.e_cmd.pack(side="left", fill="x", expand=True)
        self.e_cmd.bind("<Return>", lambda e: self._cmd_manual())
        self.b_cmd = ttk.Button(fila, text="Enviar", command=self._cmd_manual)
        self.b_cmd.pack(side="left", padx=(6, 0))

    # ============================= Conexión ==============================
    def refrescar_puertos(self):
        puertos = sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)
        nombres = [f"{p.device} — {p.description}" for p in puertos]
        self.cb_puerto["values"] = nombres
        if nombres and self.puerto.get() not in nombres:
            # Prefiere un Arduino / CH340 / USB-serie si hay varios puertos
            pref = [n for n in nombres if any(x in n.upper() for x in ("CH340", "ARDUINO", "USB", "FTDI"))]
            self.puerto.set((pref or nombres)[0])
        elif not nombres:
            self.puerto.set("")

    def alternar_conexion(self):
        if self.ser:
            self.desconectar()
        else:
            self.conectar()

    def conectar(self):
        disp = self.puerto.get().split(" — ")[0]
        if not disp:
            self.mostrar_toast("No hay puertos serie. ¿Está enchufado el Arduino?", True)
            return
        try:
            self.ser = serial.Serial(disp, BAUDIOS, timeout=0.1)
        except (serial.SerialException, OSError) as e:
            self.mostrar_toast(f"No se pudo abrir {disp} (¿está abierto el monitor de PlatformIO?)", True)
            self.log_linea(f"Error al abrir {disp}: {e}", "sys")
            self.ser = None
            return
        self.est.visto_ahora = False
        self.parar_lectura.clear()
        threading.Thread(target=self._leer, args=(self.ser,), daemon=True).start()
        self.log_linea(f"Conectado a {disp}, {BAUDIOS} baudios. El Arduino se reinicia al abrir el puerto.", "sys")
        # Si la placa no se reinicia sola, se pide el estado para sincronizar la interfaz.
        self.after(2500, lambda: self.ser and not self.est.visto_ahora and self.enviar("?"))
        self.refrescar_ui()

    def desconectar(self, motivo=""):
        self.parar_lectura.set()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.log_linea("Desconectado." + (f" ({motivo})" if motivo else ""), "sys")
        self.refrescar_ui()

    def _leer(self, ser):           # hilo de lectura: solo junta líneas y las pasa a la cola
        buf = b""
        while not self.parar_lectura.is_set():
            try:
                datos = ser.read(ser.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError, AttributeError) as e:
                if not self.parar_lectura.is_set():
                    self.cola.put(("error", str(e)))
                return
            if not datos:
                continue
            buf += datos
            while b"\n" in buf:
                linea, buf = buf.split(b"\n", 1)
                self.cola.put(("linea", linea.rstrip(b"\r").decode("latin-1")))

    def enviar(self, txt):
        if not self.ser:
            self.mostrar_toast("No hay conexión", True)
            return
        try:
            self.ser.write(txt.encode("ascii", "replace"))
        except (serial.SerialException, OSError) as e:
            self.desconectar(str(e))
            return
        self.log_linea("» " + txt.replace("\n", "↵"), "tx")

    def cerrar(self):
        self.parar_lectura.set()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.destroy()

    # ========================= Procesar lo recibido ======================
    def ahora(self):
        return time.perf_counter() - self.t0

    def _bucle_cola(self):
        hubo = False
        try:
            while True:
                tipo, dato = self.cola.get_nowait()
                if tipo == "error":
                    self.mostrar_toast("Se desconectó el Arduino", True)
                    self.desconectar(dato)
                    continue
                hubo = True
                self._procesar(dato)
        except queue.Empty:
            pass
        if hubo:
            for texto, err in self.est.avisos:
                self.mostrar_toast(texto, err)
            self.est.avisos.clear()
            self.refrescar_ui()
        self.after(30, self._bucle_cola)

    def _procesar(self, linea):
        n_res = len(self.est.resultados)
        fila = self.est.procesar(linea, self.ahora())
        if fila is None:
            self.log_linea(linea, "av" if linea.startswith("AVISO") else "")
            if len(self.est.resultados) != n_res:
                r = self.est.resultados[-1]
                f = lambda x, d: "—" if x is None else f"{x:.{d}f}"
                self.tabla.insert("", "end", values=(r.pwm, f(r.rpm, 2), f(r.duracion, 2), f(r.vueltas, 2),
                                                     r.errores))
            return
        if not self.ocultar_datos.get():
            self.log_linea(linea, "")
        self.ts.append(fila.t_pc)
        self.pts.append(fila)
        if len(self.pts) > PTS_MAX:
            del self.ts[:PTS_MAX // 5]
            del self.pts[:PTS_MAX // 5]
        t = f"{fila.t_pc:.3f}"
        if fila.tipo == "pid":
            self.filas_pid.append(",".join([t, "rapida" if self.est.vista_rapida else "lenta", *fila.crudo]))
        else:
            self.filas_ens.append(",".join([t, str(self.est.pwm_elegido), *fila.crudo]))
        self.sucio = True

    # ============================== Interfaz =============================
    def _sel(self, boton, on, base="TButton"):
        boton.configure(style="Sel.TButton" if on else base)

    def _habilitar(self, widget, on):
        for w in widget.winfo_children():
            self._habilitar(w, on)
        if isinstance(widget, (ttk.Button, ttk.Entry, ttk.Scale)):
            widget.state(["!disabled"] if on else ["disabled"])

    def refrescar_ui(self):
        e, c = self.est, self.ser is not None
        self.punto.itemconfigure(self.punto_id, fill="#3fb950" if c else TENUE)
        self.lbl_con.configure(text=f"Conectado · {BAUDIOS} baud" if c else "Desconectado")
        self.b_con.configure(text="Desconectar" if c else "Conectar", style="TButton" if c else "Prim.TButton")
        self.cb_puerto.configure(state="disabled" if c else "readonly")

        self._habilitar(self.card_modo, c)
        self._habilitar(self.card_pid, c and not e.modo_ensayo)
        self._habilitar(self.card_ens, c and e.modo_ensayo)
        for b in (self.b_estado, self.b_ayuda, self.b_cmd):
            b.state(["!disabled"] if c else ["disabled"])
        self._sel(self.b_modo_pid, not e.modo_ensayo)
        self._sel(self.b_modo_ens, e.modo_ensayo)

        self.b_pid.configure(text="Detener PID" if e.pid_activo else "Iniciar PID",
                             style="Grande.Rojo.TButton" if e.pid_activo else "Grande.Verde.TButton")
        self._sel(self.b_lenta, not e.vista_rapida)
        self._sel(self.b_rapida, e.vista_rapida)
        self.lbl_sp.configure(text=str(e.sp))
        if not self.editando_sp and self.focus_get() is not self.e_sp:
            self.sp_var.set(e.sp)
            self.escala.set(e.sp)

        parado = e.ens == "parado"
        for pwm, b in self.b_pwm.items():
            self._sel(b, pwm == e.pwm_elegido)
            if c and e.modo_ensayo:
                b.state(["!disabled"] if parado else ["disabled"])
        txt = {"parado": "detenido", "espera": "esperando 5 s…", "midiendo": "midiendo",
               "frenando": "frenando (1 s)…"}[e.ens]
        self.lbl_ens.configure(text=f"Estado: {txt}" + ("" if parado else f" · PWM {e.pwm_elegido} %"))
        if parado:
            self.b_u.configure(text=f"Iniciar ensayo al {e.pwm_elegido} %" if e.pwm_elegido else "Elegí un PWM",
                               style="Grande.Verde.TButton")
        else:
            self.b_u.configure(text={"espera": "Cancelar ensayo", "midiendo": "Terminar ensayo"}.get(e.ens, "Frenando…"),
                               style="Grande.Rojo.TButton")
        if c and e.modo_ensayo:
            self.b_u.state(["disabled"] if e.ens == "frenando" or (parado and not e.pwm_elegido) else ["!disabled"])

        if e.alarma:
            self.lbl_alarma.configure(text="⚠  " + e.alarma)
            if not self.f_alarma.winfo_ismapped():
                self.f_alarma.pack(fill="x", pady=(0, 10), before=self.f_lect)
        else:
            self.f_alarma.pack_forget()

        f = e.ultima
        fmt = lambda x, d: "—" if x is None else f"{x:.{d}f}"
        self.lect["Caudal Q"].configure(text=fmt(f.v * ML_POR_VUELTA, 0) if f and f.v is not None else "—")
        self.lect["Velocidad"].configure(text=fmt(f.v, 1) if f else "—")
        self.lect["Referencia"].configure(text=fmt(f.ref, 1) if f else "—")
        self.lect["Error"].configure(text=fmt(f.e, 1) if f else "—")
        self.lect["PWM"].configure(text=fmt(f.pwm, 1) if f else "—")
        self.lect["P · I · D"].configure(
            text=f"{fmt(f.p, 1)} · {fmt(f.i, 1)} · {fmt(f.d, 2)}" if f and f.i is not None else "—")

        self._sel(self.b_uq, self.unidad_q.get())
        self._sel(self.b_urpm, not self.unidad_q.get())
        n = len(self.filas_pid) + len(self.filas_ens)
        nr = len(self.est.resultados)
        self.lbl_cuenta.configure(text=f"{n} filas registradas" + (f" · {nr} ensayo(s)" if nr else ""))

    def _ok_alarma(self):
        self.est.alarma = ""
        self.refrescar_ui()

    # --- Setpoint ---
    def _mover_escala(self, v):
        self.sp_var.set(int(round(float(v) / 10) * 10))

    def _soltar_escala(self, _e):
        self.editando_sp = False
        self.enviar_sp()

    def _paso_sp(self, d):
        try:
            v = int(self.sp_var.get())
        except (tk.TclError, ValueError):
            v = self.est.sp
        v = max(SP_MIN, min(SP_MAX, round((v + d) / 10) * 10))
        self.sp_var.set(v)
        self.escala.set(v)

    def enviar_sp(self):
        try:
            v = int(self.sp_var.get())
        except (tk.TclError, ValueError):
            self.mostrar_toast("Setpoint inválido", True)
            return
        if not SP_MIN <= v <= SP_MAX:
            self.mostrar_toast(f"El setpoint debe estar entre {SP_MIN} y {SP_MAX}", True)
            return
        self.enviar(f"S{v}\n")
        self.focus_set()

    def _cmd_manual(self):
        t = self.e_cmd.get().strip()
        if not t:
            return
        self.enviar(t + "\n" if t[0] in "sS" and t[1:2].isdigit() else t)
        self.e_cmd.delete(0, "end")

    # --- Datos ---
    def guardar_csv(self):
        if not (self.filas_pid or self.filas_ens or self.est.resultados):
            self.mostrar_toast("No hay datos para guardar", True)
            return
        dest = filedialog.askdirectory(title="Carpeta donde guardar los CSV",
                                       initialdir=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs"))
        if not dest:
            return
        sello = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        hechos = []

        def escribir(nombre, encabezado, filas):
            ruta = os.path.join(dest, f"{nombre}_{sello}.csv")
            with open(ruta, "w", encoding="utf-8", newline="") as fh:
                fh.write(encabezado + "\n" + "\n".join(filas) + "\n")
            hechos.append(os.path.basename(ruta))

        if self.filas_pid:
            escribir("pid", "t_pc_s,vista,t_fw,SP_mlmin,RPMref,RPMmin,RPMavg,RPMmax,Q_mlmin,err_RPM,PWM,P,I,D",
                     self.filas_pid)
        if self.filas_ens:
            escribir("ensayo", "t_pc_s,PWM_elegido,t_ms,RPMmin,RPMavg,RPMmax,PWM", self.filas_ens)
        if self.est.resultados:
            escribir("resumen_ensayos", "PWM,RPM_prom,duracion_s,vueltas,errores_I2C",
                     [",".join("" if x is None else str(x) for x in (r.pwm, r.rpm, r.duracion, r.vueltas, r.errores))
                      for r in self.est.resultados])
        self.mostrar_toast("Guardado: " + ", ".join(hechos))

    def borrar_datos(self):
        self.ts.clear(); self.pts.clear(); self.filas_pid.clear(); self.filas_ens.clear()
        self.est.resultados.clear()
        self.tabla.delete(*self.tabla.get_children())
        self._marcar()
        self.refrescar_ui()

    # ============================ Consola y avisos =======================
    def log_linea(self, txt, tag=""):
        self.log.configure(state="normal")
        abajo = self.log.yview()[1] > 0.98
        self.log.insert("end", txt + "\n", tag or ())
        lineas = int(self.log.index("end-1c").split(".")[0])
        if lineas > LOG_MAX:
            self.log.delete("1.0", f"{lineas - LOG_MAX}.0")
        self.log.configure(state="disabled")
        if abajo:
            self.log.see("end")

    def mostrar_toast(self, txt, err=False):
        self.toast.configure(text=txt, fg="#ffb3ad" if err else TEXTO,
                             highlightbackground="#f85149" if err else BORDE)
        self.toast.place(relx=0.5, rely=1.0, y=-20, anchor="s")
        self.toast.lift()
        if self._toast_id:
            self.after_cancel(self._toast_id)
        self._toast_id = self.after(3000, self.toast.place_forget)

    # =============================== Gráficos ============================
    def _marcar(self):
        self.sucio = True

    def _unidad(self, q):
        self.unidad_q.set(q)
        self._marcar()
        self.refrescar_ui()

    def _pausa(self):
        self.pausado = not self.pausado
        self.t_pausa = self.ahora()
        self.b_pausa.configure(text="Reanudar" if self.pausado else "Pausar")
        self._marcar()

    def _bucle_dibujo(self):
        if self.sucio or not self.pausado:
            k = ML_POR_VUELTA if self.unidad_q.get() else 1.0
            self._grafico(self.c_top, "Caudal [ml/min]" if self.unidad_q.get() else "Velocidad [RPM]",
                          series=[(lambda p: None if p.ref is None else p.ref * k, SP_COL, 1.5, (6, 4)),
                                  (lambda p: None if p.v is None else p.v * k, ACENTO, 2, None)],
                          banda=(lambda p: p.vmin * k, lambda p: p.vmax * k),
                          pad_min=20 if self.unidad_q.get() else 3)
            self._grafico(self.c_pwm, "PWM [%]", series=[(lambda p: p.pwm, PWM_COL, 1.8, None)], fijo=(0, 100))
            self.sucio = False
        self.after(100, self._bucle_dibujo)

    @staticmethod
    def _paso_lindo(rango, n):
        import math
        crudo = rango / n
        p = 10 ** math.floor(math.log10(crudo))
        f = crudo / p
        return (1 if f < 1.5 else 2 if f < 3 else 5 if f < 7 else 10) * p

    def _grafico(self, cv, titulo, series, banda=None, fijo=None, pad_min=1):
        cv.delete("all")
        W, H = cv.winfo_width(), cv.winfo_height()
        L, R, T, B = 60, 14, 12, 24
        pw, ph = W - L - R, H - T - B
        if pw < 20 or ph < 20:
            return
        ventana = {"10 s": 10, "30 s": 30, "1 min": 60, "5 min": 300}[self.ventana.get()]
        t_max = self.t_pausa if self.pausado else self.ahora()
        t_min = t_max - ventana
        i0 = max(0, bisect.bisect_left(self.ts, t_min) - 1)
        i1 = bisect.bisect_right(self.ts, t_max)
        vis = self.pts[i0:i1]
        paso = max(1, len(vis) // (pw * 2))     # diezmado: ~2 puntos por píxel
        vis = vis[::paso]

        if fijo:
            y_min, y_max = fijo
        else:
            vals = [y for p in vis for s in series if (y := s[0](p)) is not None]
            if vals:
                y_min, y_max = min(vals), max(vals)
            else:
                y_min, y_max = 0, 1
            pad = max((y_max - y_min) * 0.12, pad_min)
            y_min, y_max = y_min - pad, y_max + pad

        X = lambda t: L + (t - t_min) / ventana * pw
        Y = lambda y: T + (1 - (y - y_min) / (y_max - y_min)) * ph

        # Grilla y ejes
        py = self._paso_lindo(y_max - y_min, max(2, ph / 40))
        y = (y_min // py + 1) * py
        while y <= y_max:
            yy = Y(y)
            cv.create_line(L, yy, L + pw, yy, fill=GRILLA)
            cv.create_text(L - 6, yy, text=f"{y:g}", anchor="e", fill=TENUE, font=(FUENTE, 8))
            y += py
        px = self._paso_lindo(ventana, max(2, pw / 90))
        s = 0.0
        while s <= ventana + 1e-9:
            xx = X(t_max - s)
            cv.create_line(xx, T, xx, T + ph, fill=GRILLA)
            cv.create_text(xx, T + ph + 4, text="ahora" if s == 0 else f"−{s:g} s", anchor="n", fill=TENUE,
                           font=(FUENTE, 8))
            s += px
        cv.create_text(14, T + ph / 2, text=titulo, angle=90, fill="#c9d1d9", font=(FUENTE, 9))

        # Tramos continuos (se cortan si hay un hueco sin datos)
        tramos, tr = [], []
        for p in vis:
            if tr and p.t_pc - tr[-1].t_pc > HUECO:
                tramos.append(tr)
                tr = []
            tr.append(p)
        if tr:
            tramos.append(tr)

        recortar = lambda v: max(T, min(T + ph, v))
        if banda:
            lo, hi = banda
            for tr in tramos:
                ok = [p for p in tr if p.v is not None]
                if len(ok) < 2:
                    continue
                coords = []
                for p in ok:
                    coords += [X(p.t_pc), recortar(Y(hi(p)))]
                for p in reversed(ok):
                    coords += [X(p.t_pc), recortar(Y(lo(p)))]
                cv.create_polygon(coords, fill=BANDA, outline="")
        for val, color, ancho, guion in series:
            for tr in tramos:
                coords = []
                for p in tr + [None]:
                    y = val(p) if p is not None else None
                    if y is None:
                        if len(coords) >= 4:
                            cv.create_line(coords, fill=color, width=ancho, dash=guion or "")
                        coords = []
                        continue
                    coords += [X(p.t_pc), recortar(Y(y))]
        cv.create_rectangle(L, T, L + pw, T + ph, outline=BORDE)

        if not vis:
            msg = "Esperando datos (iniciá el PID o un ensayo)" if self.ser else "Conectá el Arduino para ver datos"
            cv.create_text(L + pw / 2, T + ph / 2, text=msg, fill="#59636e", font=(FUENTE, 11))


if __name__ == "__main__":
    Panel().mainloop()

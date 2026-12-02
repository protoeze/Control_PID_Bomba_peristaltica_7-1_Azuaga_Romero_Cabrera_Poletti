# Panel gráfico de la bomba

Dos versiones con las mismas funciones (modo oscuro, gráficos en vivo, PID, ensayo, CSV):

- **`panel_bomba.html`**: abrirlo con doble clic en **Chrome o Edge** (usa Web Serial). No hay que instalar nada.
- **`panel_bomba.py`**: aplicación de escritorio con tkinter.
  1. Instalar Python 3.10 o más nuevo desde python.org (trae tkinter), por ejemplo: `winget install Python.Python.3.12`
  2. `pip install pyserial`
  3. `python panel_bomba.py`

Antes de conectar hay que cerrar el monitor serie de PlatformIO: el puerto COM no se puede abrir dos veces.
Al conectar, el Arduino se reinicia y el panel se sincroniza con el estado que informa el firmware.

`protocolo.py` interpreta los mensajes del firmware. Si se cambian los textos de `armarMsg()` en `src/main.cpp`,
hay que actualizarlo (y también la función `procesarLinea` del HTML). Para probarlo con un log:
`python protocolo.py ../logs/<archivo>.log`

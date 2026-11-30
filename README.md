# Simulador PID en Python

La interfaz visual se conserva a partir del HTML original.
El cálculo del PID y la planta se ejecutan en Python. Flask sirve la página, una API REST para los comandos y un WebSocket por el que el backend envía cada paso de la simulación.

## Requisitos

- Python 3.9 o superior
- Flask
- flask-sock
- NumPy
- Control

## Instalación y ejecución

En una terminal, dentro de esta carpeta:

```bash
python -m venv .venv
```

Activá el entorno virtual:

**Windows (PowerShell):**

```powershell
.venv\Scripts\Activate.ps1
```

**macOS / Linux:**

```bash
source .venv/bin/activate
```

Instalá las dependencias y ejecutá:

```bash
pip install -r requirements.txt
python app.py
```

Abrí en el navegador:

<http://127.0.0.1:5000>

La consola muestra `Simulador PID ejecutándose en http://127.0.0.1:5000`
cuando el servidor está listo.

## Uso

- **Play / Pausa:** Play abre el WebSocket `/ws/step`. Mientras está abierto,
  el backend avanza el estado `DT = 0.02 s` en tiempo real y envía cada paso
  al navegador. Pausa cierra el socket y la simulación se detiene.
- **Reiniciar:** llama a `POST /post/reset` y vuelve al estado inicial con la
  perturbación desactivada.
- **Parámetros:** cualquier cambio en los campos envía `PATCH /post/params`,
  que actualiza los parámetros y reinicia la simulación.
- **Activar perturbación:** `POST /post/dist` alterna una perturbación aditiva
  constante en la entrada de la planta.

## Método numérico

### Planta

La planta es un sistema continuo de primer orden:

```text
G(s) = Kpl / (T*s + 1)
```

Se integra en cada paso con `control.forced_response`: se conserva el estado
interno entre pasos y se toma la salida al final de cada intervalo. La entrada
de la planta es la salida del actuador más la perturbación:

```text
ue[k] = Ka * u[k] + d[k]
```

### Controlador

El controlador es PID paralelo, con la derivada calculada sobre el error:

```text
e[k]   = r[k] - theta[k]
I[k]   = I[k-1] + 0.5 * (e[k] + e[k-1]) * DT
D[k]   = (e[k] - e[k-1]) / DT
u[k]   = Kp * e[k] + Ki * I[k] + Kd * D[k]
```

La integral se aproxima con la regla trapezoidal. No se aplica limitación
anti-windup ni filtro a la derivada.

## Notas

- No incluye el modo de simulación en Laplace de la versión intermedia: parte
  del simulador HTML original.
- La interfaz conserva los mismos controles, paneles y gráfica. Los cálculos
  del controlador y de la planta ocurren en el backend.
- El servidor está pensado para uso local con una sesión de simulación.
- Los parámetros por defecto son `ref=10`, `Kp=1`, `Ki=0.5`, `Kd=0.01`,
  `Ka=1`, `Kpl=1`, `T=1` y `dist=5`.

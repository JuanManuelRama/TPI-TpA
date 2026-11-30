import json
import time
from threading import Lock
from flask import Flask, request, send_file
from flask_sock import Sock
import control as ct
import numpy as np


class Params:
    
    """Parámetros del controlador PID."""
    
    def __init__(self, ref: float, Kp: float, Ki: float, Kd: float, Ka: float, Kpl: float, T: float, dist: float):
        self.ref = ref
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.Ka = Ka
        self.Kpl = Kpl
        self.Plant = ct.ss(ct.tf([Kpl], [T, 1.0]))
        self.dist = dist

    @staticmethod
    def default():
        """Devuelve los parámetros predeterminados."""
        return Params(
            ref=10.0,
            Kp=1.0,
            Ki=0.5,
            Kd=0.01,
            Ka=1.0,
            Kpl=1.0,
            T = 1,
            dist = 5.0,
        )
    
class State:
    """Estado del controlador PID y de la planta continua."""
    
    def __init__(self, time: float, theta: float, integral: float, previous_error: float, previous_theta: float, plant_x: np.ndarray, disturbance_on: bool):
        self.time = time
        self.theta = theta
        self.integral = integral
        self.previous_error = previous_error
        self.previous_theta = previous_theta
        self.plant_x = plant_x
        self.disturbance_on = disturbance_on
    
    @staticmethod
    def default(params: Params):
        """Devuelve el estado predeterminado."""
        return State(
            time=0.0,
            theta=0.0,
            integral=0.0,
            previous_error=0.0,
            previous_theta=0.0,
            plant_x=np.zeros(params.Plant.nstates, dtype=float),
            disturbance_on=False,
        )

app = Flask(__name__)
sock = Sock(app)


_lock = Lock()

DT = 0.02  # Paso de simulación: 20 ms
_params = Params.default()
_state = State.default(_params)


def reset_simulation():
    """Reinicia todas las variables de la simulación."""

    global _state
    _state = State.default(_params)


def advance_simulation():
    """Avanza el controlador PID y la planta continua un paso DT."""

    ref = _params.ref
    kp = _params.Kp
    ki = _params.Ki
    kd = _params.Kd
    ka = _params.Ka
    dist_value = _params.dist

    # Salida actual de la planta
    theta = _state.theta

    # Calcular error
    error = ref - theta

    # Término integral (integración trapezoidal)
    integral = _state.integral + 0.5 * (error + _state.previous_error) * DT

    # Término derivativo
    derivative = (error - _state.previous_error) / DT

    # Salida del PID
    control_output = error * kp + integral * ki + derivative * kd

    # Salida del actuador
    actuator_output = ka * control_output

    # Perturbación
    disturbance = dist_value if _state.disturbance_on else 0.0

    plant_input = actuator_output + disturbance

    # Integrar la planta continua durante DT
    time_points = np.array([_state.time, _state.time + DT])

    inputs = np.array([[plant_input, plant_input]] ,dtype=np.float64)

    response = ct.forced_response(
        _params.Plant,
        time_points,
        inputs=inputs,                                                                                               # type: ignore[arg-type]
        initial_state=_state.plant_x,                                                                       # type: ignore[arg-type]
        return_states=True
    )

    # Guarda el nuevo estado de la planta
    _state.plant_x = np.asarray(
        response.states[:, -1],
        dtype=float
    ).flatten()

    # Nueva salida de la planta
    theta_next = float(
        np.asarray(response.outputs).reshape(-1)[-1]
    )

    # Actualiza la memoria de la simulación
    _state.theta = theta_next
    _state.integral = integral
    _state.previous_error = error
    _state.previous_theta = theta

    _state.time += DT

    # Devuelve los datos de la simulación
    return {
        "time": _state.time,
        "ref": ref,
        "e": error,
        "p": error * kp,
        "i": integral * ki,
        "d_pid": derivative * kd,
        "u": control_output,
        "ua": actuator_output,
        "ue": plant_input,
        "theta": theta_next,
        "d": disturbance,
    }


@app.get("/")
def index():
    return send_file("index.html")


@sock.route("/ws/step")
def ws_step(ws):

    next_time = time.perf_counter()

    while ws.connected:
        with _lock:
            result = advance_simulation()

        ws.send(json.dumps(result))

        next_time += DT
        time.sleep(max(0.0, next_time - time.perf_counter()))


@app.post("/post/dist")
def post_dist():
    """Activa o desactiva la perturbación."""
    with _lock:
        _state.disturbance_on = not _state.disturbance_on
    return "", 204


@app.patch("/post/params")
def patch_params():
    """Actualiza los parámetros y reinicia la simulación."""

    global _params

    with _lock:
        _params = Params(**request.json)
        reset_simulation()

        return "", 204

@app.post("/post/reset")
def post_reset():
    """Reinicia la simulación."""

    with _lock:
        reset_simulation()

    return "", 204


if __name__ == "__main__":
    reset_simulation()

    print("Simulador PID ejecutándose en http://127.0.0.1:5000")

    app.run(
        host="127.0.0.1",
        port=5000,
        debug=False
    )

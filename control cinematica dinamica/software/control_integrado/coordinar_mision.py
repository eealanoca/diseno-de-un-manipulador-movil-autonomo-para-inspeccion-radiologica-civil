"""Coordina el lazo ROS de la base con la planta articular nativa de Simscape."""

from dataclasses import dataclass
import json
from math import atan2, cos, hypot, isfinite, sin
from pathlib import Path
from time import monotonic, sleep


PASO_BRAZO_S = .02
VELOCIDAD_BASE_M_S = .018
VELOCIDAD_BASE_RAD_S = .04
TOLERANCIA_ESTIBA_RAD = .035
VELOCIDAD_ESTIBA_RAD_S = .06
ESPERA_ACUSE_S = 3.25


def escribir_json(destino, datos):
    temporal = destino.with_suffix(".tmp")
    temporal.write_text(json.dumps(datos, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    temporal.replace(destino)


@dataclass(frozen=True)
class AcuseBrazo:
    paso: int
    t_s: float
    q_rad: tuple
    qd_rad_s: tuple
    terminado: bool
    proteccion: bool
    pinza: int
    fase: str
    motivo: str

    @classmethod
    def desde_json(cls, datos):
        paso, t = datos["paso"], float(datos["t_s"])
        q = tuple(float(v) for v in datos["q_rad"])
        qd = tuple(float(v) for v in datos["qd_rad_s"])
        if (type(paso) is not int or paso < 1 or len(q) != 6 or len(qd) != 6 or
                not all(isfinite(v) for v in (t, *q, *qd)) or abs(t - (paso - 1) * PASO_BRAZO_S) > 1e-6):
            raise ValueError("El acuse del brazo no tiene seis juntas finitas o el reloj no coincide.")
        terminado, proteccion, pinza = datos["terminado"], datos["proteccion"], datos["pinza"]
        if type(terminado) is not bool or type(proteccion) is not bool or pinza not in (0, 1):
            raise ValueError("El acuse contiene un estado de actuación inválido.")
        return cls(paso, t, q, qd, terminado, proteccion, int(pinza),
                   str(datos.get("fase", "")), str(datos.get("motivo", "")))

    def confirma_estiba(self, estiba):
        return (self.terminado and not self.proteccion and self.pinza == 0
                and max(abs(a - b) for a, b in zip(self.q_rad, estiba, strict=True)) <= TOLERANCIA_ESTIBA_RAD
                and max(map(abs, self.qd_rad_s)) <= VELOCIDAD_ESTIBA_RAD_S)


class BuzonBrazo:
    """Entrega una autorización por ciclo de base y verifica el acuse fechado."""

    def __init__(self, directorio, espera_s=ESPERA_ACUSE_S):
        self.directorio = directorio
        self.espera_s = espera_s
        self.permiso = directorio / "permiso_brazo.json"
        self.respuesta = directorio / "acuse_brazo.json"
        self.ultimo = None
        if not directorio.is_dir() or self.permiso.exists() or self.respuesta.exists():
            raise ValueError("El directorio del brazo debe existir y estar libre de intercambios anteriores.")

    def autorizar(self, hasta_paso, pose_base):
        if self.ultimo and (self.ultimo.terminado or self.ultimo.proteccion or hasta_paso <= self.ultimo.paso):
            raise ValueError("La autorización debe avanzar el reloj de una maniobra activa.")
        escribir_json(self.permiso, {
            "hasta_paso": hasta_paso, "permiso": True, "pose_base_m_rad": list(pose_base),
        })
        vence = monotonic() + self.espera_s
        while monotonic() < vence:
            try:
                datos = json.loads(self.respuesta.read_text(encoding="utf-8"))
            except FileNotFoundError:
                sleep(.004)
                continue
            acuse = AcuseBrazo.desde_json(datos)
            if acuse.paso > hasta_paso:
                raise ValueError("La planta avanzó fuera del intervalo autorizado.")
            if acuse.proteccion or acuse.terminado or acuse.paso == hasta_paso:
                if self.ultimo and acuse.paso <= self.ultimo.paso:
                    raise ValueError("El acuse del brazo es anterior a la autorización vigente.")
                self.ultimo = acuse
                return acuse
            sleep(.004)
        raise TimeoutError("Simscape no confirmó el intervalo de control del brazo.")

    def revocar(self):
        paso = self.ultimo.paso if self.ultimo else 0
        escribir_json(self.permiso, {"hasta_paso": paso, "permiso": False})


def integrar_control_en_linea(control_movil):
    """Agrega la exclusión entre tracción y manipulación al controlador ROS existente."""

    class ControlIntegrado(control_movil):
        def __init__(self, config, mapa, piloto):
            super().__init__(config, mapa, piloto)
            from sensor_msgs.msg import JointState
            from std_msgs.msg import String

            parametros = config["control_integrado"]
            carpeta = Path("brazo_en_linea")
            self.buzon_brazo = BuzonBrazo(carpeta)
            escena = json.loads((carpeta / "escena.json").read_text(encoding="utf-8"))
            self.estiba = tuple(escena["estiba_rad"])
            self.pose_estacion = tuple(parametros["pose_estacion"])
            self.maximo_brazo_s = float(parametros["maximo_brazo_s"])
            self.pasos_por_ciclo = round(self.periodo / PASO_BRAZO_S)
            if (abs(self.pasos_por_ciclo * PASO_BRAZO_S - self.periodo) > 1e-9 or
                    self.maximo_brazo_s < self.periodo or
                    abs(self.maximo_brazo_s / self.periodo - round(self.maximo_brazo_s / self.periodo)) > 1e-9):
                raise ValueError("Los relojes y el horizonte del brazo deben cerrar en ciclos completos.")
            self.estado_brazo = "pendiente"
            self.base_inmovil_confirmada = False
            self.inicio_brazo = None
            self.fin_brazo = None
            self.ciclos_brazo = 0
            self.estado_msg = JointState
            self.modo_msg = String
            self.publicar_juntas = self.create_publisher(JointState, "/aether/brazo/joint_states", 10)
            self.publicar_modo = self.create_publisher(String, "/aether/brazo/estado_control", 10)
            self.registro_brazo = carpeta / "acuses_ros.jsonl"

        def estacion_habilitada(self, pose, v, w, vigente, lidar_vigente):
            delta = pose[3] - self.pose_estacion[3]
            return (vigente and lidar_vigente and abs(v) <= VELOCIDAD_BASE_M_S
                    and abs(w) <= VELOCIDAD_BASE_RAD_S
                    and hypot(pose[0] - self.pose_estacion[0], pose[1] - self.pose_estacion[1]) <= .03
                    and abs(atan2(sin(delta), cos(delta))) <= .04)

        def registrar_acuse(self, t, acuse):
            mensaje = self.estado_msg()
            nanos = round((self.inicio_brazo + acuse.t_s) * 1e9)
            mensaje.header.stamp.sec, mensaje.header.stamp.nanosec = divmod(nanos, 10**9)
            mensaje.header.frame_id = "base_link"
            mensaje.name = [f"j{j}" for j in range(1, 7)]
            mensaje.position, mensaje.velocity = list(acuse.q_rad), list(acuse.qd_rad_s)
            self.publicar_juntas.publish(mensaje)
            datos = dict(t_supervisor_s=t, sello_ros_ns=nanos, paso=acuse.paso, t_brazo_s=acuse.t_s,
                         q_rad=acuse.q_rad, qd_rad_s=acuse.qd_rad_s, pinza=acuse.pinza,
                         terminado=acuse.terminado, proteccion=acuse.proteccion, fase=acuse.fase,
                         motivo=acuse.motivo)
            registro = json.dumps(datos, ensure_ascii=False, allow_nan=False)
            self.publicar_modo.publish(self.modo_msg(data=registro))
            with self.registro_brazo.open("a", encoding="utf-8") as archivo:
                archivo.write(registro + "\n")

        def detener_brazo(self, plan, t, motivo):
            self.estado_brazo, self.fin_brazo = "interrumpida", t
            plan.update(fase=12, modo="fin", meta=None, v_max_m_s=0., orden_m23=(0., 0.))
            plan["telemetria"]["motivo"] = motivo
            try:
                self.buzon_brazo.revocar()
            except OSError as error:
                self.get_logger().error(f"No se escribió la revocación del brazo: {error}")

        def aplicar_orden(self, t, plan, v, w):
            aplicada = super().aplicar_orden(t, plan, v, w)
            if plan.get("confirmar_inmovilidad_brazo"):
                self.base_inmovil_confirmada = max(abs(x) for x in aplicada) <= 1e-10
            return aplicada

        def planificar(self, t, pose, v, w, estado, muestra, valor, vigente, estado_lectura):
            habilitada = self.estacion_habilitada(pose, v, w, vigente, estado["lidar_vigente"])
            entrada = self.estado_brazo == "pendiente" and estado["inspeccion_confirmada"]
            inmovilizando = self.estado_brazo == "inmovilizando"
            actuando = self.estado_brazo == "ejecutando"
            fin_verificado = (actuando and self.buzon_brazo.ultimo is not None
                             and self.buzon_brazo.ultimo.confirma_estiba(self.estiba))
            entradas = estado
            if entrada or inmovilizando or actuando:
                entradas = dict(estado, inspeccion_confirmada=bool(fin_verificado and habilitada))
            plan, origen = super().planificar(t, pose, v, w, entradas, muestra, valor, vigente, estado_lectura)
            restante = self.maximo_brazo_s - self.ciclos_brazo * self.periodo
            margen = plan["telemetria"].get("tiempo_restante_s", 0.)
            if entrada:
                if habilitada and plan["fase"] == 3 and isfinite(margen) and margen >= restante:
                    self.estado_brazo = "inmovilizando"
                    plan.update(orden_m23=(0., 0.), v_max_m_s=0., confirmar_inmovilidad_brazo=True)
                else:
                    self.estado_brazo = "omitida"
                    if plan["fase"] == 3:
                        anteriores = reversed(self.supervisor.ruta[:self.supervisor.indice])
                        self.supervisor.iniciar_retorno(anteriores, "ventana_brazo_no_autorizada")
                    plan["telemetria"]["motivo"] = "ventana_brazo_no_autorizada"
            elif inmovilizando:
                if (self.base_inmovil_confirmada and habilitada and plan["fase"] == 3
                        and isfinite(margen) and margen >= restante):
                    self.inicio_brazo, self.estado_brazo = t, "ejecutando"
                else:
                    self.detener_brazo(plan, t, "base_inmovil_no_confirmada")
            elif fin_verificado and habilitada:
                self.estado_brazo = "completada" if plan["fase"] == 5 else "estiba_sin_regreso"
                self.fin_brazo = t
            elif actuando and (not habilitada or plan["fase"] != 3 or
                               not isfinite(margen) or margen + 1e-8 < restante):
                self.detener_brazo(plan, t, "permiso_brazo_revocado")

            if self.estado_brazo == "ejecutando":
                if restante < self.periodo - 1e-8:
                    self.detener_brazo(plan, t, "horizonte_brazo_agotado")
                else:
                    plan.update(fase=4, modo="manipulacion", orden_m23=(0., 0.), v_max_m_s=0.)
                    self.ciclos_brazo += 1
                    try:
                        acuse = self.buzon_brazo.autorizar(self.ciclos_brazo * self.pasos_por_ciclo, pose)
                        self.registrar_acuse(t, acuse)
                        if acuse.proteccion or (acuse.terminado and not acuse.confirma_estiba(self.estiba)):
                            self.detener_brazo(plan, t, "proteccion_brazo_o_estiba_no_confirmada")
                    except (ValueError, OSError, TimeoutError, KeyError, TypeError) as error:
                        self.get_logger().error(str(error))
                        self.detener_brazo(plan, t, "acuse_brazo_no_valido")
            ultimo = self.buzon_brazo.ultimo
            if plan["fase"] == 4:
                plan["decision_m23"]["modo"] = "manipulacion"
            plan["telemetria"].update(
                estado_brazo_integrado=self.estado_brazo, paso_brazo_integrado=ultimo.paso if ultimo else 0,
                pinza_brazo_integrado=ultimo.pinza if ultimo else None,
            )
            return plan, origen

        def guardar(self):
            super().guardar()
            if self.estado_brazo == "ejecutando":
                self.buzon_brazo.revocar()
            escribir_json(Path("resumen_control_integrado.json"), {
                "estado": self.estado_brazo, "inicio_s": self.inicio_brazo, "fin_s": self.fin_brazo,
                "ciclos_brazo": self.ciclos_brazo,
                "estiba_acusada": bool(self.buzon_brazo.ultimo and self.buzon_brazo.ultimo.confirma_estiba(self.estiba)),
            })

    return ControlIntegrado

"""Autoriza la etapa de brazo de Simscape dentro de la misión del JS6300."""

from hashlib import sha256
import json
from math import atan2, ceil, cos, hypot, isfinite, sin
from pathlib import Path


def leer_programa(carpeta, datos, periodo):
    archivo = (carpeta / datos["resumen_brazo"]).resolve()
    contenido = archivo.read_bytes()
    if sha256(contenido).hexdigest() != datos["sha256_resumen_brazo"]:
        raise ValueError("El programa del brazo difiere de la revisión autorizada.")
    resumen = json.loads(contenido)
    if any(resumen.get(k) is not True for k in ("exito", "estiba_inicial", "estiba_final")):
        raise ValueError("La maniobra requiere éxito comprobado y estiba en ambos extremos.")
    duracion = float(resumen["duracion_s"])
    if not isfinite(duracion) or duracion <= 0:
        raise ValueError("La duración de la maniobra debe ser positiva y finita.")
    return ceil(duracion / periodo - 1.e-9) * periodo


class VentanaManipulacion:
    def __init__(self, datos, duracion):
        self.pose = datos["pose_inspeccion_m_rad"]
        self.tolerancia_m = float(datos["tolerancia_pose_m"])
        self.tolerancia_rad = float(datos["tolerancia_yaw_rad"])
        self.duracion_s = duracion
        self.inicio = None
        self.fin = None
        self.estado = "pendiente"

    def habilitada(self, pose, v, w, vigente, lidar):
        error_yaw = pose[3] - self.pose[3]
        return (vigente and lidar and abs(v) <= .018 and abs(w) <= .04
                and hypot(pose[0] - self.pose[0], pose[1] - self.pose[1]) <= self.tolerancia_m
                and abs(atan2(sin(error_yaw), cos(error_yaw))) <= self.tolerancia_rad)


def integrar_manipulacion(control_movil):
    """Acopla la reproducción verificada del brazo con un interbloqueo de base en vivo."""
    class ControlConManipulacion(control_movil):
        def __init__(self, config, mapa, piloto):
            super().__init__(config, mapa, piloto)
            datos = config["manipulacion_m26"]
            programa = leer_programa(Path.cwd(), datos, self.periodo)
            self.ventana_brazo = VentanaManipulacion(datos, programa)

        def planificar(self, t, pose, v, w, estado, muestra, valor, vigente, estado_lectura):
            ventana = self.ventana_brazo
            entrada = (ventana.estado == "pendiente" and self.supervisor.modo == "inspeccion"
                       and estado["inspeccion_confirmada"])
            en_maniobra = ventana.estado == "ejecutando"
            permitido = ventana.habilitada(pose, v, w, vigente, estado["lidar_vigente"])
            terminado = en_maniobra and t >= ventana.inicio + ventana.duracion_s - 1.e-8
            datos_control = estado
            if entrada or en_maniobra:
                datos_control = dict(estado, inspeccion_confirmada=terminado and permitido)

            plan, origen = super().planificar(
                t, pose, v, w, datos_control, muestra, valor, vigente, estado_lectura)
            diagnostico = plan["telemetria"]
            margen = diagnostico.get("tiempo_restante_s", 0.)
            reserva_disponible = (isfinite(margen) and margen + 1.e-8 >= ventana.duracion_s
                                  and plan["fase"] == 3)

            if entrada and permitido and reserva_disponible:
                ventana.inicio = t
                ventana.estado = "ejecutando"
                self.supervisor.inspeccion = True
            elif entrada:
                ventana.estado = "omitida"
                if plan["fase"] == 3:
                    hitos = reversed(self.supervisor.ruta[:self.supervisor.indice])
                    self.supervisor.iniciar_retorno(hitos, "maniobra_sin_autorizacion_m26")
                    diagnostico["motivo"] = self.supervisor.motivo
            elif en_maniobra and terminado and permitido and plan["fase"] == 5:
                ventana.fin = t
                ventana.estado = "completada"
            elif en_maniobra and (not permitido or plan["fase"] != 3 or not isfinite(margen)
                                 or margen + 1.e-8 < ventana.inicio + ventana.duracion_s - t):
                ventana.fin = t
                ventana.estado = "interrumpida"
                plan.update(fase=12, modo="fin", meta=None, v_max_m_s=0.)
                diagnostico["motivo"] = "proteccion_durante_manipulacion_m26"

            if ventana.estado == "ejecutando":
                plan.update(fase=4, modo="manipulacion", orden_m23=(0., 0.))
                diagnostico.update(motivo="base_inmovil_manipulacion_m26", inspeccion=1)
                plan["decision_m23"]["modo"] = "manipulacion"
            diagnostico.update(estado_brazo_m26=ventana.estado,
                               inicio_brazo_m26_s=ventana.inicio, fin_brazo_m26_s=ventana.fin)
            return plan, origen

        def guardar(self):
            super().guardar()
            ventana = self.ventana_brazo
            resumen = dict(inicio_s=ventana.inicio, fin_s=ventana.fin,
                           duracion_plan_s=ventana.duracion_s, estado=ventana.estado,
                           evidencia_brazo="simscape_verificado_por_traza")
            Path("mision_manipulacion.json").write_text(
                json.dumps(resumen, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    return ControlConManipulacion

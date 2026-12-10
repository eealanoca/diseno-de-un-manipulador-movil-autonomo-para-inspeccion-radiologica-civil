"""Control móvil M23 sobre el banco ROS 2, Gazebo y Simulink del JS6300."""

import argparse
import importlib.util
import json
from pathlib import Path
import sys

from control_movil import Seguidor, Selector
from selector_retorno import SelectorRetorno


ruta_m20 = Path(__file__).resolve().parents[1] / "mision_m20"
sys.path.insert(0, str(ruta_m20))
especificacion = importlib.util.spec_from_file_location("aether_m20", ruta_m20 / "nodo_ros.py")
m20 = importlib.util.module_from_spec(especificacion)
especificacion.loader.exec_module(m20)


class NavegacionMovil(m20.m17.Navegacion):
    def consigna(self, plan, pose, observacion):
        if "orden_m23" not in plan:
            return super().consigna(plan, pose, observacion)
        v, w = plan["orden_m23"]
        self.v_anterior = v
        self.detenido_s = 0.
        return v, w, False


class ControlMovil(m20.ControlRuta):
    def __init__(self, config, mapa, piloto):
        super().__init__(config, mapa, piloto)
        self.navegacion = NavegacionMovil(self.periodo)
        limites_x = config["m23"]["corredor_x_m"]
        self.seguidor = Seguidor(self.supervisor.malla, limites_x)
        self.selector = Selector(self.supervisor.malla, self.periodo, limites_x)
        self.selector_retorno = None
        if config["m23"].get("preferencias_retorno", False):
            geometria = config["m20"]
            self.selector_retorno = SelectorRetorno(self.supervisor.malla,
                                                   geometria["radio_circunscrito_base_m"],
                                                   geometria["ancho_base_m"], limites_x)
        self.decisiones = []
        self.velocidad_previa = 0.

    def observar_lidar(self, pose, sello):
        # En un cruce dinámico se descarta una traza vencida. No entra al mapa persistente.
        self.seguidor.observar(sello, pose, self.scan.ranges)

    def planificar(self, t, pose, v, w, estado, muestra, valor, vigente, estado_lectura):
        plan, origen = super().planificar(t, pose, v, w, estado, muestra, valor, vigente, estado_lectura)
        caja = self.seguidor.al_tiempo(t)
        decision = dict(t_s=float(t), modo=plan["modo"], candidatos=[], caja=caja, seleccion=None,
                        v_objetivo_m_s=plan["v_max_m_s"],
                        t_lidar_s=m20.m17.segundos(self.scan.header.stamp) if self.scan is not None else None)
        if plan["fase"] == 1 and estado["lidar_vigente"]:
            orden, modo, candidatas = self.selector.elegir(
                pose, plan["meta"], plan["v_max_m_s"], self.velocidad_previa, caja, estado["frente_m"])
            plan["orden_m23"] = orden
            elegible = any(c["seleccionada"] for c in candidatas)
            decision.update(modo=modo, seleccion=orden if elegible else None, candidatos=candidatas,
                            paro_contingencia=not elegible)
            if modo != "avance":
                plan["telemetria"]["motivo"] = "espera_cruce_movil" if modo == "espera" else "desvio_cruce_movil"
        elif self.selector_retorno is not None and plan["fase"] == 5 and estado["lidar_vigente"]:
            plan["evaluar_retorno_m23"] = (pose, caja, estado["frente_m"])
        plan["decision_m23"] = decision
        return plan, origen

    def aplicar_orden(self, t, plan, v, w):
        decision = plan.get("decision_m23")
        datos_retorno = plan.get("evaluar_retorno_m23")
        if plan["fase"] == 5 and datos_retorno is not None:
            pose, caja, frente = datos_retorno
            orden, detalle = self.selector_retorno.evaluar(
                pose, (v, w), caja, frente, self.navegacion.acoplamiento)
            decision.update(detalle)
            v, w = orden
        aplicada = super().aplicar_orden(t, plan, v, w)
        self.velocidad_previa = aplicada[0]
        if datos_retorno is not None:
            self.navegacion.v_anterior = aplicada[0]
        if decision is not None:
            if plan["fase"] >= 8:
                decision.update(modo="fin", candidatos=[], seleccion=None)
                for campo in ("regimen_retorno", "paro_contingencia"):
                    decision.pop(campo, None)
            decision.update(aplicada=list(aplicada), fase=int(plan["fase"]))
            plan["telemetria"]["modo_m23"] = decision["modo"]
            self.decisiones.append(decision)
        return aplicada

    def guardar(self):
        super().guardar()
        if self.decisiones:
            temporal = Path("decision_m23.jsonl.tmp")
            with temporal.open("w", encoding="utf-8") as archivo:
                for decision in self.decisiones:
                    archivo.write(json.dumps(decision, ensure_ascii=False, allow_nan=False) + "\n")
            temporal.replace("decision_m23.jsonl")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--piloto-dds", action="store_true")
    args = parser.parse_args()
    cfg = json.loads(Path("parametros.json").read_text(encoding="utf-8"))
    dosis = cfg["dosis"]
    ros = m20.m17
    mapa = ros.Dosimetro(Path("/aether") / cfg["campo_openmc"], k_sigma=dosis["k_sigma"],
                         tasa_sin_soporte_Gy_s=dosis["tasa_sin_soporte_Gy_s"])
    mapa.offsets_m[0] = cfg["instrumento"]["xyz_m"]
    ros.init()
    sensor = ros.Sensor(cfg["instrumento"], mapa)
    clase = ControlMovil
    if cfg.get("control_integrado"):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "control_integrado"))
        from coordinar_mision import integrar_control_en_linea
        clase = integrar_control_en_linea(ControlMovil)
    elif cfg.get("manipulacion_m26"):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "manipulacion_m26"))
        from compuerta_mision import integrar_manipulacion
        clase = integrar_manipulacion(ControlMovil)
    controlador = clase(cfg, mapa, args.piloto_dds)
    ejecutor = ros.SingleThreadedExecutor()
    ejecutor.add_node(sensor)
    ejecutor.add_node(controlador)
    Path("node_m17_listo.txt").write_text("Nodos M23 listos.\n", encoding="utf-8")
    try:
        while not controlador.terminado:
            ejecutor.spin_once(timeout_sec=.1)
    except (KeyboardInterrupt, ros.ExternalShutdownException):
        pass
    finally:
        controlador.guardar()
        ejecutor.shutdown()
        controlador.destroy_node()
        sensor.destroy_node()
        ros.try_shutdown()


if __name__ == "__main__":
    main()

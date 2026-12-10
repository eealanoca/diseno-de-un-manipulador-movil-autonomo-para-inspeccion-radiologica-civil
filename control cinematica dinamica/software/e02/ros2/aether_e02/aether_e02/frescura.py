"""Registro de recepción local para diagnóstico periódico."""


class Frescura:
    def __init__(self, plazo):
        self.plazo = plazo
        self.instante = None
        self.valor = None

    def registrar(self, valor, instante):
        self.valor = valor
        self.instante = instante

    def estado(self, ahora):
        if self.instante is None:
            return "sin dato", None
        edad = ahora - self.instante
        if not 0 <= edad <= self.plazo:
            return "caducado", edad
        if self.valor is None:
            return "inválido", edad
        return "vigente", edad

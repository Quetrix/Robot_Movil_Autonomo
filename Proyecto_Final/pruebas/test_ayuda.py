"""La ayuda cubre todos los programas ejecutables y sus subcomandos reales."""
import ast
import glob
import os
import sys
import unittest
from pathlib import Path

RAIZ = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(RAIZ))

import ayuda


def ejecutables():
    for ruta in glob.glob(str(RAIZ / "*.py")) + glob.glob(str(RAIZ / "herramientas_conos" / "*.py")):
        texto = open(ruta, encoding="utf-8").read()
        if '__name__ == "__main__"' in texto and not ruta.endswith("ayuda.py"):
            yield os.path.relpath(ruta, RAIZ).replace(os.sep, "/"), texto


def subcomandos_reales(texto):
    """add_parser("x") y choices=(...) de un argumento posicional 'modo'."""
    subs = set()
    for nodo in ast.walk(ast.parse(texto)):
        if isinstance(nodo, ast.Call) and getattr(nodo.func, "attr", "") == "add_parser" and nodo.args:
            subs.add(nodo.args[0].value)
        if isinstance(nodo, ast.Call) and getattr(nodo.func, "attr", "") == "add_argument" and nodo.args \
                and getattr(nodo.args[0], "value", "") in ("modo", "modo_cmd"):
            for kw in nodo.keywords:
                if kw.arg == "choices":
                    subs |= {e.value for e in kw.value.elts}
    return subs


class Ayuda(unittest.TestCase):
    def test_todos_los_programas_y_subcomandos(self):
        listados = {p[0]: {s for s, _ in p[2] if not s.startswith("(")} for p in ayuda.todos()}
        for archivo, texto in ejecutables():
            self.assertIn(archivo, listados, "falta %s en ayuda.PROGRAMAS" % archivo)
            self.assertEqual(listados[archivo], subcomandos_reales(texto), archivo)
        for archivo in listados:
            self.assertTrue((RAIZ / archivo).exists(), "ayuda lista %s y no existe" % archivo)

    def test_buscar_prefijo(self):
        self.assertEqual(ayuda.buscar("diag")[0], "diagnostico.py")
        self.assertEqual(ayuda.buscar("paso2")[0], "herramientas_conos/paso2_calibrar_color.py")


if __name__ == "__main__":
    unittest.main()

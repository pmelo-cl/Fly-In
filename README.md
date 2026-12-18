<div align="center">

# Fly-in

**Sistema de enrutado de drones: A\*, k caminos mínimos y planificación sin conflictos**

![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white) ![42 Madrid](https://img.shields.io/badge/42-Madrid-000000?logo=42&logoColor=white) ![Nota 42](https://img.shields.io/badge/Nota-125%2F100-success)

</div>

> *Este proyecto ha sido creado como parte del currículo de 42 por pmelo-cl.*

| | |
|:--|:--|
| **Tipo** | Proyecto del Common Core · Milestone 3 |
| **Lenguaje** | Python 3.10+ (`flake8` + `mypy`) |
| **Algoritmos** | A\* · Dijkstra inverso · k caminos más cortos · CBS |
| **Nota** | 125/100 |

## Índice

- [Descripción](#descripción)
- [Instrucciones](#instrucciones)
- [Formato del mapa](#formato-del-mapa)
- [Formato de salida](#formato-de-salida)
- [Algoritmos](#algoritmos-y-estrategia)
- [Representación visual](#representación-visual)
- [Recursos](#recursos)

## Descripción

Simulación de una flota de drones que debe viajar desde un *hub* de salida hasta un *hub* de destino a través de un grafo de zonas conectadas, **minimizando el número total de turnos**. Cada zona condiciona el movimiento:

| Zona | Efecto |
|:--|:--|
| `normal` | Cuesta 1 turno entrar |
| `priority` | Cuesta 1 turno y el buscador de rutas la favorece |
| `restricted` | Cuesta 2 turnos: el dron ocupa la conexión el primer turno y llega en el segundo |
| `blocked` | Inaccesible |

Además, las zonas pueden limitar los drones simultáneos (`max_drones`) y las conexiones su capacidad (`max_link_capacity`).

## Instrucciones

Requisitos: Python 3.10+, `flake8` y `mypy`.

```bash
make install
make run MAP=maps/mi_mapa.txt     # o: python main.py maps/mi_mapa.txt
make lint
make clean
```

## Formato del mapa

```text
nb_drones: 5

start_hub: hub 0 0 [color=green]
end_hub: goal 10 10 [color=yellow]
hub: roof1 3 4 [zone=restricted color=red]
hub: corridorA 4 3 [zone=priority color=green max_drones=2]
hub: obstacleX 5 5 [zone=blocked color=gray]

connection: hub-roof1
connection: hub-corridorA
connection: corridorA-goal [max_link_capacity=2]
```

- `nb_drones` debe ir primero y ser un entero positivo.
- Exactamente un `start_hub` y un `end_hub`.
- Los nombres de zona no pueden contener guiones ni espacios.
- Los metadatos entre `[...]` son opcionales; las líneas con `#` son comentarios.

En [`maps/`](maps) hay mapas de ejemplo de distinta dificultad.

## Formato de salida

Una línea por turno con todos los movimientos:

```text
D1-roof1 D2-corridorA
D1-roof2 D2-tunnelB
D1-goal D2-goal
```

`D<ID>-<zona>` indica llegada a una zona; `D<ID>-<conexión>` indica tránsito por una conexión restringida (primer turno de dos). Los drones que no se mueven no aparecen y los que han llegado al destino dejan de listarse.

## Algoritmos y estrategia

**A\* con heurística precalculada.** La heurística es una tabla de distancias de *Dijkstra inverso* desde el destino, calculada una vez y cacheada (clave: zona objetivo), de modo que cada consulta es O(1). Las zonas `priority` reciben una bonificación de desempate y las `blocked` se excluyen directamente por `Zone.is_accessible`.

**k caminos más cortos (inspirado en Yen).** `find_k_shortest_paths` devuelve hasta k = 7 rutas distintas: vuelve a ejecutar A\* penalizando progresivamente las zonas intermedias de las rutas ya halladas, lo que empuja cada búsqueda hacia alternativas realmente diferentes. Es más simple y rápido que Yen estricto para mapas de este tamaño.

**Planificación sin conflictos (CBS).** El planificador espacio-temporal genera de antemano un calendario libre de colisiones respetando la capacidad de zonas y conexiones, así que en ejecución no hace falta replanificar.

**Motor de simulación.** Ejecuta el calendario turno a turno: avanza los drones en tránsito, despacha primero a los que menos pasos les quedan para que los lentos no bloqueen a los rápidos y comprueba la capacidad contra el estado actual y los movimientos ya comprometidos en el turno.

## Representación visual

La salida usa colores ANSI de 24 bits:

- **Zonas**: se colorean con su metadato `color` o, si falta, por tipo (verde = salida, amarillo = destino, azul = normal, naranja = restringida, gris oscuro = bloqueada, verde brillante = prioritaria).
- **Drones**: cada uno recibe un color propio de una paleta de 12 tonos que se repite en flotas mayores.
- **Conexiones en tránsito**: se muestran como `zonaA─zonaB` con los colores de ambos extremos.
- **Turnos**: cada línea indica el número de turno en negrita seguido de los movimientos separados por un punto medio atenuado.

## Recursos

- [A\* (Red Blob Games)](https://www.redblobgames.com/pathfinding/a-star/introduction.html) · [Dijkstra](https://en.wikipedia.org/wiki/Dijkstra%27s_algorithm) · [Algoritmo de Yen](https://en.wikipedia.org/wiki/Yen%27s_algorithm)
- Hart, Nilsson, Raphael (1968), *A Formal Basis for the Heuristic Determination of Minimum Cost Paths*
- Sharon, Stern, Felner, Sturtevant (2015), *Conflict-Based Search for Optimal Multi-Agent Pathfinding*
- Yen (1971), *Finding the K Shortest Loopless Paths in a Network*
- [`heapq`](https://docs.python.org/3/library/heapq.html) · [flake8](https://flake8.pycqa.org/) · [mypy](https://mypy.readthedocs.io/)

### Uso de IA

Se usó IA para redactar y revisar *docstrings* (PEP 257), revisar las anotaciones de tipo para `mypy` y corregir este README. Todo el código y la documentación se revisaron y probaron antes de integrarse.

## Autoría

**Pau Meló Climent** · [@pmelo-cl](https://github.com/pmelo-cl) · [LinkedIn](https://linkedin.com/in/pau-mel%C3%B3-climent-b6b42b254)

Progreso completo del Common Core: [42Cursus](https://github.com/pmelo-cl/42Cursus)

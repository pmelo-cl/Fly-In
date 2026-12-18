# Mapas de prueba

Colección de mapas para [Fly-in](../README.md), pensados para poner a prueba distintos aspectos del enrutado de drones, desde la navegación básica hasta límites de optimización.

| Categoría | Carpeta | Mapas (drones) | Objetivo |
|:--|:--|:--|:--|
| Fácil | `easy/` | `01_linear_path` (2) · `02_simple_fork` (4) · `03_basic_capacity` (4) | Navegación básica y primeras restricciones de capacidad |
| Media | `medium/` | `01_dead_end_trap` (5) · `02_circular_loop` (6) · `03_priority_puzzle` (5) | Callejones sin salida, bucles con zonas restringidas, zonas prioritarias |
| Difícil | `hard/` | `01_maze_nightmare` (8) · `02_capacity_hell` (12) · `03_ultimate_challenge` (15) | Laberintos con trampas, capacidades extremas, todos los retos combinados |
| Challenger | `challenger/` | `01_the_impossible_dream` (25) | Límites algorítmicos; puede no ser resoluble de forma óptima |

```bash
make run MAP=maps/easy/01_linear_path.txt
```

El formato de los mapas está descrito en el [README principal](../README.md#formato-del-mapa).

# mission_task_example

Ejemplo de la arquitectura Misión-Tarea-Capacidad: una **máquina de estados (FSM)** coordina
la misión y cada **tarea** es un *lifecycle node* que ejecuta un **behavior tree** definido
en XML.

## Componentes

| Clase | Fichero | Papel |
| --- | --- | --- |
| `TaskLifecycleNode` | `task_lifecycle_node.hpp/.cpp` | Base de las tareas: implementa los callbacks del ciclo de vida (`on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`, `on_shutdown`) y un timer que llama a `do_task_work()` mientras el nodo está activo (patrón *template method*). |
| `BTTaskNode` | `bt_task_node.hpp/.cpp` | Tarea genérica que ejecuta el BT cuyo XML recibe en el parámetro `bt_xml_file`. Carga el árbol la primera vez (`createTreeFromFile`) y le da un `tickOnce()` en cada ciclo. Los nodos BT que usan ROS (los del capítulo 6, `NavigationClient`, `HRIClient`) necesitan un `rclcpp::Node` normal, y un *lifecycle node* no lo es: por eso, como el BT Navigator de Nav2, la tarea crea al configurarse un nodo auxiliar propio (`<tarea>_bt`, por ejemplo `task_a_node_bt`), lo pone en el blackboard como `"node"`, lo hace girar (`spin_all()`) antes de cada tick y lo destruye al limpiarse. Los nodos BT propios se registran con `get_factory()` antes de configurar la tarea. |
| `MissionExecutor` | `mission_executor.hpp/.cpp` | FSM de la misión. Crea su propio timer a 10 Hz que llama a `update()`; al entrar en el estado de una tarea la configura y la activa, y cuando termina la desactiva y la limpia. Publica el estado en `/mission_state`. |
| `main` | `mission_fsm_example.cpp` | Crea el nodo `mission_fsm_node`, las tres tareas (`task_a_node`, `task_b_node`, `task_c_node`, con `create_task()`: cada una con su XML de `config/`, que se elige con los parámetros `task_a`, `task_b` y `task_c`, y con el nodo BT `Say` registrado) y el `MissionExecutor`, y los ejecuta en un `MultiThreadedExecutor`. |

## Máquina de estados de la misión

- `IDLE` → `TASK_A` tras 3 s.
- `TASK_A` → `TASK_B` si la tarea A termina con éxito; → `TASK_C` (recuperación) si falla.
- `TASK_B` → `COMPLETED` si termina con éxito; → `TASK_A` si falla (reintento).
- `TASK_C` → `COMPLETED` siempre.
- En `COMPLETED`, tras 0,5 s, el `MissionExecutor` detiene su timer: la misión no se repite
  (el proceso sigue en marcha hasta Ctrl-C).

Cada tarea pasa por `unconfigured → inactive → active` al empezar y vuelve a
`inactive → unconfigured` al terminar, de modo que puede ejecutarse de nuevo (por ejemplo,
`TASK_A` tras un fallo de `TASK_B`).

## Tareas (behavior trees)

Los XML por defecto (`task_a.xml`, `task_b.xml`, `task_c.xml`) usan solo nodos predefinidos de
BehaviorTree.CPP 4 (`Sequence`, `Fallback`, `SetBlackboard`, `AlwaysSuccess`), que no hace
falta registrar:

- `task_a.xml`: secuencia que registra su progreso en el blackboard. Siempre tiene éxito.
- `task_b.xml`: secuencia con un `Fallback` (acción principal y alternativa). Siempre tiene éxito.
- `task_c.xml`: tarea de recuperación. Siempre tiene éxito.

Para probar la recuperación, cambia el último nodo de `task_a.xml` por `<AlwaysFailure />`:
la misión pasará por `TASK_C`.

## Compilar y ejecutar

```bash
cd ~/asr_ws
colcon build --symlink-install --packages-select mission_task_example
source install/setup.bash
ros2 launch mission_task_example mission_task_example.launch.py
```

Con `log_level:=debug` se ven más detalles.

## Observar el sistema

```bash
ros2 topic echo /mission_state                 # estado de la FSM
ros2 lifecycle nodes                           # nodos con ciclo de vida
ros2 lifecycle get /task_a_node                # estado de una tarea
ros2 node list                                 # durante una tarea, también su nodo auxiliar (/task_a_node_bt)
ros2 topic echo /task_a_node/transition_event  # transiciones de una tarea
```

## Salida esperada (resumida)

```
[mission_fsm_node]: FSM Transition: IDLE -> TASK_A
[task_a_node]: [task_a_node] Configuring...
[task_a_node]: [task_a_node] Successfully activated
[task_a_node]: [task_a_node] BT completed successfully
[mission_fsm_node]: Task A completed successfully
[task_a_node]: [task_a_node] Successfully cleaned up
[mission_fsm_node]: FSM Transition: TASK_A -> TASK_B
...
[mission_fsm_node]: FSM Transition: TASK_B -> COMPLETED
[mission_fsm_node]: Mission completed. Shutting down...
```

## Las mismas tareas con simple_hri

El XML de cada tarea es un parámetro del programa (`task_a`, `task_b` y `task_c`: ficheros de
`config/`), así que el mismo programa, con el mismo `MissionExecutor`, ejecuta otras tareas sin
recompilar. `config/say_task_a.xml`, `say_task_b.xml` y `say_task_c.xml` usan una capacidad
real: cada tarea dice su nombre con simple_hri (nodo BT `Say`), en inglés, el idioma del libro.

```bash
ros2 launch simple_hri simple_hri.launch.py language:=en     # terminal 1: la capacidad
ros2 launch mission_task_example mission_task_example.launch.py \
  task_a:=say_task_a.xml task_b:=say_task_b.xml task_c:=say_task_c.xml   # terminal 2: la misión
```

Sin launch: `ros2 run mission_task_example mission_fsm_example --ros-args -p task_a:=say_task_a.xml
-p task_b:=say_task_b.xml -p task_c:=say_task_c.xml`.

El robot dice «Task A» y «Task B», y la misión termina. «Task C, recovery» solo se oye si la
tarea A falla (por ejemplo, con un XML de A que termine en `<AlwaysFailure />`). Sin simple_hri
en marcha, la tarea A falla a los 10 s y la misión pasa a la recuperación, que también falla (la
misión termina igualmente en `COMPLETED`: `TASK_C` lleva siempre a `COMPLETED`). Mientras habla
una tarea, `ros2 node list` muestra su nodo auxiliar (`/task_a_node_bt`...).

La acción BT `Say` (`bt_nodes/say_action.hpp/.cpp`) obtiene del blackboard el nodo auxiliar de la
tarea (`"node"`), crea sobre él su `HRIClient` y dice el texto del puerto `text` (acción
`/tts_action`).

## Ejercicios propuestos

1. Haz que `task_b.xml` falle y observa cómo la FSM reintenta desde `TASK_A`.
2. Añade un nodo BT propio (por ejemplo, uno que escriba un mensaje en el log), regístralo en
   la factoría de `BTTaskNode` (`get_factory()`, antes de que la FSM configure la tarea) y úsalo
   en un XML. Si el nodo usa ROS, obtiene el nodo auxiliar del blackboard (`"node"`), como los
   del capítulo 6.
3. Añade una cuarta tarea y su estado en la FSM.
4. Implementa la cancelación externa de la misión (por ejemplo, con un servicio).

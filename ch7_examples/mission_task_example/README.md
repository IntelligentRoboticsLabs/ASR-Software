# mission_task_example

Ejemplo de la arquitectura Misión-Tarea-Capacidad: una **máquina de estados (FSM)** coordina
la misión y cada **tarea** es un *lifecycle node* que ejecuta un **behavior tree** definido
en XML.

## Componentes

| Clase | Fichero | Papel |
| --- | --- | --- |
| `TaskLifecycleNode` | `task_lifecycle_node.hpp/.cpp` | Base de las tareas: implementa los callbacks del ciclo de vida (`on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`, `on_shutdown`) y un timer que llama a `do_task_work()` mientras el nodo está activo (patrón *template method*). |
| `BTTaskNode` | `bt_task_node.hpp/.cpp` | Tarea genérica que ejecuta el BT cuyo XML recibe en el parámetro `bt_xml_file`. Carga el árbol la primera vez (`createTreeFromFile`) y le da un `tickOnce()` en cada ciclo. |
| `MissionExecutor` | `mission_executor.hpp/.cpp` | FSM de la misión. Crea su propio timer a 10 Hz que llama a `update()`; al entrar en el estado de una tarea la configura y la activa, y cuando termina la desactiva y la limpia. Publica el estado en `/mission_state`. |
| `main` | `mission_fsm_example.cpp` | Crea el nodo `mission_fsm_node`, las tres tareas (`task_a_node`, `task_b_node`, `task_c_node`, cada una con su XML de `config/`) y el `MissionExecutor`, y los ejecuta en un `MultiThreadedExecutor`. |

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

Los XML de `config/` usan solo nodos predefinidos de BehaviorTree.CPP 4 (`Sequence`,
`Fallback`, `SetBlackboard`, `AlwaysSuccess`), que no hace falta registrar:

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

## Ejercicios propuestos

1. Haz que `task_b.xml` falle y observa cómo la FSM reintenta desde `TASK_A`.
2. Añade un nodo BT propio (por ejemplo, uno que escriba un mensaje en el log), regístralo en
   la factoría de `BTTaskNode` y úsalo en un XML.
3. Añade una cuarta tarea y su estado en la FSM.
4. Implementa la cancelación externa de la misión (por ejemplo, con un servicio).

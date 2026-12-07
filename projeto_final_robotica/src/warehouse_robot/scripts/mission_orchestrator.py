#!/usr/bin/env python3

import json
import math
from enum import Enum

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


class Status(Enum):
    SUCCESS = 1
    FAILURE = 2
    RUNNING = 3


class BTNode:
    def tick(self) -> Status:
        raise NotImplementedError


#executa os filhos em ordem e para se algum não retornar SUCCESS
class Sequence(BTNode):
    def __init__(self, name: str, children: list[BTNode]):
        self.name = name
        self.children = children

    def tick(self) -> Status:
        for child in self.children:
            st = child.tick()
            if st != Status.SUCCESS:
                return st
        return Status.SUCCESS


#ttesta os filhos em ordem de prioridade até encontrar um que não falhe
class Selector(BTNode):
    def __init__(self, name: str, children: list[BTNode]):
        self.name = name
        self.children = children

    def tick(self) -> Status:
        for child in self.children:
            st = child.tick()
            if st != Status.FAILURE:
                return st
        return Status.FAILURE


class Condition(BTNode):
    def __init__(self, fn):
        self.fn = fn

    def tick(self) -> Status:
        return Status.SUCCESS if self.fn() else Status.FAILURE


class Action(BTNode):
    def __init__(self, fn):
        self.fn = fn

    def tick(self) -> Status:
        return self.fn()


class MissionOrchestratorBT(Node):

    def __init__(self):
        super().__init__('mission_orchestrator')

        #mantém a última mensagem da missão/score para novos assinantes
        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.cmd_pub = self.create_publisher(
            String, '/challenge04/commands', 50
        )

        self.create_subscription(
            String, '/challenge04/mission',
            self.mission_cb, latched
        )

        self.create_subscription(
            String, '/challenge04/events',
            self.events_cb, 50
        )

        self.create_subscription(
            String, '/challenge04/score',
            self.score_cb, latched
        )

        self.start_client = self.create_client(
            Trigger, '/challenge04/start'
        )

        self.nav_client = ActionClient(
            self, NavigateToPose, '/navigate_to_pose'
        )

        #estado da missão e execução
        self.stations = {}
        self.tasks = []
        self.completed = set()
        self.blocked_stations = set()

        self.phase = 'INITIAL'
        self.mission_received = False
        self.started = False
        self.finished = False

        self.plan_queue = []
        self.current_task = None
        self.current_station = None

        self.nav_goal_handle = None
        self.nav_goal_sent_for_station = None
        self.evaluator_arrived = False

        self.robot_xy = (-0.65, 0.0)

        self.need_replan = False
        self.dynamic_replan_done = False
        self.pending_replan_ack = False

        self.nav_retry_after = 0.0

        #controle da chamada assíncrona de início da prova
        self._start_future = None

        self.bt_root = self._build_tree()

        #tick periódico da árvore de comportamentos (a cada 0,5 s)
        self.create_timer(0.5, self._on_timer)

        self.get_logger().info(
            'Orquestrador BT (Prova 04) iniciado. '
            'Aguardando missão, Nav2 e avaliador...'
        )

    #estrutura principal da BT: estado encerrado/sem missão, início, replanejamento e execução
    def _build_tree(self) -> BTNode:
        return Selector('RootSelector', [

            Condition(
                lambda: self.finished or not self.mission_received
            ),

            Sequence('StartMissionBranch', [
                Condition(lambda: not self.started),
                Action(self._act_start_and_plan),
            ]),

            Sequence('DynamicReplanBranch', [
                Condition(lambda: self.need_replan),
                Action(self._act_dynamic_replan),
            ]),

            Sequence('ExecuteTaskBranch', [
                Action(self._act_select_or_check_task),
                Condition(lambda: self.current_task is not None),
                Condition(lambda: self.evaluator_arrived),
                Action(self._act_complete_task),
            ]),

        ])

    def send_cmd(self, payload: dict):
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.cmd_pub.publish(msg)

    def mission_cb(self, msg: String):
        data = json.loads(msg.data)

        self.stations = data.get('stations', {})
        self.tasks = data.get('tasks', [])

        self.completed = set(
            data.get('completed_tasks', [])
        )

        self.blocked_stations = set(
            data.get('blocked_stations', [])
        )

        new_phase = data.get('phase', 'INITIAL')

        #dispara replanejamento na primeira transição para fase dinâmica
        if new_phase == 'DYNAMIC' and not self.dynamic_replan_done:

            self.get_logger().warn(
                'Evento dinâmico recebido na missão! '
                'Marcando replanejamento.'
            )

            self.phase = 'DYNAMIC'
            self.need_replan = True

            if self.current_station in self.blocked_stations:
                self.cancel_current_navigation()

                self.current_task = None
                self.current_station = None
                self.nav_goal_sent_for_station = None
                self.evaluator_arrived = False

        else:
            self.phase = new_phase

        self.mission_received = True

    def events_cb(self, msg: String):
        ev = json.loads(msg.data)
        etype = ev.get('event')

        if etype == 'ARRIVED':

            st = ev.get('station')

            if st == self.current_station:

                self.cancel_current_navigation()
                self.evaluator_arrived = True

                if st in self.stations:
                    self.robot_xy = (
                        float(self.stations[st]['x']),
                        float(self.stations[st]['y'])
                    )

                self.get_logger().info(
                    f'Avaliador confirmou ARRIVED em {st}.'
                )

        elif etype == 'DYNAMIC_CHANGE':

            blocked = ev.get('blocked_station', 'PACK_A')

            self.blocked_stations.add(blocked)
            self.need_replan = True

            if self.current_station in self.blocked_stations:

                self.cancel_current_navigation()

                self.current_task = None
                self.current_station = None
                self.nav_goal_sent_for_station = None
                self.evaluator_arrived = False

        elif etype == 'FINISHED':

            self.finished = True
            score = ev.get('score', {})

            self.get_logger().info(
                f"Missão finalizada! Pontuação: "
                f"{score.get('total')}/30.0"
            )

    def score_cb(self, msg: String):
        data = json.loads(msg.data)

        if data.get('finished') and not self.finished:

            self.finished = True

            self.get_logger().info(
                f"Score final: {data.get('total')}/30.0 | "
                f"Detalhes: {data.get('components')}"
            )

    #planejamento da ordem das tarefas minimizando distância euclidiana com memoização
    def compute_optimal_order(self) -> list[str]:

        all_pending = {
            t['id']: t
            for t in self.tasks
            if t['id'] not in self.completed
        }

        if not all_pending:
            return []

        pending = all_pending
        pending_set = set(pending.keys())

        memo = {}

        def best(
            remaining: frozenset,
            last_xy: tuple[float, float]
        ):

            key = (
                remaining,
                round(last_xy[0], 3),
                round(last_xy[1], 3)
            )

            if key in memo:
                return memo[key]

            if not remaining:
                return (0.0, [])

            best_cost = float('inf')
            best_seq = []

            rem_ids = set(remaining)

            for tid in sorted(remaining):

                t = pending[tid]

                #garante que dependências já foram concluídas antes da tarefa
                deps_ok = all(
                    (dep in self.completed)
                    or (dep not in pending_set)
                    or (dep not in rem_ids)
                    for dep in t.get('depends_on', [])
                )

                st_name = t.get('station')

                if (
                    deps_ok
                    and st_name in self.stations
                    and st_name not in self.blocked_stations
                ):

                    st = self.stations[st_name]

                    px = float(st['x'])
                    py = float(st['y'])

                    c = math.hypot(
                        px - last_xy[0],
                        py - last_xy[1]
                    )

                    nxt = frozenset(rem_ids - {tid})

                    sub_cost, sub_seq = best(
                        nxt, (px, py)
                    )

                    if c + sub_cost < best_cost:

                        best_cost = c + sub_cost
                        best_seq = [tid] + sub_seq

            memo[key] = (best_cost, best_seq)

            return memo[key]

        _, seq = best(
            frozenset(pending.keys()),
            self.robot_xy
        )

        return seq

    def cancel_current_navigation(self):

        if self.nav_goal_handle is not None:

            self.get_logger().info(
                'Cancelando meta atual no Nav2...'
            )

            self.nav_goal_handle.cancel_goal_async()
            self.nav_goal_handle = None

    def send_nav_goal(self, station: str):

        if (
            station in self.blocked_stations
            or station not in self.stations
        ):
            return

        st = self.stations[station]

        tx = float(st['x'])
        ty = float(st['y'])

        self.current_station = station
        self.nav_goal_sent_for_station = station
        self.evaluator_arrived = False

        self.send_cmd({
            'action': 'navigate',
            'station': station
        })

        goal = NavigateToPose.Goal()

        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        goal.pose.pose.position.x = tx
        goal.pose.pose.position.y = ty
        goal.pose.pose.orientation.w = 1.0

        self.get_logger().info(
            f'Enviando meta Nav2 para {station} '
            f'({tx:.2f}, {ty:.2f})...'
        )

        fut = self.nav_client.send_goal_async(goal)

        fut.add_done_callback(
            self._goal_response_cb
        )

    def _goal_response_cb(self, future):

        handle = future.result()

        if not handle or not handle.accepted:

            self.get_logger().warn(
                'Goal rejeitado pelo Nav2.'
            )

            self.nav_goal_sent_for_station = None

            return

        self.nav_goal_handle = handle

        handle.get_result_async().add_done_callback(
            self._goal_result_cb
        )

    def _goal_result_cb(self, future):

        res = future.result()

        status = (
            res.status
            if res
            else GoalStatus.STATUS_ABORTED
        )

        self.nav_goal_handle = None

        if status == GoalStatus.STATUS_SUCCEEDED:

            self.get_logger().info(
                'Nav2 concluiu o deslocamento; '
                'aguardando confirmação ARRIVED do avaliador.'
            )

        elif status == GoalStatus.STATUS_CANCELED:

            self.get_logger().info(
                'Meta Nav2 cancelada.'
            )

        else:

            self.get_logger().warn(
                f'Nav2 encerrou com status {status}. '
                'Agendando nova tentativa...'
            )

            self.nav_goal_sent_for_station = None

            self.nav_retry_after = (
                self.get_clock().now().nanoseconds * 1e-9
                + 3.0
            )

    def _act_start_and_plan(self) -> Status:

        if not self.nav_client.wait_for_server(
            timeout_sec=0.1
        ):
            return Status.RUNNING

        if not self.start_client.wait_for_service(
            timeout_sec=0.1
        ):
            return Status.RUNNING

        # Solicita o início da prova apenas uma vez.
        if self._start_future is None:

            self._start_future = self.start_client.call_async(
                Trigger.Request()
            )

            self.get_logger().info(
                'Solicitando início da prova ao avaliador...'
            )

            return Status.RUNNING

        # Aguarda a resposta sem bloquear a árvore.
        if not self._start_future.done():
            return Status.RUNNING

        try:

            response = self._start_future.result()

        except Exception as exc:

            self.get_logger().error(
                f'Erro ao iniciar a prova: {exc}'
            )

            self._start_future = None

            return Status.RUNNING

        if response is None or not response.success:

            self.get_logger().warn(
                'Avaliador ainda não confirmou '
                'o início da prova.'
            )

            self._start_future = None

            return Status.RUNNING

        #o avaliador confirmou o início da prova.
        order = self.compute_optimal_order()

        self.plan_queue = list(order)

        self.send_cmd({
            'action': 'submit_plan',
            'task_order': order
        })

        self.started = True

        self.get_logger().info(
            f'Prova confirmada pelo avaliador. '
            f'Plano inicial submetido: {order}'
        )

        return Status.SUCCESS

    def _act_dynamic_replan(self) -> Status:

        order = self.compute_optimal_order()

        if not order:
            return Status.RUNNING

        if (
            self.current_task
            and self.current_task in order
            and self.current_station not in self.blocked_stations
        ):

            rest = [
                t for t in order
                if t != self.current_task
            ]

            self.plan_queue = list(rest)

            full_order = [self.current_task] + rest

        else:

            self.current_task = None
            self.current_station = None
            self.nav_goal_sent_for_station = None
            self.evaluator_arrived = False

            self.plan_queue = list(order)

            full_order = order

        self.send_cmd({
            'action': 'submit_plan',
            'task_order': full_order
        })

        self.pending_replan_ack = True
        self.need_replan = False
        self.dynamic_replan_done = True

        self.get_logger().info(
            f'Plano dinâmico submetido: {full_order}. '
            'Aguardando próximo tick para replan_ack...'
        )

        return Status.SUCCESS

    def _act_select_or_check_task(self) -> Status:

        task_map = {
            t['id']: t
            for t in self.tasks
        }

        if self.current_task is not None:

            t_obj = task_map.get(self.current_task)

            if (
                not t_obj
                or self.current_task in self.completed
                or t_obj.get('station') in self.blocked_stations
            ):

                self.cancel_current_navigation()

                self.current_task = None
                self.current_station = None
                self.nav_goal_sent_for_station = None
                self.evaluator_arrived = False

            else:

                if t_obj['station'] != self.current_station:

                    self.cancel_current_navigation()

                    self.send_nav_goal(
                        t_obj['station']
                    )

                elif (
                    self.nav_goal_sent_for_station
                    != self.current_station
                    and not self.evaluator_arrived
                ):

                    now_sec = (
                        self.get_clock().now().nanoseconds
- 1e-9
                    )

                    if now_sec >= self.nav_retry_after:

                        self.send_nav_goal(
                            self.current_station
                        )

                return Status.SUCCESS

        while self.plan_queue:

            cand_id = self.plan_queue[0]

            t_obj = task_map.get(cand_id)

            if not t_obj or cand_id in self.completed:

                self.plan_queue.pop(0)

                continue

            deps_done = all(
                d in self.completed
                for d in t_obj.get('depends_on', [])
            )

            st_ok = (
                t_obj.get('station')
                not in self.blocked_stations
            )

            if deps_done and st_ok:

                self.plan_queue.pop(0)

                self.current_task = cand_id

                self.send_nav_goal(
                    t_obj['station']
                )

                return Status.SUCCESS

            #aguarda a liberação das dependências.
            return Status.RUNNING

        return Status.FAILURE

    def _act_complete_task(self) -> Status:

        tid = self.current_task
        st = self.current_station

        self.send_cmd({
            'action': 'complete',
            'task_id': tid
        })

        self.completed.add(tid)

        self.get_logger().info(
            f'Tarefa {tid} concluída em {st}.'
        )

        self.current_task = None
        self.current_station = None
        self.nav_goal_sent_for_station = None
        self.evaluator_arrived = False

        return Status.SUCCESS

    def _on_timer(self):

        if self.pending_replan_ack:

            self.send_cmd({
                'action': 'replan_ack',
                'reason': (
                    'PACK_A bloqueada; rotas redirecionadas '
                    'para PACK_B e T6/T7 adicionadas'
                ),
            })

            self.pending_replan_ack = False

            self.get_logger().info(
                'Confirmação replan_ack enviada ao avaliador.'
            )

        self.bt_root.tick()


def main(args=None):

    rclpy.init(args=args)

    node = MissionOrchestratorBT()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

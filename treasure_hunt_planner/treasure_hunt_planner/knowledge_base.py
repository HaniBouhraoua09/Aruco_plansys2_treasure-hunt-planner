"""Small synchronous client of the PlanSys2 problem expert (the knowledge base).

plansys2_support_py has no problem expert client, so this one calls the services
of problem_expert directly. As the clients of plansys2_support_py, it works on a private
node with its own executor, so it can be used from inside the callbacks of another node
(the action executors) without deadlocks.
"""
import threading

import rclpy
from plansys2_msgs.msg import Node as PNode
from plansys2_msgs.msg import Param, Tree
from plansys2_msgs.srv import (AddProblemGoal, AffectNode, AffectParam, GetProblem,
                               GetProblemGoal, GetStates, RemoveProblemGoal)
from plansys2_support_py.Parser import Parser
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import Empty  # noqa: F401  (request field of several services)


def predicate(name, *args):
    """plansys2_msgs/Node of a ground predicate, e.g. predicate('target', 'c')."""
    n = PNode()
    n.node_type = PNode.PREDICATE
    n.name = name
    n.parameters = [Param(name=a) for a in args]
    return n


def predicate_str(node):
    """'(target c)' from a plansys2_msgs/Node."""
    return '(' + ' '.join([node.name] + [p.name for p in node.parameters]) + ')'


class KnowledgeBase:
    """Synchronous calls to /problem_expert/* (and the domain expert / planner when needed)."""

    def __init__(self, parent_node, timeout=5.0):
        self._log = parent_node.get_logger()
        self._timeout = timeout
        self._node = rclpy.create_node(
            f'{parent_node.get_name()}_kb_client', context=parent_node.context,
            use_global_arguments=False,
            parameter_overrides=[Parameter('use_sim_time', value=True)])
        self._executor = SingleThreadedExecutor(context=parent_node.context)
        self._executor.add_node(self._node)
        self._lock = threading.Lock()
        self._clients = {}

    # ---------------------------------------------------------------- plumbing
    def call(self, srv_type, name, request, timeout=None):
        with self._lock:
            client = self._clients.get(name)
            if client is None:
                client = self._node.create_client(srv_type, name)
                self._clients[name] = client
            if not client.wait_for_service(timeout_sec=timeout or self._timeout):
                self._log.error(f'service {name} not available')
                return None
            future = client.call_async(request)
            self._executor.spin_until_future_complete(future, timeout_sec=timeout or self._timeout)
            if not future.done():
                client.remove_pending_request(future)
                self._log.error(f'service {name}: no answer')
                return None
            return future.result()

    def wait_ready(self, timeout=60.0):
        """Wait until the problem expert answers."""
        name = '/problem_expert/get_problem_predicates'
        client = self._node.create_client(GetStates, name)
        ok = client.wait_for_service(timeout_sec=timeout)
        self._node.destroy_client(client)
        return ok

    # ---------------------------------------------------------------- instances
    def add_instance(self, name, type_):
        res = self.call(AffectParam, '/problem_expert/add_problem_instance',
                         AffectParam.Request(param=Param(name=name, type=type_)))
        return bool(res and res.success)

    # ---------------------------------------------------------------- predicates
    def add_predicate(self, name, *args):
        res = self.call(AffectNode, '/problem_expert/add_problem_predicate',
                         AffectNode.Request(node=predicate(name, *args)))
        ok = bool(res and res.success)
        if not ok:
            self._log.error(f'cannot add ({name} {" ".join(args)}): '
                            f'{res.error_info if res else "no answer"}')
        return ok

    def remove_predicate(self, name, *args):
        res = self.call(AffectNode, '/problem_expert/remove_problem_predicate',
                         AffectNode.Request(node=predicate(name, *args)))
        return bool(res and res.success)

    def predicates(self):
        """All the facts of the knowledge base, as tuples: ('robot_at', 'rosbot', 'a')."""
        res = self.call(GetStates, '/problem_expert/get_problem_predicates', GetStates.Request())
        if res is None:
            return None
        return [tuple([n.name] + [p.name for p in n.parameters]) for n in res.states]

    # ---------------------------------------------------------------- goal / problem
    def set_goal(self, goal_str):
        """Replace the goal, e.g. '(and (clue_read a) (clue_read c))'."""
        self.call(RemoveProblemGoal, '/problem_expert/remove_problem_goal',
                   RemoveProblemGoal.Request())
        tree = Parser.tree_from_string(goal_str)
        res = self.call(AddProblemGoal, '/problem_expert/add_problem_goal',
                         AddProblemGoal.Request(tree=tree))
        ok = bool(res and res.success)
        if not ok:
            self._log.error(f'cannot set the goal {goal_str}: '
                            f'{res.error_info if res else "no answer"}')
        return ok

    def goal(self):
        res = self.call(GetProblemGoal, '/problem_expert/get_problem_goal',
                         GetProblemGoal.Request())
        return Parser.tree_to_string(res.tree) if res and res.success else None

    def problem(self):
        """The PDDL problem as the problem expert writes it."""
        res = self.call(GetProblem, '/problem_expert/get_problem', GetProblem.Request())
        return res.problem if res and res.success else None

    def destroy(self):
        self._executor.remove_node(self._node)
        self._node.destroy_node()


__all__ = ['KnowledgeBase', 'predicate', 'predicate_str', 'Tree']
